#!/usr/bin/env python3
"""
Decode a raw NMEA 2000 log captured in Actisense's "N2K ASCII" format into
human-readable lines (depth, water temperature, GPS position, wind, etc.).

Each input line looks like:
    Ahhmmss.ddd SSSSS PPPPP b0b1b2b3...bn

where SSSSS is source/destination/priority and PPPPP encodes the PGN
(Parameter Group Number). This script looks up each PGN's field layout in
scripts/data/nmea2000_pgns.json (derived from the open-source canboat PGN
database: https://github.com/canboat/canboat) and decodes every field it
knows about: bit-packed integers, signed/unsigned, resolution scaling, and
lookup enumerations (e.g. GNSS fix type).

Usage:
    python3 scripts/n2k_decode.py nmea_log
    python3 scripts/n2k_decode.py nmea_log --pgn 128267
    python3 scripts/n2k_decode.py nmea_log --src 23
    python3 scripts/n2k_decode.py nmea_log --limit 50

Limitations:
    - PGNs with a repeating field set (e.g. satellites-in-view lists) are
      decoded only up to their fixed-length portion; the repeating part is
      shown as leftover raw hex rather than itemized.
    - Lines that don't match the "A..." N2K ASCII format (banners, blank
      lines, or NMEA 0183 sentences) are skipped and counted separately.
"""

import argparse
import json
import os
import re
import sys

DATA_PATH = os.path.join(os.path.dirname(__file__), "data", "nmea2000_pgns.json")

LINE_RE = re.compile(
    r"^A(\d{6}\.\d+)\s+([0-9A-Fa-f]{5})\s+([0-9A-Fa-f]{5})\s+([0-9A-Fa-f]+)\s*$"
)

# Friendlier secondary unit for common SI units NMEA2000 loves.
UNIT_CONVERSIONS = {
    "K": lambda v: (v - 273.15, "C"),
    "rad": lambda v: (v * 180.0 / 3.14159265358979, "deg"),
    "m/s": lambda v: (v * 1.9438444924, "kn"),
    "Pa": lambda v: (v / 100.0, "hPa"),
}


def load_pgn_database():
    with open(DATA_PATH, encoding="utf-8") as f:
        data = json.load(f)
    pgns_by_number = {}
    for p in data["PGNs"]:
        pgns_by_number.setdefault(p["PGN"], []).append(p)
    return pgns_by_number, data["LookupEnumerations"]


def parse_line(line):
    m = LINE_RE.match(line.strip())
    if not m:
        return None
    timestamp, sd_hex, pgn_hex, payload_hex = m.groups()
    sd = int(sd_hex, 16)
    source = (sd >> 12) & 0xFF
    dest = (sd >> 4) & 0xFF
    priority = sd & 0xF
    pgn = int(pgn_hex, 16) & 0x3FFFF
    try:
        payload = bytes.fromhex(payload_hex)
    except ValueError:
        return None
    return timestamp, source, dest, priority, pgn, payload


def extract_bits(payload, bit_offset, bit_length):
    """Extract bit_length bits starting at bit_offset from payload, treating
    the whole payload as one little-endian integer (NMEA2000 convention)."""
    total_bits = len(payload) * 8
    if bit_offset + bit_length > total_bits:
        return None
    value = int.from_bytes(payload, "little")
    mask = (1 << bit_length) - 1
    return (value >> bit_offset) & mask


def to_signed(raw, bit_length):
    if raw >= (1 << (bit_length - 1)):
        raw -= 1 << bit_length
    return raw


def decode_field(field, payload):
    bit_offset = field.get("BitOffset")
    bit_length = field.get("BitLength")
    if bit_offset is None or bit_length is None:
        return None, None

    raw = extract_bits(payload, bit_offset, bit_length)
    if raw is None:
        return None, None

    # "Not available" / out-of-range / reserved sentinel values.
    for sentinel_key in ("UnknownValue", "OutOfRangeValue", "ReservedValue"):
        if field.get(sentinel_key) == raw:
            return "N/A", None

    field_type = field.get("FieldType")

    if field_type == "RESERVED":
        return None, None

    if field_type == "LOOKUP":
        enum_name = field.get("LookupEnumeration")
        label = LOOKUPS.get(enum_name, {}).get(str(raw), f"Unknown({raw})")
        return label, None

    signed = field.get("Signed", False)
    value = to_signed(raw, bit_length) if signed else raw

    resolution = field.get("Resolution", 1)
    offset = field.get("Offset") or 0
    scaled = value * resolution + offset

    unit = field.get("Unit")
    extra = None
    if unit in UNIT_CONVERSIONS:
        converted, converted_unit = UNIT_CONVERSIONS[unit](scaled)
        extra = f"{converted:.2f}{converted_unit}"

    if isinstance(scaled, float):
        text = f"{scaled:.6f}".rstrip("0").rstrip(".")
        if "." not in text and field.get("Resolution", 1) != 1:
            text = f"{scaled:g}"
    else:
        text = str(scaled)
    if unit and unit not in UNIT_CONVERSIONS:
        text += unit

    return text, extra


def fixed_field_list(pgn_def):
    """Fields belonging to the fixed (non-repeating) part of the PGN."""
    start_field = pgn_def.get("RepeatingFieldSet1StartField")
    fields = pgn_def["Fields"]
    if start_field is None:
        return fields
    return [f for f in fields if f["Order"] < start_field]


def match_fields(pgn_def):
    return [f for f in pgn_def["Fields"] if f.get("Match") is not None]


def pick_pgn_variant(payload, candidates):
    """Many PGN numbers (especially manufacturer-proprietary ones) are reused
    by multiple message formats, disambiguated by one or more fields whose
    value must equal a fixed 'Match' constant (e.g. manufacturer code, and
    sometimes a further sub-message-id field). Pick the candidate whose
    Match-tagged fields all agree with the actual payload bytes."""
    if len(candidates) == 1:
        return candidates[0], True

    best_partial = None
    best_partial_score = -1
    for cand in candidates:
        fields = match_fields(cand)
        if not fields:
            continue
        matched = 0
        for f in fields:
            raw = extract_bits(payload, f["BitOffset"], f["BitLength"])
            if raw == f["Match"]:
                matched += 1
            else:
                break
        else:
            # Every Match-tagged field agreed: exact variant found.
            return cand, True
        if matched > best_partial_score:
            best_partial_score = matched
            best_partial = cand

    # No candidate matched on every constraint; fall back to whichever
    # matched the most (usually at least the manufacturer code), or the
    # first candidate if none had Match fields at all.
    return (best_partial or candidates[0]), False


def decode_pgn(pgn, payload, pgns_by_number):
    candidates = pgns_by_number.get(pgn)
    if not candidates:
        return f"PGN {pgn} (unknown)", payload.hex().upper()

    pgn_def, exact = pick_pgn_variant(payload, candidates)

    parts = []
    for field in fixed_field_list(pgn_def):
        text, extra = decode_field(field, payload)
        if text is None:
            continue
        name = field.get("Name", field.get("Id", "?"))
        if extra:
            parts.append(f"{name}={text} ({extra})")
        else:
            parts.append(f"{name}={text}")

    uncertain = "" if exact else " [best-guess variant]"
    label = f"PGN {pgn} {pgn_def.get('Description', '')}{uncertain}".strip()
    return label, ", ".join(parts) if parts else payload.hex().upper()


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("logfile", help="Path to the N2K ASCII log file")
    parser.add_argument("--pgn", type=int, help="Only show this PGN number")
    parser.add_argument("--src", help="Only show this source address (hex, e.g. 23)")
    parser.add_argument("--limit", type=int, help="Stop after this many decoded lines")
    args = parser.parse_args()

    global LOOKUPS
    pgns_by_number, LOOKUPS = load_pgn_database()

    src_filter = int(args.src, 16) if args.src else None

    shown = 0
    unrecognized = 0
    total = 0

    try:
        f = open(args.logfile, "r", encoding="ascii", errors="replace")
    except FileNotFoundError:
        print(f"Error: could not find log file '{args.logfile}'", file=sys.stderr)
        sys.exit(1)

    with f:
        for line in f:
            total += 1
            parsed = parse_line(line)
            if parsed is None:
                unrecognized += 1
                continue
            timestamp, source, dest, priority, pgn, payload = parsed

            if args.pgn is not None and pgn != args.pgn:
                continue
            if src_filter is not None and source != src_filter:
                continue

            label, detail = decode_pgn(pgn, payload, pgns_by_number)
            print(f"{timestamp}  src=0x{source:02X}  {label}: {detail}")

            shown += 1
            if args.limit and shown >= args.limit:
                break

    print(f"\n{shown} line(s) decoded and shown, {total} total line(s) scanned, "
          f"{unrecognized} not in N2K ASCII format.", file=sys.stderr)


if __name__ == "__main__":
    main()
