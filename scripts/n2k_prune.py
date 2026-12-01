#!/usr/bin/env python3
"""
Prune a raw N2K ASCII log for storage: drop known-noisy manufacturer-
proprietary chatter, collapse exact-duplicate consecutive readings per
(PGN, source), and apply a small deadband to a handful of continuously
varying sensor fields (wind, SOG, boat speed, heading, rudder, depth,
water temperature) so ordinary sensor jitter doesn't get logged as if it
were a real change.

This is LOSSY by design: don't use a pruned log for byte-level forensic
work (the kind scripts/n2k_decode.py is for) -- keep an occasional full,
unpruned capture around for that.

Usage:
    python3 scripts/n2k_prune.py nmea_log nmea_log.pruned
    python3 scripts/n2k_prune.py nmea_log nmea_log.pruned --drop-mfg Garmin
    python3 scripts/n2k_prune.py nmea_log nmea_log.pruned --no-deadband
"""

import argparse
import json
import os
import re
import sys
from collections import defaultdict

DATA_PATH = os.path.join(os.path.dirname(__file__), "data", "nmea2000_pgns.json")

LINE_RE = re.compile(
    r"^A(\d{6}\.\d+)\s+([0-9A-Fa-f]{5})\s+([0-9A-Fa-f]{5})\s+([0-9A-Fa-f]+)\s*$"
)

PROPRIETARY_PGN_RANGES = [(65280, 65535), (126720, 126975), (130816, 131071)]

DEFAULT_DROP_MANUFACTURERS = ["Garmin", "Fusion Electronics"]

# (field id, bit offset, bit length, signed, resolution, deadband threshold
# in the field's *scaled* unit). A line is kept if ANY tracked field moved
# by at least its threshold since the last line kept for that (PGN, source).
DEADBAND_FIELDS = {
    130306: [  # Wind Data
        ("windSpeed", 8, 16, False, 0.01, 0.1),      # m/s
        ("windAngle", 24, 16, False, 0.0001, 0.02),  # rad
    ],
    129026: [  # COG & SOG, Rapid Update
        ("sog", 40, 16, False, 0.01, 0.05),
        ("cog", 24, 16, False, 0.0001, 0.02),
    ],
    128259: [("speedWaterReferenced", 8, 16, True, 0.01, 0.05)],  # Speed
    127250: [("heading", 8, 16, False, 0.0001, 0.02)],            # Vessel Heading
    127245: [("position", 16, 16, True, 0.0001, 0.01)],           # Rudder
    128267: [("depth", 8, 32, False, 0.01, 0.05)],                # Water Depth
    130316: [("temperature", 24, 24, False, 0.001, 0.1)],         # Temperature Extended Range
}


def is_proprietary(pgn):
    return any(lo <= pgn <= hi for lo, hi in PROPRIETARY_PGN_RANGES)


def extract_bits(payload, bit_offset, bit_length):
    total_bits = len(payload) * 8
    if bit_offset + bit_length > total_bits:
        return None
    value = int.from_bytes(payload, "little")
    return (value >> bit_offset) & ((1 << bit_length) - 1)


def to_signed(raw, bit_length):
    if raw >= (1 << (bit_length - 1)):
        raw -= 1 << bit_length
    return raw


def load_manufacturer_codes():
    with open(DATA_PATH, encoding="utf-8") as f:
        data = json.load(f)
    mfg = data["LookupEnumerations"]["MANUFACTURER_CODE"]
    return {name.lower(): int(code) for code, name in mfg.items()}


def resolve_drop_codes(names, name_to_code):
    codes = set()
    for name in names:
        code = name_to_code.get(name.strip().lower())
        if code is None:
            print(f"Warning: unknown manufacturer '{name}', ignoring", file=sys.stderr)
            continue
        codes.add(code)
    return codes


def prune(lines, drop_mfg_codes, dedup, deadband):
    last_raw = {}
    last_deadband = defaultdict(dict)
    kept = []
    stats = {"total": 0, "dropped_mfg": 0, "dropped_dup": 0, "dropped_deadband": 0}

    for line in lines:
        stats["total"] += 1
        m = LINE_RE.match(line.strip())
        if not m:
            kept.append(line)
            continue
        sd_hex, pgn_hex, payload_hex = m.group(2), m.group(3), m.group(4)
        sd = int(sd_hex, 16)
        source = (sd >> 12) & 0xFF
        pgn = int(pgn_hex, 16) & 0x3FFFF
        try:
            payload = bytes.fromhex(payload_hex)
        except ValueError:
            kept.append(line)
            continue

        if drop_mfg_codes and is_proprietary(pgn):
            mfg = extract_bits(payload, 0, 11)
            if mfg in drop_mfg_codes:
                stats["dropped_mfg"] += 1
                continue

        key = (pgn, source)

        if dedup and last_raw.get(key) == payload:
            stats["dropped_dup"] += 1
            continue

        if deadband and pgn in DEADBAND_FIELDS:
            changed = False
            new_values = {}
            for field_id, off, length, signed, res, thresh in DEADBAND_FIELDS[pgn]:
                raw = extract_bits(payload, off, length)
                if raw is None:
                    changed = True
                    continue
                value = to_signed(raw, length) if signed else raw
                scaled = value * res
                new_values[field_id] = scaled
                prev = last_deadband[key].get(field_id)
                if prev is None or abs(scaled - prev) >= thresh:
                    changed = True
            if not changed:
                stats["dropped_deadband"] += 1
                continue
            last_deadband[key].update(new_values)

        last_raw[key] = payload
        kept.append(line)

    stats["kept"] = len(kept)
    return kept, stats


def main():
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument("logfile", help="Input N2K ASCII log")
    parser.add_argument("outfile", help="Path to write the pruned log to")
    parser.add_argument(
        "--drop-mfg",
        default=",".join(DEFAULT_DROP_MANUFACTURERS),
        help="Comma-separated manufacturer names to drop entirely (proprietary "
        f"PGNs only). Default: {','.join(DEFAULT_DROP_MANUFACTURERS)}. Pass an "
        "empty string to disable.",
    )
    parser.add_argument(
        "--no-dedup", action="store_true",
        help="Don't collapse exact-duplicate consecutive readings",
    )
    parser.add_argument(
        "--no-deadband", action="store_true",
        help="Don't apply deadband filtering to noisy sensor fields",
    )
    args = parser.parse_args()

    name_to_code = load_manufacturer_codes()
    drop_names = [n for n in args.drop_mfg.split(",") if n.strip()]
    drop_codes = resolve_drop_codes(drop_names, name_to_code)

    try:
        with open(args.logfile, "r", encoding="ascii", errors="replace") as f:
            lines = f.readlines()
    except FileNotFoundError:
        print(f"Error: could not find log file '{args.logfile}'", file=sys.stderr)
        sys.exit(1)

    kept, stats = prune(
        lines, drop_codes, dedup=not args.no_dedup, deadband=not args.no_deadband
    )

    with open(args.outfile, "w", encoding="ascii") as f:
        f.writelines(kept)

    in_size = os.path.getsize(args.logfile)
    out_size = os.path.getsize(args.outfile)
    print(f"Total lines:              {stats['total']}", file=sys.stderr)
    print(f"Dropped (manufacturer):   {stats['dropped_mfg']}", file=sys.stderr)
    print(f"Dropped (exact dup):      {stats['dropped_dup']}", file=sys.stderr)
    print(f"Dropped (deadband):       {stats['dropped_deadband']}", file=sys.stderr)
    print(f"Kept:                     {stats['kept']}", file=sys.stderr)
    print(file=sys.stderr)
    print(f"{args.logfile}: {in_size:,} bytes", file=sys.stderr)
    print(f"{args.outfile}: {out_size:,} bytes", file=sys.stderr)
    print(f"Reduction: {100 * (1 - out_size / in_size):.1f}%", file=sys.stderr)


if __name__ == "__main__":
    main()
