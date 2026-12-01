#!/usr/bin/env python3
"""
Turn a raw N2K ASCII log into a long-term trend log: one row per channel
per time bucket (5 minutes for continuously-varying sensors, 1 hour for
slow status like tank levels and battery), written as CSV.

This is heavily lossy by design -- it's meant for long-term storage of
"what were conditions like" (e.g. graphing wind/gusts over 24+ hours),
not for the kind of byte-level forensic work scripts/n2k_decode.py is for.
Keep an occasional raw or lightly-pruned (scripts/n2k_prune.py) capture
around for that.

Per-bucket aggregation:
    - Most channels: mean of all readings in the bucket.
    - Wind speed and SOG: mean AND gust (max), as two columns, so you can
      later plot both the average and the gust envelope.
    - Compass-type angles (heading, COG, wind angle): a *circular* mean,
      not a plain arithmetic one -- a plain mean of 350 deg and 10 deg
      would wrongly give ~180 deg instead of ~0 deg, which matters for
      anything swinging through north (at anchor, or just sailing north).
    - Water depth: a reading is dropped before averaging if it deviates
      from that bucket's median by more than --depth-threshold meters --
      catches transient false-shallow readings (e.g. an echo bouncing off
      a salinity/thermal gradient instead of the real bottom).
    - Your own GPS position: a fix is dropped if it implies a speed over
      --gps-speed-gate knots from the last *accepted* fix -- catches a
      stray bad position without needing a reason why it happened.
    - AIS targets: one row per (bucket, MMSI) seen in that window, with
      mean position/SOG/COG/heading and the most common nav status --
      i.e. every other vessel you heard from gets its own trend row,
      same idea as your own instruments.

Usage:
    python3 scripts/n2k_trend.py nmea_log trend.csv
    python3 scripts/n2k_trend.py nmea_log trend.csv --five-min-window 600
    python3 scripts/n2k_trend.py nmea_log trend.csv --depth-threshold 3 --gps-speed-gate 25
    python3 scripts/n2k_trend.py nmea_log trend.csv --no-ais
"""

import argparse
import csv
import math
import os
import re
import sys
from collections import Counter, defaultdict

sys.path.insert(0, os.path.dirname(__file__))
from logbook_common import haversine_nm  # noqa: E402

LINE_RE = re.compile(
    r"^A(\d{6}\.\d+)\s+([0-9A-Fa-f]{5})\s+([0-9A-Fa-f]{5})\s+([0-9A-Fa-f]+)\s*$"
)

KNOTS_PER_MS = 1.9438444924
RAD_PER_DEG = 0.0174532925199433

# Channels whose values are compass-type angles (0-360, wrapping) and
# therefore need a circular mean instead of a plain arithmetic one.
CIRCULAR_CHANNELS = {"heading_deg", "cog_deg", "wind_angle_deg", "yaw_deg",
                      "ais_cog_deg", "ais_heading_deg"}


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


def timestamp_seconds(ts_str):
    hh, mm, ss = ts_str[:2], ts_str[2:4], ts_str[4:]
    return int(hh) * 3600 + int(mm) * 60 + float(ss)


def circular_mean_deg(values_deg):
    """Mean of a list of compass-type angles (degrees), correctly handling
    wraparound at 0/360 (e.g. mean of 350 and 10 is 0, not 180)."""
    sin_sum = sum(math.sin(math.radians(v)) for v in values_deg)
    cos_sum = sum(math.cos(math.radians(v)) for v in values_deg)
    mean = math.degrees(math.atan2(sin_sum, cos_sum))
    return mean % 360.0


# Simple per-reading channels: name -> (pgn, bit_offset, bit_length, signed,
# resolution, na_raw_values, convert_fn, tier, track_gust)
# convert_fn maps the resolution-scaled value to the unit we want to report.
# Every offset/length/signed/resolution/NA-sentinel value below was checked
# directly against scripts/data/nmea2000_pgns.json (the canboat PGN
# database), not typed from memory -- NA sentinels are the field's raw
# UnknownValue/OutOfRangeValue/ReservedValue, checked against the raw bits
# before sign conversion (that's the convention canboat/n2k_decode.py use).
SIMPLE_CHANNELS = [
    ("wind_speed_kn", 130306, 8, 16, False, 0.01, {65535, 65534, 65533},
     lambda v: v * KNOTS_PER_MS, "five_min", True),
    ("wind_angle_deg", 130306, 24, 16, False, 0.0001, {65535, 65534, 65533},
     lambda v: v / RAD_PER_DEG, "five_min", False),
    ("sog_kn", 129026, 32, 16, False, 0.01, {65535, 65534, 65533},
     lambda v: v * KNOTS_PER_MS, "five_min", True),
    ("cog_deg", 129026, 16, 16, False, 0.0001, {65535, 65534, 65533},
     lambda v: v / RAD_PER_DEG, "five_min", False),
    ("heading_deg", 127250, 8, 16, False, 0.0001, {65535, 65534, 65533},
     lambda v: v / RAD_PER_DEG, "five_min", False),
    ("rudder_angle_deg", 127245, 32, 16, True, 0.0001, {32767, 32766, 32765},
     lambda v: v / RAD_PER_DEG, "five_min", False),
    ("rate_of_turn_deg_s", 127251, 8, 32, True, 3.125e-08, {2147483647, 2147483646, 2147483645},
     lambda v: v / RAD_PER_DEG, "five_min", False),
    ("yaw_deg", 127257, 8, 16, True, 0.0001, {32767, 32766, 32765},
     lambda v: v / RAD_PER_DEG, "five_min", False),
    ("pitch_deg", 127257, 24, 16, True, 0.0001, {32767, 32766, 32765},
     lambda v: v / RAD_PER_DEG, "five_min", False),
    ("roll_deg", 127257, 40, 16, True, 0.0001, {32767, 32766, 32765},
     lambda v: v / RAD_PER_DEG, "five_min", False),
    ("boat_speed_kn", 128259, 8, 16, False, 0.01, {65535, 65534, 65533},
     lambda v: v * KNOTS_PER_MS, "five_min", False),
    ("water_temp_c", 130316, 24, 24, False, 0.001, {16777215, 16777214, 16777213},
     lambda v: v - 273.15, "five_min", False),
    ("fluid_level_pct", 127505, 8, 16, True, 0.004, {32767, 32766, 32765},
     lambda v: v, "one_hour", False),
    ("battery_voltage_v", 127508, 8, 16, True, 0.01, {32767, 32766, 32765},
     lambda v: v, "one_hour", False),
    ("battery_current_a", 127508, 24, 16, True, 0.1, {32767, 32766, 32765},
     lambda v: v, "one_hour", False),
]

DEPTH_PGN = 128267
POSITION_PGN = 129025

# AIS Class A (129038) and Class B (129039) position reports share the same
# bit layout for the fields we care about; only navStatus is Class-A-only.
AIS_PGNS = {129038: "A", 129039: "B"}
AIS_FIELD_OFFSETS = {
    "userId": (8, 32, False, 1, {4294967295, 4294967294, 4294967293}),
    "longitude": (40, 32, True, 1e-7, {2147483647, 2147483646, 2147483645}),
    "latitude": (72, 32, True, 1e-7, {2147483647, 2147483646, 2147483645}),
    "cog": (112, 16, False, 0.0001, {65535, 65534, 65533}),
    "sog": (128, 16, False, 0.01, {65535, 65534, 65533}),
    "heading": (168, 16, False, 0.0001, {65535, 65534, 65533}),
}
AIS_NAV_STATUS_FIELD = (200, 4, False, 1, {15})  # Class A only


def main():
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument("logfile", help="Input N2K ASCII log")
    parser.add_argument("outfile", help="Path to write the trend CSV to")
    parser.add_argument("--five-min-window", type=int, default=300,
                         help="Bucket size in seconds for fast-changing channels (default 300)")
    parser.add_argument("--one-hour-window", type=int, default=3600,
                         help="Bucket size in seconds for slow status channels (default 3600)")
    parser.add_argument("--depth-threshold", type=float, default=2.0,
                         help="Reject a depth reading more than this many meters from its "
                              "bucket's median before averaging (default 2.0)")
    parser.add_argument("--gps-speed-gate", type=float, default=30.0,
                         help="Reject a GPS fix implying more than this many knots from the "
                              "last accepted fix (default 30.0)")
    parser.add_argument("--gps-source", default="04",
                         help="Hex source address of the GPS unit to trend (default 04)")
    parser.add_argument("--no-ais", action="store_true",
                         help="Don't produce per-vessel AIS trend rows")
    args = parser.parse_args()

    windows = {"five_min": args.five_min_window, "one_hour": args.one_hour_window}
    gps_source = int(args.gps_source, 16)

    # key: (channel_name, source) -> {bucket: [values]}
    buckets = defaultdict(lambda: defaultdict(list))
    # depth needs its own pre-bucket pass since it filters by bucket median
    depth_readings = defaultdict(list)  # (source) -> {bucket: [(t, value)]}
    gps_fixes = []  # time-ordered (t, lat, lon) for the chosen GPS source
    # (bucket, mmsi) -> {field: [values]}; class/nav_status collected separately
    ais_data = defaultdict(lambda: defaultdict(list))
    ais_class = {}       # mmsi -> "A" or "B"
    ais_nav_status = defaultdict(list)  # (bucket, mmsi) -> [status codes]

    stats = {"total": 0, "matched": 0}

    try:
        f = open(args.logfile, "r", encoding="ascii", errors="replace")
    except FileNotFoundError:
        print(f"Error: could not find log file '{args.logfile}'", file=sys.stderr)
        sys.exit(1)

    with f:
        for line in f:
            stats["total"] += 1
            m = LINE_RE.match(line.strip())
            if not m:
                continue
            ts_str, sd_hex, pgn_hex, payload_hex = m.groups()
            pgn = int(pgn_hex, 16) & 0x3FFFF
            sd = int(sd_hex, 16)
            source = (sd >> 12) & 0xFF
            try:
                payload = bytes.fromhex(payload_hex)
            except ValueError:
                continue
            t = timestamp_seconds(ts_str)

            if pgn == DEPTH_PGN:
                raw = extract_bits(payload, 8, 32)
                if raw is not None and raw not in (0xFFFFFFFF, 0xFFFFFFFE, 0xFFFFFFFD):
                    b = int(t // windows["five_min"])
                    depth_readings[source].append((b, t, raw * 0.01))
                    stats["matched"] += 1
                continue

            if pgn == POSITION_PGN and source == gps_source:
                lat_raw = extract_bits(payload, 0, 32)
                lon_raw = extract_bits(payload, 32, 32)
                if lat_raw is not None and lon_raw is not None:
                    lat = to_signed(lat_raw, 32) * 1e-7
                    lon = to_signed(lon_raw, 32) * 1e-7
                    gps_fixes.append((t, lat, lon))
                    stats["matched"] += 1
                continue

            if not args.no_ais and pgn in AIS_PGNS:
                vals = {}
                ok = True
                for field, (off, length, signed, res, na_raw) in AIS_FIELD_OFFSETS.items():
                    raw = extract_bits(payload, off, length)
                    if raw is None or raw in na_raw:
                        if field == "userId":
                            ok = False
                        continue
                    value = to_signed(raw, length) if signed else raw
                    vals[field] = value * res
                if not ok or "userId" not in vals:
                    continue
                mmsi = int(vals["userId"])
                b = int(t // windows["five_min"])
                ais_class[mmsi] = AIS_PGNS[pgn]
                if "latitude" in vals:
                    ais_data[(b, mmsi)]["lat"].append(vals["latitude"])
                if "longitude" in vals:
                    ais_data[(b, mmsi)]["lon"].append(vals["longitude"])
                if "sog" in vals:
                    ais_data[(b, mmsi)]["sog_kn"].append(vals["sog"] * KNOTS_PER_MS)
                if "cog" in vals:
                    ais_data[(b, mmsi)]["cog_deg"].append(vals["cog"] / RAD_PER_DEG)
                if "heading" in vals:
                    ais_data[(b, mmsi)]["heading_deg"].append(vals["heading"] / RAD_PER_DEG)
                if pgn == 129038:  # Class A only
                    off, length, signed, res, na_raw = AIS_NAV_STATUS_FIELD
                    raw = extract_bits(payload, off, length)
                    if raw is not None and raw not in na_raw:
                        ais_nav_status[(b, mmsi)].append(raw)
                stats["matched"] += 1
                continue

            for (name, cpgn, off, length, signed, res, na_raw, convert, tier, _gust) in SIMPLE_CHANNELS:
                if cpgn != pgn:
                    continue
                raw = extract_bits(payload, off, length)
                if raw is None or raw in na_raw:
                    continue
                value = to_signed(raw, length) if signed else raw
                scaled = convert(value * res)
                b = int(t // windows[tier])
                buckets[(name, source)][b].append(scaled)
                stats["matched"] += 1

    # --- Depth: per-bucket median-based outlier rejection, then mean ---
    depth_outliers = 0
    for source, readings in depth_readings.items():
        by_bucket = defaultdict(list)
        for b, t, v in readings:
            by_bucket[b].append(v)
        for b, vals in by_bucket.items():
            median = sorted(vals)[len(vals) // 2]
            kept = [v for v in vals if abs(v - median) <= args.depth_threshold]
            depth_outliers += len(vals) - len(kept)
            buckets[("depth_m", source)][b] = kept

    # --- GPS: sequential speed-gate, then bucket accepted fixes ---
    gps_rejected = 0
    last = None
    for t, lat, lon in gps_fixes:
        b = int(t // windows["five_min"])
        if last is not None:
            dt_s = t - last[0]
            if dt_s <= 0:
                continue
            implied_kt = haversine_nm(last[1], last[2], lat, lon) / (dt_s / 3600.0)
            if implied_kt > args.gps_speed_gate:
                gps_rejected += 1
                continue
        buckets[("latitude_deg", gps_source)][b].append(lat)
        buckets[("longitude_deg", gps_source)][b].append(lon)
        last = (t, lat, lon)

    # --- AIS: fold per-vessel field lists and nav-status mode into buckets,
    # using "ais_"-prefixed channel names and the MMSI as the "source" ---
    field_to_channel = {
        "lat": "ais_lat_deg", "lon": "ais_lon_deg", "sog_kn": "ais_sog_kn",
        "cog_deg": "ais_cog_deg", "heading_deg": "ais_heading_deg",
    }
    for (b, mmsi), fields in ais_data.items():
        for field_name, vals in fields.items():
            if vals:
                buckets[(field_to_channel[field_name], mmsi)][b] = vals
        buckets[("ais_class", mmsi)][b] = [ais_class[mmsi]]
    for (b, mmsi), statuses in ais_nav_status.items():
        if statuses:
            mode_status = Counter(statuses).most_common(1)[0][0]
            buckets[("ais_nav_status", mmsi)][b] = [mode_status]

    # --- Write output ---
    gust_channels = {name for (name, *_rest, gust) in SIMPLE_CHANNELS if gust}
    ais_mmsi_sources = set(ais_class.keys())

    rows = []
    for (name, source), bmap in buckets.items():
        for b, vals in bmap.items():
            if not vals:
                continue
            if name == "ais_class":
                mean_str = vals[0]  # "A" or "B", not a number
            elif name == "ais_nav_status":
                mean_str = str(vals[0])
            elif name in CIRCULAR_CHANNELS:
                mean_str = f"{circular_mean_deg(vals):.4f}"
            else:
                mean_str = f"{sum(vals) / len(vals):.4f}"
            gust = max(vals) if name in gust_channels else ""
            source_str = str(source) if source in ais_mmsi_sources else f"{source:02X}"
            rows.append((b, name, source_str, mean_str,
                         f"{gust:.4f}" if gust != "" else "", len(vals)))
    rows.sort(key=lambda r: (r[0], r[1], r[2]))

    with open(args.outfile, "w", newline="", encoding="ascii") as f:
        writer = csv.writer(f)
        writer.writerow(["bucket", "channel", "source", "mean", "gust", "n"])
        writer.writerows(rows)

    in_size = os.path.getsize(args.logfile)
    out_size = os.path.getsize(args.outfile)
    print(f"Lines scanned:         {stats['total']}", file=sys.stderr)
    print(f"Readings matched:      {stats['matched']}", file=sys.stderr)
    print(f"Depth outliers dropped:{depth_outliers}", file=sys.stderr)
    print(f"GPS fixes rejected:    {gps_rejected}", file=sys.stderr)
    print(f"AIS vessels seen:      {len(ais_class)}", file=sys.stderr)
    print(f"Trend rows written:    {len(rows)}", file=sys.stderr)
    print(file=sys.stderr)
    print(f"{args.logfile}: {in_size:,} bytes", file=sys.stderr)
    print(f"{args.outfile}: {out_size:,} bytes", file=sys.stderr)
    print(f"Reduction: {100 * (1 - out_size / in_size):.3f}%", file=sys.stderr)


if __name__ == "__main__":
    main()
