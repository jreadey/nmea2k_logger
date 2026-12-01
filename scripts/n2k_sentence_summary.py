#!/usr/bin/env python3
"""
Scan an NMEA 0183 log and list the distinct sentence types it contains
(e.g. wind direction, depth, heading, GPS fix), with a count of each.

Usage:
    python3 scripts/nmea_sentence_summary.py nmea_log
    python3 scripts/nmea_sentence_summary.py nmea_log --examples

Lines that aren't NMEA sentences (connection-log banners, blank lines,
malformed data) are counted separately and don't stop the scan.

--examples also prints one sample line per sentence type.
"""

import argparse
import re
import sys
from collections import Counter, OrderedDict

# Sentence ID (talker ID stripped) -> human-readable description.
# Keyed on the last 3 characters of the sentence's address field, which is
# standard across talkers (e.g. $GPRMC and $GNRMC are both "RMC").
SENTENCE_DESCRIPTIONS = {
    "AAM": "Waypoint arrival alarm",
    "ALM": "GPS almanac data",
    "ALR": "Set alarm state",
    "APB": "Autopilot bearing/course data",
    "BOD": "Bearing, origin to destination",
    "BWC": "Bearing and distance to waypoint (great circle)",
    "BWR": "Bearing and distance to waypoint (rhumb line)",
    "DBK": "Depth below keel",
    "DBS": "Depth below surface",
    "DBT": "Depth below transducer",
    "DPT": "Depth of water",
    "DTM": "Datum reference",
    "FSI": "Frequency set information",
    "GBS": "GPS satellite fault detection",
    "GGA": "GPS fix data (position, altitude, satellites)",
    "GLC": "Geographic position, Loran-C",
    "GLL": "Geographic position, latitude/longitude",
    "GNS": "GNSS fix data",
    "GRS": "GPS range residuals",
    "GSA": "GPS DOP and active satellites",
    "GST": "GPS pseudorange noise statistics",
    "GSV": "GPS satellites in view",
    "HDG": "Heading, deviation and variation (magnetic compass)",
    "HDM": "Heading, magnetic",
    "HDT": "Heading, true",
    "HSC": "Heading steering command",
    "MDA": "Meteorological composite (pressure, temp, humidity, wind)",
    "MTA": "Air temperature",
    "MTW": "Water temperature",
    "MWD": "Wind direction and speed",
    "MWV": "Wind speed and angle",
    "OSD": "Own ship data",
    "RMA": "Recommended minimum, Loran-C",
    "RMB": "Recommended minimum navigation (bearing/distance to waypoint)",
    "RMC": "Recommended minimum GPS data (position, speed, course, date)",
    "ROT": "Rate of turn",
    "RPM": "Engine/shaft RPM",
    "RSA": "Rudder sensor angle",
    "RSD": "Radar system data",
    "RTE": "Route data",
    "SFI": "Scanning frequency information",
    "STN": "Multiple data ID",
    "THS": "True heading and status",
    "TLL": "Target latitude/longitude (radar/AIS)",
    "TTM": "Tracked target message (radar)",
    "TXT": "Text transmission",
    "VBW": "Dual ground/water speed",
    "VDM": "AIS VHF data-link message",
    "VDO": "AIS VHF data-link own-vessel report",
    "VDR": "Set and drift (current)",
    "VHW": "Water speed and heading",
    "VLW": "Distance traveled through water (log)",
    "VPW": "Speed, measured parallel to wind",
    "VTG": "Course over ground and ground speed",
    "VWR": "Relative wind speed and angle",
    "VWT": "True wind speed and angle",
    "WCV": "Waypoint closure velocity",
    "WNC": "Distance, waypoint to waypoint",
    "WPL": "Waypoint location",
    "XDR": "Transducer measurement (fuel, temp, pressure, voltage, etc.)",
    "XTE": "Cross-track error",
    "ZDA": "Time and date",
    "ZFO": "UTC and time from origin waypoint",
    "ZTG": "UTC and time to destination waypoint",
}

# XDR transducer-type codes -> description, for the "--examples" breakdown.
XDR_TYPE_DESCRIPTIONS = {
    "A": "Angular displacement",
    "C": "Temperature",
    "D": "Depth",
    "F": "Frequency",
    "H": "Humidity",
    "N": "Force",
    "B": "Barometric pressure",
    "P": "Pressure",
    "R": "Flow rate",
    "S": "Switch/valve",
    "T": "Tachometer",
    "U": "Voltage",
    "V": "Volume (e.g. fuel level)",
    "G": "Generic/unspecified",
    "I": "Current",
}

SENTENCE_RE = re.compile(r"^[$!]([A-Za-z]{2})([A-Za-z]{3}),(.*?)(?:\*[0-9A-Fa-f]{2})?$")


def classify(line):
    """Return (talker_id, sentence_id, fields) for a line, or None."""
    m = SENTENCE_RE.match(line.strip())
    if not m:
        return None
    talker, sentence_id, rest = m.groups()
    return talker, sentence_id, rest.split(",")


def summarize_xdr(fields):
    """Yield XDR transducer-type codes found in one XDR sentence's fields."""
    # XDR fields come in repeating groups of 4: type, value, units, name.
    for i in range(0, len(fields) - 3, 4):
        xdr_type = fields[i].strip().upper()
        if xdr_type:
            yield xdr_type


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("logfile", help="Path to the NMEA log file")
    parser.add_argument(
        "--examples",
        action="store_true",
        help="Also print one example line per sentence type",
    )
    args = parser.parse_args()

    counts = Counter()
    talkers_seen = {}
    examples = OrderedDict()
    xdr_types = Counter()
    unrecognized = 0
    total_lines = 0

    try:
        with open(args.logfile, "r", encoding="ascii", errors="replace") as f:
            for line in f:
                total_lines += 1
                line = line.strip()
                if not line:
                    continue
                parsed = classify(line)
                if parsed is None:
                    unrecognized += 1
                    continue
                talker, sentence_id, fields = parsed
                counts[sentence_id] += 1
                talkers_seen.setdefault(sentence_id, set()).add(talker)
                if sentence_id not in examples:
                    examples[sentence_id] = line
                if sentence_id == "XDR":
                    for xdr_type in summarize_xdr(fields):
                        xdr_types[xdr_type] += 1
    except FileNotFoundError:
        print(f"Error: could not find log file '{args.logfile}'", file=sys.stderr)
        sys.exit(1)

    if not counts:
        print("No NMEA sentences recognized in this file.")
        return

    print(f"Scanned {total_lines} lines in {args.logfile}\n")
    print(f"{'Sentence':<10} {'Talkers':<10} {'Count':>7}  Description")
    print("-" * 80)
    for sentence_id, count in counts.most_common():
        talkers = ",".join(sorted(talkers_seen[sentence_id]))
        description = SENTENCE_DESCRIPTIONS.get(sentence_id, "(unknown sentence type)")
        print(f"{sentence_id:<10} {talkers:<10} {count:>7}  {description}")

    if xdr_types:
        print("\nXDR transducer types seen:")
        for xdr_type, count in xdr_types.most_common():
            description = XDR_TYPE_DESCRIPTIONS.get(xdr_type, "(unknown type)")
            print(f"  {xdr_type:<4} {count:>6}  {description}")

    if unrecognized:
        print(f"\n{unrecognized} line(s) were not recognized as NMEA sentences.")

    if args.examples:
        print("\nExample lines:")
        for sentence_id, line in examples.items():
            print(f"  [{sentence_id}] {line}")


if __name__ == "__main__":
    main()
