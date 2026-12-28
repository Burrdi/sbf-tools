"""Check decode_meas3 CSV against bin2asc --extractGenMeas -t --precision 14.

Use a Meas3-only capture for both inputs. Fail on unknown spellings instead
of silently dropping a signal, an antenna or a row.
"""
import argparse
import csv
from decimal import Decimal, ROUND_HALF_UP
from itertools import zip_longest
import struct

SIGNALS = {
    "GPS_L1CA": "L1CA", "GPS_L1PY": "L1PY", "GPS_L2PY": "L2P",
    "GPS_L2C": "L2C", "GPS_L5": "L5", "GPS_L1C": "L1C",
    "GLO_L1CA": "G1", "GLO_L2CA": "G2", "GLO_L2P": "G2P", "GLO_L3": "G3",
    "GAL_E1BC": "E1", "GAL_E5a": "E5a", "GAL_E5b": "E5b",
    "GAL_E6BC": "E6", "GAL_E5": "E5",
    "BDS_B1I": "B1I", "BDS_B2I": "B2I", "BDS_B3I": "B3I",
    "BDS_B1C": "B1C", "BDS_B2a": "B2a", "BDS_B2b": "B2b",
}
ANTENNAS = {"Main": 0, "Aux1": 1, "Aux2": 2}


def check_row(index, actual, expected):
    key = (int(actual[0]), int(actual[1]), int(actual[2]), actual[3], actual[4])
    vendor = (int(expected[1]), round(float(expected[0]) * 1000),
              ANTENNAS[expected[4]], expected[2], SIGNALS[expected[3]])
    if key != vendor:
        raise ValueError(f"row {index}, expected {vendor}, got {key}")
    for i, field in enumerate(["range", "phase", "Doppler", "CN0", "lock"], start=5):
        a, b = actual[i], expected[i]
        if not a or not b:
            matches = a == b
        elif i == 7:
            # Rust prints the shortest round-tripping f32. Render the
            # recovered binary value at the precision used by bin2asc.
            value, = struct.unpack("f", struct.pack("f", float(a)))
            matches = Decimal.from_float(value).quantize(Decimal("1e-14"), rounding=ROUND_HALF_UP) == Decimal(b)
        elif i == 9:
            matches = int(a) // 1000 == int(b)
        elif i == 8:
            matches = float(a) == float(b)
        else:
            matches = abs(float(a) - float(b)) <= 1e-6
        if not matches:
            raise ValueError(f"row {index} {key} {field}, expected {b}, got {a}")


def compare(actual, expected):
    next(actual)
    next(expected)
    next(expected)
    total = 0
    for total, (a, b) in enumerate(zip_longest(actual, expected), start=1):
        if not a or not b:
            raise ValueError(f"missing row {total}")
        check_row(total, a, b)
    if not total:
        raise ValueError("empty observation set")
    print(f"Matched {total} observations")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("actual", type=argparse.FileType("r", encoding="utf-8-sig"))
    parser.add_argument("expected", type=argparse.FileType("r", encoding="utf-8-sig"))
    args = parser.parse_args()
    compare(csv.reader(args.actual), csv.reader(args.expected))
