"""Decode complete DEPTH8 serial records to row-major 8x8 matrices in millimetres."""
import argparse
import json
import sys


def decode(lines):
    first = None
    for entry in lines:
        line = entry.get("line", "")
        if entry.get("kind") != "serial_rx" or not line.startswith("DEPTH8 "):
            continue
        _, seq, ms, part, dropped, decision, payload = line.split()
        if len(payload) != 128 or part not in ("0", "1"):
            raise ValueError("Invalid DEPTH8 record")
        key = (int(seq), int(ms), int(dropped), decision)
        values = [int(payload[i:i + 4], 16) for i in range(0, 128, 4)]
        if part == "0":
            first = (key, values)
        else:
            if first and first[0] == key:
                mm = first[1] + values
                yield dict(seq=key[0], device_ms=key[1], dropped=key[2],
                           decision=decision, mm=[mm[i:i+8] for i in range(0, 64, 8)])
            first = None


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("trace")
    args = parser.parse_args()
    with open(args.trace, encoding="utf-8") as stream:
        for frame in decode(map(json.loads, stream)):
            print(json.dumps(frame), file=sys.stdout)
