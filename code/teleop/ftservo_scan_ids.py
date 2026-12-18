#!/usr/bin/env python3
import argparse
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
SDK_ROOT = ROOT / "FTServo_Python"

sys.path.insert(0, str(SDK_ROOT))
sys.path.insert(0, str(SDK_ROOT / "scservo_sdk"))
sys.path.insert(0, str(SDK_ROOT / "sms_sts"))

from scservo_sdk import *


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", default="/dev/ttyACM0")
    parser.add_argument("--baud", type=int, default=1000000)
    parser.add_argument("--start", type=int, default=1)
    parser.add_argument("--end", type=int, default=20)
    args = parser.parse_args()

    portHandler = PortHandler(args.port)
    packetHandler = sms_sts(portHandler)

    if not portHandler.openPort():
        print(f"[FAIL] openPort failed: {args.port}")
        return

    if not portHandler.setBaudRate(args.baud):
        print(f"[FAIL] setBaudRate failed: {args.baud}")
        portHandler.closePort()
        return

    print(f"[INFO] scanning {args.start}~{args.end} on {args.port} @ {args.baud}")

    found = []

    for sid in range(args.start, args.end + 1):
        model, comm_result, error = packetHandler.ping(sid)

        if comm_result == COMM_SUCCESS:
            print(f"[FOUND] ID {sid}: model={model}, error={error}")
            found.append(sid)
        else:
            print(f"[MISS] ID {sid}: comm_result={comm_result}, error={error}")

    portHandler.closePort()

    print("[DONE] found:", found)


if __name__ == "__main__":
    main()
