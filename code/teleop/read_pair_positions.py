#!/usr/bin/env python3
import argparse
import time
import serial

READ = 0x02
ADDR_PRESENT_POSITION_L = 0x38


def checksum(data):
    return (~sum(data)) & 0xFF


def make_packet(sid, instruction, params):
    length = len(params) + 2
    packet = bytearray([0xFF, 0xFF, sid, length, instruction])
    packet += bytearray(params)
    packet.append(checksum(packet[2:]))
    return packet


def read_status_packet(ser, timeout_s=0.18):
    deadline = time.time() + timeout_s

    prev = None
    while time.time() < deadline:
        b = ser.read(1)
        if not b:
            continue
        cur = b[0]
        if prev == 0xFF and cur == 0xFF:
            break
        prev = cur
    else:
        return None

    rest = ser.read(3)
    if len(rest) < 3:
        return None

    sid = rest[0]
    length = rest[1]
    status = rest[2]

    remain = ser.read(length - 1)
    if len(remain) < length - 1:
        return None

    params = list(remain[:-1])
    recv_checksum = remain[-1]
    calc_checksum = checksum([sid, length, status] + params)

    if recv_checksum != calc_checksum:
        return None

    return sid, status, params


def read_deg(ser, sid):
    pkt = make_packet(sid, READ, [ADDR_PRESENT_POSITION_L, 2])
    ser.reset_input_buffer()
    ser.write(pkt)
    ser.flush()
    time.sleep(0.004)

    resp = read_status_packet(ser)
    if resp is None:
        return None

    rid, status, params = resp
    if rid != sid or len(params) < 2:
        return None

    raw = params[0] | (params[1] << 8)
    deg = raw * 360.0 / 4095.0
    return raw, deg, status


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--leader-port", required=True)
    parser.add_argument("--follower-port", required=True)
    parser.add_argument("--leader-id", type=int, required=True)
    parser.add_argument("--follower-id", type=int, required=True)
    parser.add_argument("--hz", type=float, default=2)
    args = parser.parse_args()

    with serial.Serial(args.leader_port, 1000000, timeout=0.03) as ls, \
         serial.Serial(args.follower_port, 1000000, timeout=0.03) as fs:

        print("[INFO] read only. No movement command will be sent.")
        print("[INFO] Ctrl+C to stop")

        while True:
            l = read_deg(ls, args.leader_id)
            f = read_deg(fs, args.follower_id)

            print(f"L{args.leader_id}={l} | F{args.follower_id}={f}")
            time.sleep(1.0 / args.hz)


if __name__ == "__main__":
    main()
