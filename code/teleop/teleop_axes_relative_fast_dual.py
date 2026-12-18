#!/usr/bin/env python3
import argparse
import time
import serial

READ = 0x02
WRITE = 0x03

ADDR_PRESENT_POSITION_L = 0x38
ADDR_ACC = 0x29

FOLLOWER_SAFE = {
    1: (80, 270),
    2: (68, 280),
    3: (80, 265),
    4: (90, 255),
    5: (15, 345),
    6: (78, 200),
}


def checksum(data):
    return (~sum(data)) & 0xFF


def make_packet(sid, instruction, params):
    length = len(params) + 2
    packet = bytearray([0xFF, 0xFF, sid, length, instruction])
    packet += bytearray(params)
    packet.append(checksum(packet[2:]))
    return packet


def send_packet(ser, sid, instruction, params):
    packet = make_packet(sid, instruction, params)
    ser.write(packet)
    ser.flush()
    time.sleep(0.0015)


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

    return {
        "id": sid,
        "length": length,
        "status": status,
        "params": params,
    }


def read_position_raw(ser, sid):
    pkt = make_packet(sid, READ, [ADDR_PRESENT_POSITION_L, 2])

    ser.reset_input_buffer()
    ser.write(pkt)
    ser.flush()
    time.sleep(0.004)

    resp = read_status_packet(ser, timeout_s=0.18)
    if resp is None:
        return None
    if resp["id"] != sid:
        return None
    if len(resp["params"]) < 2:
        return None

    low = resp["params"][0]
    high = resp["params"][1]
    return low | (high << 8)


def raw_to_deg(raw):
    return raw * 360.0 / 4095.0


def read_deg(ser, sid):
    raw = read_position_raw(ser, sid)
    if raw is None:
        return None
    return raw_to_deg(raw)


def deg_to_pos(degrees):
    degrees = max(0.0, min(360.0, float(degrees)))
    pos = int(degrees / 360.0 * 4095)
    return max(0, min(4095, pos))


def move_to(ser, sid, degrees, speed=700, acc=12):
    pos = deg_to_pos(degrees)
    speed = int(max(0, min(4095, speed)))
    acc = int(max(0, min(254, acc)))

    params = [
        ADDR_ACC,
        acc,
        pos & 0xFF,
        (pos >> 8) & 0xFF,
        0x00,
        0x00,
        speed & 0xFF,
        (speed >> 8) & 0xFF,
    ]

    send_packet(ser, sid, WRITE, params)


def clamp(x, lo, hi):
    return max(lo, min(hi, x))


def angle_diff_deg(now, prev):
    return (now - prev + 180.0) % 360.0 - 180.0


def parse_id_float_map(text):
    result = {}
    if text is None or text.strip() == "":
        return result

    for item in text.split(","):
        item = item.strip()
        if not item:
            continue
        sid, val = item.split(":")
        result[int(sid.strip())] = float(val.strip())

    return result


def parse_invert_list(text):
    if text is None or text.strip() == "":
        return set()
    return set(int(x.strip()) for x in text.split(",") if x.strip())


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--leader-port", required=True)
    parser.add_argument("--follower-port", required=True)
    parser.add_argument("--baud", type=int, default=1000000)

    parser.add_argument("--leader-ids", nargs="+", type=int, required=True)
    parser.add_argument("--follower-ids", nargs="+", type=int, required=True)

    parser.add_argument("--hz", type=float, default=10.0)
    parser.add_argument("--max-step-deg", type=float, default=10.0)
    parser.add_argument("--speed", type=int, default=700)
    parser.add_argument("--acc", type=int, default=12)
    parser.add_argument("--deadband-deg", type=float, default=0.15)
    parser.add_argument("--axis-scale", default="")
    parser.add_argument("--scale", type=float, default=1.0)
    parser.add_argument("--invert-followers", default="")
    parser.add_argument("--max-leader-jump-deg", type=float, default=30.0)
    parser.add_argument("--settle-sec", type=float, default=1.0)

    args = parser.parse_args()

    if len(args.leader_ids) != len(args.follower_ids):
        raise SystemExit("leader-ids and follower-ids length must match")

    axis_scale = parse_id_float_map(args.axis_scale)
    invert_followers = parse_invert_list(args.invert_followers)
    dt = 1.0 / args.hz

    print("[INFO] dual-port fast teleop started")
    print(f"[INFO] leader_port   = {args.leader_port}")
    print(f"[INFO] follower_port = {args.follower_port}")
    print(f"[INFO] leader_ids    = {args.leader_ids}")
    print(f"[INFO] follower_ids  = {args.follower_ids}")
    print(f"[INFO] axis_scale    = {axis_scale}")
    print(f"[INFO] invert        = {sorted(invert_followers)}")
    print("[INFO] Ctrl+C to stop")

    with serial.Serial(args.leader_port, args.baud, timeout=0.03) as leader_ser, \
         serial.Serial(args.follower_port, args.baud, timeout=0.03) as follower_ser:

        time.sleep(0.2)
        print(f"[INFO] settling for {args.settle_sec:.1f} sec...")
        time.sleep(args.settle_sec)

        leader_prev = {}
        leader_unwrapped_delta = {}
        follower_start = {}
        last_cmd = {}

        print("[INFO] reading initial positions...")

        for leader_id, follower_id in zip(args.leader_ids, args.follower_ids):
            ld = read_deg(leader_ser, leader_id)
            fd = read_deg(follower_ser, follower_id)

            if ld is None:
                raise RuntimeError(f"failed to read leader ID {leader_id}")
            if fd is None:
                raise RuntimeError(f"failed to read follower ID {follower_id}")

            leader_prev[leader_id] = ld
            leader_unwrapped_delta[leader_id] = 0.0
            follower_start[follower_id] = fd
            last_cmd[follower_id] = fd

            print(f"[INIT] L{leader_id}={ld:.2f} deg, F{follower_id}={fd:.2f} deg")

        print("[INFO] teleop running...")

        try:
            while True:
                loop_start = time.time()

                for leader_id, follower_id in zip(args.leader_ids, args.follower_ids):
                    leader_now = read_deg(leader_ser, leader_id)

                    if leader_now is None:
                        print(f"[WARN] failed to read leader ID {leader_id}")
                        continue

                    leader_jump = angle_diff_deg(leader_now, leader_prev[leader_id])

                    if abs(leader_jump) > args.max_leader_jump_deg:
                        print(
                            f"[WARN] L{leader_id} jump ignored: "
                            f"prev={leader_prev[leader_id]:.2f}, "
                            f"now={leader_now:.2f}, jump={leader_jump:.2f}"
                        )
                        continue

                    leader_unwrapped_delta[leader_id] += leader_jump
                    leader_prev[leader_id] = leader_now

                    delta = leader_unwrapped_delta[leader_id]

                    if follower_id in invert_followers:
                        delta = -delta

                    scale = axis_scale.get(follower_id, args.scale)

                    # If leader has not moved enough, do not clamp the follower into safe range.
                    # This prevents sudden movement at startup when the current servo angle is outside
                    # the nominal safe range because of physical assembly/wrap-around.
                    if abs(delta * scale) < args.deadband_deg:
                        continue

                    target_deg = follower_start[follower_id] + delta * scale

                    # Relative teleop에서는 시작 자세 기준으로 따라가야 하므로
                    # absolute safe clamp를 기본 적용하지 않는다.
                    target_deg = clamp(target_deg, 0.0, 360.0)

                    prev_cmd = last_cmd[follower_id]
                    diff = target_deg - prev_cmd

                    if abs(diff) < args.deadband_deg:
                        continue

                    if abs(diff) > args.max_step_deg:
                        target_deg = prev_cmd + args.max_step_deg * (1 if diff > 0 else -1)

                    last_cmd[follower_id] = target_deg

                    print(
                        f"L{leader_id}: {leader_now:7.2f} "
                        f"delta={delta:7.2f} "
                        f"-> F{follower_id}: {target_deg:7.2f}"
                    )

                    move_to(
                        follower_ser,
                        follower_id,
                        target_deg,
                        speed=args.speed,
                        acc=args.acc,
                    )

                    time.sleep(0.002)

                elapsed = time.time() - loop_start
                sleep_time = dt - elapsed
                if sleep_time > 0:
                    time.sleep(sleep_time)

        except KeyboardInterrupt:
            print("\n[INFO] stopped")


if __name__ == "__main__":
    main()
