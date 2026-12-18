#!/usr/bin/env python3
import argparse
import json
import os
import time
from pathlib import Path

import cv2
import numpy as np
import serial

try:
    from openni import openni2
except Exception:
    openni2 = None


READ = 0x02
WRITE = 0x03

ADDR_PRESENT_POSITION_L = 0x38
ADDR_ACC = 0x29


def checksum(data):
    return (~sum(data)) & 0xFF


def make_packet(sid, instruction, params):
    length = len(params) + 2
    packet = bytearray([0xFF, 0xFF, sid, length, instruction])
    packet += bytearray(params)
    packet.append(checksum(packet[2:]))
    return bytes(packet)


def send_packet(ser, sid, instruction, params):
    pkt = make_packet(sid, instruction, params)
    ser.write(pkt)
    ser.flush()
    time.sleep(0.0015)


def read_status_packet(ser, tx_echo=None, timeout_s=0.18):
    """
    Read one valid STS status packet.
    Some adapters echo TX, so skip exact tx_echo packets.
    """
    deadline = time.time() + timeout_s

    while time.time() < deadline:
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
        third = rest[2]

        remain = ser.read(length - 1)
        if len(remain) < length - 1:
            return None

        pkt = bytes([0xFF, 0xFF, sid, length, third]) + remain

        if tx_echo is not None and pkt == tx_echo:
            continue

        # Status packet format:
        # FF FF ID LENGTH ERROR PARAMS... CHECKSUM
        error = third
        params = list(remain[:-1])
        recv_checksum = remain[-1]
        calc_checksum = checksum([sid, length, error] + params)

        if recv_checksum != calc_checksum:
            continue

        return {
            "id": sid,
            "length": length,
            "status": error,
            "params": params,
            "packet": pkt,
        }

    return None


def read_position_raw(ser, sid):
    tx = make_packet(sid, READ, [ADDR_PRESENT_POSITION_L, 2])

    ser.reset_input_buffer()
    ser.write(tx)
    ser.flush()
    time.sleep(0.004)

    resp = read_status_packet(ser, tx_echo=tx, timeout_s=0.18)
    if resp is None:
        return None

    if resp["id"] != sid:
        return None

    params = resp["params"]
    if len(params) < 2:
        return None

    low = params[0]
    high = params[1]
    raw = low | (high << 8)
    return raw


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
    # Circular diff in range [-180, 180)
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


class AstraRecorder:
    def __init__(self, redist):
        if openni2 is None:
            raise RuntimeError("openni package is not available")

        self.redist = redist
        self.dev = None
        self.color_stream = None
        self.depth_stream = None

    def start(self):
        openni2.initialize(self.redist)
        self.dev = openni2.Device.open_any()

        self.color_stream = self.dev.create_color_stream()
        self.depth_stream = self.dev.create_depth_stream()

        self.color_stream.start()
        self.depth_stream.start()
        time.sleep(0.7)

        print("[OK] Astra color/depth streams started")

    def read(self):
        color_frame = self.color_stream.read_frame()
        cw, ch = color_frame.width, color_frame.height
        color_buf = color_frame.get_buffer_as_uint8()
        rgb = np.frombuffer(color_buf, dtype=np.uint8).reshape((ch, cw, 3)).copy()

        depth_frame = self.depth_stream.read_frame()
        dw, dh = depth_frame.width, depth_frame.height
        depth_buf = depth_frame.get_buffer_as_uint16()
        depth = np.frombuffer(depth_buf, dtype=np.uint16).reshape((dh, dw)).copy()

        return rgb, depth

    def stop(self):
        try:
            if self.color_stream is not None:
                self.color_stream.stop()
            if self.depth_stream is not None:
                self.depth_stream.stop()
        finally:
            openni2.unload()


def save_camera_frame(rgb, depth, rgb_path, depth_path):
    # RGB from OpenNI is RGB, cv2 expects BGR.
    bgr = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
    cv2.imwrite(str(rgb_path), bgr)
    np.save(str(depth_path), depth)


def ensure_unique_episode_dir(base_dir, episode):
    ep_dir = base_dir / episode
    if not ep_dir.exists():
        return ep_dir

    idx = 2
    while True:
        candidate = base_dir / f"{episode}_{idx:03d}"
        if not candidate.exists():
            return candidate
        idx += 1


def main():
    parser = argparse.ArgumentParser()

    parser.add_argument("--episode", required=True)
    parser.add_argument("--task", default="SO-101 leader follower teleop recording")
    parser.add_argument("--out-dir", default="teleop_so101/datasets/raw_teleop")

    parser.add_argument("--leader-port", required=True)
    parser.add_argument("--follower-port", required=True)
    parser.add_argument("--baud", type=int, default=1000000)

    parser.add_argument("--leader-ids", nargs="+", type=int, required=True)
    parser.add_argument("--follower-ids", nargs="+", type=int, required=True)

    parser.add_argument("--duration", type=float, default=60.0)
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

    parser.add_argument("--record-camera", action="store_true")
    parser.add_argument("--camera-every-n", type=int, default=1)
    parser.add_argument("--openni-redist", default=os.environ.get("OPENNI2_REDIST", ""))

    parser.add_argument("--success", choices=["true", "false", "unknown"], default="unknown")
    parser.add_argument("--notes", default="")

    args = parser.parse_args()

    if len(args.leader_ids) != len(args.follower_ids):
        raise SystemExit("leader-ids and follower-ids length must match")

    if args.record_camera and not args.openni_redist:
        raise SystemExit("OPENNI2_REDIST is not set. Use --openni-redist or export OPENNI2_REDIST.")

    axis_scale = parse_id_float_map(args.axis_scale)
    invert_followers = parse_invert_list(args.invert_followers)

    base_dir = Path(args.out_dir)
    base_dir.mkdir(parents=True, exist_ok=True)

    ep_dir = ensure_unique_episode_dir(base_dir, args.episode)
    rgb_dir = ep_dir / "rgb"
    depth_dir = ep_dir / "depth"

    ep_dir.mkdir(parents=True, exist_ok=True)
    rgb_dir.mkdir(parents=True, exist_ok=True)
    depth_dir.mkdir(parents=True, exist_ok=True)

    frames_path = ep_dir / "frames.jsonl"
    meta_path = ep_dir / "meta.json"

    success_value = None
    if args.success == "true":
        success_value = True
    elif args.success == "false":
        success_value = False

    meta = {
        "episode_name": ep_dir.name,
        "task": args.task,
        "created_at": time.strftime("%Y-%m-%d %H:%M:%S"),
        "leader_port": args.leader_port,
        "follower_port": args.follower_port,
        "baud": args.baud,
        "leader_ids": args.leader_ids,
        "follower_ids": args.follower_ids,
        "hz": args.hz,
        "duration": args.duration,
        "max_step_deg": args.max_step_deg,
        "speed": args.speed,
        "acc": args.acc,
        "deadband_deg": args.deadband_deg,
        "scale": args.scale,
        "axis_scale": {str(k): v for k, v in axis_scale.items()},
        "invert_followers": sorted(invert_followers),
        "max_leader_jump_deg": args.max_leader_jump_deg,
        "record_camera": bool(args.record_camera),
        "camera_every_n": args.camera_every_n,
        "openni_redist": args.openni_redist if args.record_camera else None,
        "rgb": "recorded" if args.record_camera else "not_recorded",
        "depth": "recorded" if args.record_camera else "not_recorded",
        "success": success_value,
        "notes": args.notes,
    }

    with open(meta_path, "w", encoding="utf-8") as f:
        json.dump(meta, f, ensure_ascii=False, indent=2)

    print("[INFO] episode dir:", ep_dir)
    print("[INFO] meta saved:", meta_path)

    camera = None
    if args.record_camera:
        camera = AstraRecorder(args.openni_redist)
        camera.start()

    dt = 1.0 / args.hz

    print("[INFO] dual-port record teleop started")
    print(f"[INFO] leader_port   = {args.leader_port}")
    print(f"[INFO] follower_port = {args.follower_port}")
    print(f"[INFO] leader_ids    = {args.leader_ids}")
    print(f"[INFO] follower_ids  = {args.follower_ids}")
    print("[INFO] Ctrl+C to stop early")

    start_time = time.time()

    try:
        with serial.Serial(args.leader_port, args.baud, timeout=0.03) as leader_ser, \
             serial.Serial(args.follower_port, args.baud, timeout=0.03) as follower_ser, \
             open(frames_path, "w", encoding="utf-8") as frames_file:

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

            frame_index = 0

            while True:
                loop_start = time.time()
                elapsed_sec = loop_start - start_time

                if elapsed_sec >= args.duration:
                    print("[INFO] duration reached")
                    break

                warnings = []
                leader_servo_deg = {}
                follower_servo_deg = {}
                action_servo_deg = {}

                # Read leader/follower current positions
                for leader_id in args.leader_ids:
                    val = read_deg(leader_ser, leader_id)
                    if val is None:
                        warnings.append(f"failed_to_read_leader_{leader_id}")
                    else:
                        leader_servo_deg[str(leader_id)] = round(val, 3)

                for follower_id in args.follower_ids:
                    val = read_deg(follower_ser, follower_id)
                    if val is None:
                        warnings.append(f"failed_to_read_follower_{follower_id}")
                    else:
                        follower_servo_deg[str(follower_id)] = round(val, 3)

                # Teleop command generation and execution
                for leader_id, follower_id in zip(args.leader_ids, args.follower_ids):
                    if str(leader_id) not in leader_servo_deg:
                        continue

                    leader_now = leader_servo_deg[str(leader_id)]
                    leader_jump = angle_diff_deg(leader_now, leader_prev[leader_id])

                    if abs(leader_jump) > args.max_leader_jump_deg:
                        warnings.append(
                            f"leader_{leader_id}_jump_ignored_{leader_jump:.2f}"
                        )
                        continue

                    leader_unwrapped_delta[leader_id] += leader_jump
                    leader_prev[leader_id] = leader_now

                    delta = leader_unwrapped_delta[leader_id]
                    if follower_id in invert_followers:
                        delta = -delta

                    scale = axis_scale.get(follower_id, args.scale)

                    if abs(delta * scale) < args.deadband_deg:
                        action_servo_deg[str(follower_id)] = round(last_cmd[follower_id], 3)
                        continue

                    target_deg = follower_start[follower_id] + delta * scale

                    # Relative teleop: do not force old absolute safe clamp at startup.
                    target_deg = clamp(target_deg, 0.0, 360.0)

                    prev_cmd = last_cmd[follower_id]
                    diff = target_deg - prev_cmd

                    if abs(diff) < args.deadband_deg:
                        action_servo_deg[str(follower_id)] = round(prev_cmd, 3)
                        continue

                    if abs(diff) > args.max_step_deg:
                        target_deg = prev_cmd + args.max_step_deg * (1 if diff > 0 else -1)

                    last_cmd[follower_id] = target_deg
                    action_servo_deg[str(follower_id)] = round(target_deg, 3)

                    move_to(
                        follower_ser,
                        follower_id,
                        target_deg,
                        speed=args.speed,
                        acc=args.acc,
                    )

                    time.sleep(0.002)

                # Fill actions for any missing followers
                for follower_id in args.follower_ids:
                    action_servo_deg.setdefault(str(follower_id), round(last_cmd[follower_id], 3))

                rgb_rel = None
                depth_rel = None

                if args.record_camera and frame_index % max(1, args.camera_every_n) == 0:
                    try:
                        rgb, depth = camera.read()
                        rgb_rel = f"rgb/{frame_index:06d}.png"
                        depth_rel = f"depth/{frame_index:06d}.npy"
                        save_camera_frame(
                            rgb,
                            depth,
                            ep_dir / rgb_rel,
                            ep_dir / depth_rel,
                        )
                    except Exception as e:
                        warnings.append(f"camera_error_{repr(e)}")

                row = {
                    "frame_index": frame_index,
                    "timestamp": loop_start,
                    "elapsed_sec": round(elapsed_sec, 4),
                    "leader_servo_deg": leader_servo_deg,
                    "follower_servo_deg": follower_servo_deg,
                    "action_servo_deg": action_servo_deg,
                    "rgb_path": rgb_rel,
                    "depth_path": depth_rel,
                    "target_point": None,
                    "target_depth_mm": None,
                    "warnings": warnings,
                    "success": success_value,
                }

                frames_file.write(json.dumps(row, ensure_ascii=False) + "\n")
                frames_file.flush()

                if frame_index % max(1, int(args.hz)) == 0:
                    print(
                        f"[REC] frame={frame_index} "
                        f"elapsed={elapsed_sec:.1f}s "
                        f"warnings={len(warnings)}"
                    )

                frame_index += 1

                loop_elapsed = time.time() - loop_start
                sleep_time = dt - loop_elapsed
                if sleep_time > 0:
                    time.sleep(sleep_time)

    except KeyboardInterrupt:
        print("\n[INFO] stopped by user")

    finally:
        if camera is not None:
            camera.stop()

    print("[DONE] saved episode:", ep_dir)


if __name__ == "__main__":
    main()
