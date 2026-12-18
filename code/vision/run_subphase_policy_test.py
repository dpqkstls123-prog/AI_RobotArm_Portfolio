#!/usr/bin/env python3
import argparse
import json
import os
import re
import time
from pathlib import Path

import cv2
import numpy as np
import serial
from PIL import Image
from google import genai
from openni import openni2


FOLLOWER_IDS = [1, 2, 3, 4, 5, 6]
SUBPHASES = [
    "approach_early",
    "approach_mid",
    "approach_late",
    "grasp",
    "lift",
    "move_to_box",
    "release",
]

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


def read_status_packet(ser, tx_echo=None, timeout_s=0.18):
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

        error = third
        params = list(remain[:-1])
        recv_checksum = remain[-1]
        calc_checksum = checksum([sid, length, error] + params)

        if recv_checksum != calc_checksum:
            continue

        return {
            "id": sid,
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
    if resp is None or resp["id"] != sid:
        return None

    params = resp["params"]
    if len(params) < 2:
        return None

    return params[0] | (params[1] << 8)


def raw_to_deg(raw):
    return raw * 360.0 / 4095.0


def read_deg(ser, sid):
    raw = read_position_raw(ser, sid)
    if raw is None:
        return None
    return raw_to_deg(raw)


def deg_to_pos(deg):
    deg = max(0.0, min(360.0, float(deg)))
    return int(deg / 360.0 * 4095)


def move_to(ser, sid, deg, speed, acc):
    pos = deg_to_pos(deg)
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

    pkt = make_packet(sid, WRITE, params)
    ser.write(pkt)
    ser.flush()
    time.sleep(0.002)


def clamp(x, lo, hi):
    return max(lo, min(hi, x))


def extract_json(text):
    text = text.strip()
    text = re.sub(r"^```json\s*", "", text)
    text = re.sub(r"^```\s*", "", text)
    text = re.sub(r"\s*```$", "", text)

    try:
        return json.loads(text)
    except json.JSONDecodeError:
        pass

    m = re.search(r"\{.*\}", text, re.DOTALL)
    if not m:
        raise ValueError(f"No JSON object found:\n{text}")

    return json.loads(m.group(0))


def capture_astra(redist, prefix):
    openni2.initialize(redist)
    dev = openni2.Device.open_any()

    color_stream = dev.create_color_stream()
    depth_stream = dev.create_depth_stream()

    color_stream.start()
    depth_stream.start()
    time.sleep(0.7)

    color_frame = color_stream.read_frame()
    cw, ch = color_frame.width, color_frame.height
    color_buf = color_frame.get_buffer_as_uint8()
    rgb = np.frombuffer(color_buf, dtype=np.uint8).reshape((ch, cw, 3)).copy()

    depth_frame = depth_stream.read_frame()
    dw, dh = depth_frame.width, depth_frame.height
    depth_buf = depth_frame.get_buffer_as_uint16()
    depth = np.frombuffer(depth_buf, dtype=np.uint16).reshape((dh, dw)).copy()

    color_stream.stop()
    depth_stream.stop()
    openni2.unload()

    rgb_path = f"{prefix}_policy_rgb.png"
    bgr = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
    cv2.imwrite(rgb_path, bgr)

    depth_path = f"{prefix}_policy_depth.npy"
    np.save(depth_path, depth)

    return rgb, depth, rgb_path, depth_path


def ask_gemini_target(image_path, target, model):
    client = genai.Client()
    img = Image.open(image_path)

    prompt = f"""
You are helping a robot arm locate a target object.

Target request: "{target}"

Return ONLY valid JSON. Do not include markdown.

JSON schema:
{{
  "object_detected": true or false,
  "target_label": "short object name or null",
  "target_point": [y, x],
  "confidence": 0.0,
  "reason": "brief Korean reason"
}}

Coordinate rule:
- target_point must be [y, x] normalized to 0~1000.
- y=0 is top, y=1000 is bottom.
- x=0 is left, x=1000 is right.
- If target is not visible, use target_point=null.
"""

    resp = client.models.generate_content(
        model=model,
        contents=[prompt, img],
    )

    print("[GEMINI RAW]")
    print(resp.text)

    return extract_json(resp.text)


def normalized_yx_to_pixel(target_point, width, height):
    y_norm, x_norm = target_point
    x = int(round((float(x_norm) / 1000.0) * (width - 1)))
    y = int(round((float(y_norm) / 1000.0) * (height - 1)))
    x = max(0, min(width - 1, x))
    y = max(0, min(height - 1, y))
    return x, y


def median_depth_at(depth, x, y, radius):
    h, w = depth.shape

    x0 = max(0, x - radius)
    x1 = min(w, x + radius + 1)
    y0 = max(0, y - radius)
    y1 = min(h, y + radius + 1)

    patch = depth[y0:y1, x0:x1]
    valid = patch[(patch > 0) & (patch < 10000)]

    if valid.size == 0:
        return None, 0

    return int(np.median(valid)), int(valid.size)


def make_preview(rgb, x, y, radius, out_path, label):
    bgr = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
    cv2.circle(bgr, (x, y), radius, (0, 0, 255), 2)
    cv2.drawMarker(
        bgr,
        (x, y),
        (0, 255, 255),
        markerType=cv2.MARKER_CROSS,
        markerSize=24,
        thickness=2,
    )
    cv2.putText(
        bgr,
        label,
        (max(0, x - 100), max(25, y - 20)),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.6,
        (0, 255, 255),
        2,
    )
    cv2.imwrite(out_path, bgr)


def load_phase_models(model_dir):
    models = {}

    for phase in SUBPHASES:
        path = Path(model_dir) / f"{phase}_target_delta_mlp.npz"
        if not path.exists():
            raise FileNotFoundError(f"missing model: {path}")

        data = np.load(path, allow_pickle=True)
        models[phase] = {k: data[k] for k in data.files}
        print(f"[OK] loaded {phase}: {path}")

    return models


def forward_model(model, x_raw):
    x_mean = model["x_mean"]
    x_std = model["x_std"]
    y_mean = model["y_mean"]
    y_std = model["y_std"]

    x = (x_raw - x_mean) / x_std
    x = x.reshape(1, -1).astype(np.float32)

    z1 = x @ model["W1"] + model["b1"]
    h1 = np.maximum(z1, 0)

    z2 = h1 @ model["W2"] + model["b2"]
    h2 = np.maximum(z2, 0)

    y_norm = h2 @ model["W3"] + model["b3"]
    y = y_norm.reshape(-1) * y_std + y_mean
    return y.astype(np.float32)


def read_follower_pose(ser):
    pose = {}
    for sid in FOLLOWER_IDS:
        deg = read_deg(ser, sid)
        if deg is None:
            raise RuntimeError(f"failed to read follower ID {sid}")
        pose[sid] = deg
    return pose


def build_input(follower_pose, target_x_norm, target_y_norm, target_depth_norm):
    follower_vec = np.array(
        [float(follower_pose[sid]) for sid in FOLLOWER_IDS],
        dtype=np.float32,
    )

    x = np.concatenate([
        follower_vec / 360.0,
        np.array(
            [target_x_norm, target_y_norm, target_depth_norm],
            dtype=np.float32,
        ),
    ])

    return x, follower_vec


def parse_phase_durations(text):
    default = {
        "approach_early": 2.0,
        "approach_mid": 2.0,
        "approach_late": 2.0,
        "grasp": 1.2,
        "lift": 2.0,
        "move_to_box": 2.0,
        "release": 1.5,
    }

    if not text:
        return default

    for item in text.split(","):
        if not item.strip():
            continue
        k, v = item.split(":")
        default[k.strip()] = float(v.strip())

    return default


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", required=True)
    parser.add_argument("--baud", type=int, default=1000000)
    parser.add_argument("--model-dir", default="teleop_so101/models/subphase_split")
    parser.add_argument("--target", default="cigarette pack or small rectangular box")
    parser.add_argument("--gemini-model", default="gemini-2.5-flash")
    parser.add_argument("--prefix", default="policy_test")
    parser.add_argument("--depth-radius-px", type=int, default=12)
    parser.add_argument("--target-x-offset-norm", type=float, default=0.0)
    parser.add_argument("--target-y-offset-norm", type=float, default=0.0)

    parser.add_argument("--hz", type=float, default=5.0)
    parser.add_argument("--speed", type=int, default=500)
    parser.add_argument("--acc", type=int, default=8)
    parser.add_argument("--max-delta-deg", type=float, default=2.0)
    parser.add_argument("--max-step-deg", type=float, default=4.0)
    parser.add_argument("--phase-durations", default="")

    # Optional grasp/release helpers.
    # These force only follower ID 6 during grasp/release phases.
    parser.add_argument("--force-grasp-gripper-deg", type=float, default=None)
    parser.add_argument("--force-release-gripper-deg", type=float, default=None)
    parser.add_argument("--force-approach-gripper-deg", type=float, default=None)
    parser.add_argument("--grasp-close-after-ratio", type=float, default=0.55)
    # Unity-style grasp stability helpers
    parser.add_argument("--pre-close-hold-sec", type=float, default=0.0)
    parser.add_argument("--soft-gripper-close", action="store_true")
    parser.add_argument("--soft-gripper-steps", type=int, default=6)
    parser.add_argument("--soft-gripper-hold-sec", type=float, default=0.25)
    # Final close after grasp phase: keep reach motion unchanged, then close only gripper.
    parser.add_argument("--final-close-after-grasp", action="store_true")
    parser.add_argument("--final-pose-deg", type=str, default="")
    parser.add_argument("--final-pose-delta-deg", type=str, default="")
    parser.add_argument("--final-pose-steps", type=int, default=10)
    parser.add_argument("--final-pose-hold-sec", type=float, default=0.3)
    parser.add_argument("--final-close-steps", type=int, default=8)
    parser.add_argument("--final-close-hold-sec", type=float, default=0.4)
    parser.add_argument("--interactive-final-adjust", action="store_true")
    parser.add_argument("--interactive-adjust-step-deg", type=float, default=0.5)
    parser.add_argument("--final-preclose-wrist-pitch-offset-deg", type=float, default=0.0)
    parser.add_argument("--keep-gripper-closed-after-final-close", action="store_true")
    parser.add_argument("--stop-after-final-close", action="store_true")
    parser.add_argument("--stop-after-phase", type=str, default="")
    parser.add_argument("--latch-gripper-after-close", action="store_true")

    # Safety clamp during approach_late/grasp.
    # Use these only after checking your servo direction.
    parser.add_argument("--grasp-elbow-min-deg", type=float, default=None)
    parser.add_argument("--grasp-elbow-max-deg", type=float, default=None)
    parser.add_argument("--grasp-wrist-pitch-min-deg", type=float, default=None)
    parser.add_argument("--grasp-wrist-pitch-max-deg", type=float, default=None)

    # Optional minimal lift after grasp, inspired by Unity minimal lift.
    parser.add_argument("--post-grasp-min-lift-shoulder-offset-deg", type=float, default=0.0)
    parser.add_argument("--post-grasp-min-lift-elbow-offset-deg", type=float, default=0.0)
    parser.add_argument("--post-grasp-min-lift-steps", type=int, default=8)
    parser.add_argument("--post-grasp-min-lift-hold-sec", type=float, default=0.25)

    # Optional wrist roll helper for rectangular objects.
    # ID 5 is wrist roll.
    parser.add_argument("--force-grasp-wrist-roll-deg", type=float, default=None)

    # Optional height/orientation helper during approach_late/grasp.
    # Positive wrist pitch offset usually points the gripper more downward on this arm.
    parser.add_argument("--grasp-wrist-pitch-offset-deg", type=float, default=0.0)
    parser.add_argument("--grasp-shoulder-offset-deg", type=float, default=0.0)
    parser.add_argument("--grasp-elbow-offset-deg", type=float, default=0.0)

    # Direct phase send:
    # calculate policy at each step, but send servo commands only at the end of each phase.
    parser.add_argument("--direct-phase-send", action="store_true")
    parser.add_argument("--direct-final-motion", action="store_true")
    parser.add_argument("--execute-robot", action="store_true")
    args = parser.parse_args()

    redist = os.environ.get("OPENNI2_REDIST")
    if not redist:
        raise SystemExit("OPENNI2_REDIST is not set")

    print("[INFO] loading phase split models...")
    models = load_phase_models(args.model_dir)

    print("[INFO] capturing Astra RGB/depth...")
    rgb, depth, rgb_path, depth_path = capture_astra(redist, args.prefix)

    print("[INFO] asking Gemini for target...")
    gemini_result = ask_gemini_target(rgb_path, args.target, args.gemini_model)
    print("[GEMINI JSON]", gemini_result)

    if not gemini_result.get("object_detected") or gemini_result.get("target_point") is None:
        raise SystemExit("[FAIL] target not detected")

    h, w = rgb.shape[:2]
    x, y = normalized_yx_to_pixel(gemini_result["target_point"], w, h)

    dh, dw = depth.shape
    dx = int(round(x * (dw - 1) / max(1, w - 1)))
    dy = int(round(y * (dh - 1) / max(1, h - 1)))

    depth_mm, valid_count = median_depth_at(depth, dx, dy, args.depth_radius_px)

    if depth_mm is None:
        raise SystemExit("[FAIL] no valid depth around target")

    preview_path = f"{args.prefix}_policy_target_preview.png"
    make_preview(
        rgb,
        x,
        y,
        args.depth_radius_px,
        preview_path,
        gemini_result.get("target_label") or args.target,
    )

    target_y_raw, target_x_raw = gemini_result["target_point"]

    # Apply intentional target offset for asymmetric gripper.
    # Coordinates are still in Gemini normalized 0~1000 space.
    target_x_adj = float(target_x_raw) + float(args.target_x_offset_norm)
    target_y_adj = float(target_y_raw) + float(args.target_y_offset_norm)

    target_x_adj = float(np.clip(target_x_adj, 0, 1000))
    target_y_adj = float(np.clip(target_y_adj, 0, 1000))

    target_x_norm = target_x_adj / 1000.0
    target_y_norm = target_y_adj / 1000.0
    target_depth_norm = float(np.clip(depth_mm, 0, 2000)) / 2000.0

    print("[TARGET OFFSET]")
    print(f"  raw target yx = {[target_y_raw, target_x_raw]}")
    print(f"  offset x/y    = {[args.target_x_offset_norm, args.target_y_offset_norm]}")
    print(f"  adjusted yx   = {[target_y_adj, target_x_adj]}")

    print("[TARGET]")
    print(f"  label       = {gemini_result.get('target_label')}")
    print(f"  norm yx     = {gemini_result['target_point']}")
    print(f"  rgb xy      = {[x, y]}")
    print(f"  depth xy    = {[dx, dy]}")
    print(f"  depth_mm    = {depth_mm}")
    print(f"  valid_depth = {valid_count}")
    print(f"  preview     = {preview_path}")

    phase_durations = parse_phase_durations(args.phase_durations)
    print("[INFO] phase durations:", phase_durations)

    dt = 1.0 / args.hz

    with serial.Serial(args.port, args.baud, timeout=0.03) as ser:
        time.sleep(0.2)

        print("[INFO] reading initial follower pose...")
        pose = read_follower_pose(ser)
        print("[INIT]", {sid: round(pose[sid], 2) for sid in FOLLOWER_IDS})

        if not args.execute_robot:
            print()
            print("[DRY RUN] execute_robot is OFF. Robot will NOT move.")
            print("[DRY RUN] Showing one prediction per phase.")

            for phase in SUBPHASES:
                x_raw, follower_vec = build_input(
                    pose,
                    target_x_norm,
                    target_y_norm,
                    target_depth_norm,
                )
                pred_delta = forward_model(models[phase], x_raw)
                pred_delta = np.clip(pred_delta, -args.max_delta_deg, args.max_delta_deg)
                pred_action = follower_vec + pred_delta

                print(f"[{phase}]")
                for sid, cur, d, act in zip(FOLLOWER_IDS, follower_vec, pred_delta, pred_action):
                    print(f"  ID {sid}: cur={cur:.2f}, delta={d:+.2f}, target={act:.2f}")

            print("[DONE] dry-run complete.")
            return

        print()
        print("[EXECUTE] Robot movement ENABLED.")
        print("[WARN] Keep your hand near power switch / Ctrl+C.")
        time.sleep(1.0)

        last_cmd = {sid: pose[sid] for sid in FOLLOWER_IDS}
        if args.direct_final_motion:
            print("[DIRECT FINAL MOTION] forcing final motion steps to 1")
            args.final_pose_steps = 1
            args.final_close_steps = 1
            args.post_grasp_min_lift_steps = 1
        final_gripper_closed = False
        gripper_latched_closed = False

        try:
            for phase in SUBPHASES:
                if phase == "grasp" and args.pre_close_hold_sec > 0:
                    print(f"[UNITY-STYLE] pre-close hold {args.pre_close_hold_sec:.2f}s before grasp close")
                    # Keep current pose and let the arm settle before closing.
                    if args.force_approach_gripper_deg is not None:
                        try:
                            move_to(ser, 6, float(args.force_approach_gripper_deg), speed=args.speed, acc=args.acc)
                        except Exception as e:
                            print("[WARN] failed to keep gripper open during pre-close hold:", e)
                    time.sleep(args.pre_close_hold_sec)

                duration = phase_durations.get(phase, 1.0)
                steps = max(1, int(round(duration * args.hz)))

                print(f"[PHASE] {phase}, duration={duration}s, steps={steps}")

                for step in range(steps):
                    loop_start = time.time()

                    pose = read_follower_pose(ser)
                    x_raw, follower_vec = build_input(
                        pose,
                        target_x_norm,
                        target_y_norm,
                        target_depth_norm,
                    )

                    pred_delta = forward_model(models[phase], x_raw)
                    pred_delta = np.clip(pred_delta, -args.max_delta_deg, args.max_delta_deg)

                    pred_action = follower_vec + pred_delta

                    # Gripper override for actual pick/place testing.
                    # ID 6 is the gripper in FOLLOWER_IDS.
                    if args.force_grasp_wrist_roll_deg is not None and phase in ["approach_late", "grasp"]:
                        wrist_roll_idx = FOLLOWER_IDS.index(5)
                        pred_action[wrist_roll_idx] = float(args.force_grasp_wrist_roll_deg)

                    if phase in ["approach_mid", "approach_late", "grasp"] and args.grasp_shoulder_offset_deg != 0.0:
                        shoulder_idx = FOLLOWER_IDS.index(2)
                        pred_action[shoulder_idx] = pred_action[shoulder_idx] + float(args.grasp_shoulder_offset_deg)

                    if phase in ["approach_mid", "approach_late", "grasp"] and args.grasp_elbow_offset_deg != 0.0:
                        elbow_idx = FOLLOWER_IDS.index(3)
                        pred_action[elbow_idx] = pred_action[elbow_idx] + float(args.grasp_elbow_offset_deg)

                    if phase in ["approach_mid", "approach_late", "grasp"] and args.grasp_wrist_pitch_offset_deg != 0.0:
                        wrist_pitch_idx = FOLLOWER_IDS.index(4)
                        pred_action[wrist_pitch_idx] = pred_action[wrist_pitch_idx] + float(args.grasp_wrist_pitch_offset_deg)

                    # Keep gripper open during approach_late and early grasp.
                    if phase in ["approach_late", "grasp"] and args.force_approach_gripper_deg is not None:
                        gripper_idx = FOLLOWER_IDS.index(6)
                        pred_action[gripper_idx] = float(args.force_approach_gripper_deg)

                    # Close gripper only after a given ratio of the grasp phase.
                    # Unity-style soft close: instead of jumping directly to close angle,
                    # interpolate from open angle to close angle over the remaining grasp phase.
                    if phase == "grasp" and args.force_grasp_gripper_deg is not None:
                        gripper_idx = FOLLOWER_IDS.index(6)
                        grasp_progress = step / max(1, steps - 1)

                        if grasp_progress >= args.grasp_close_after_ratio:
                            close_deg = float(args.force_grasp_gripper_deg)
                            if args.latch_gripper_after_close:
                                gripper_latched_closed = True

                            if args.soft_gripper_close:
                                if args.force_approach_gripper_deg is not None:
                                    open_deg = float(args.force_approach_gripper_deg)
                                else:
                                    open_deg = float(follower_vec[gripper_idx])

                                denom = max(1e-6, 1.0 - float(args.grasp_close_after_ratio))
                                t = (grasp_progress - float(args.grasp_close_after_ratio)) / denom
                                t = max(0.0, min(1.0, t))

                                # Quantize into steps so the servo closes in visible stages.
                                soft_steps = max(1, int(args.soft_gripper_steps))
                                t = round(t * soft_steps) / soft_steps

                                pred_action[gripper_idx] = open_deg + (close_deg - open_deg) * t
                            else:
                                pred_action[gripper_idx] = close_deg

                    if phase == "release" and args.force_release_gripper_deg is not None:
                        gripper_idx = FOLLOWER_IDS.index(6)
                        pred_action[gripper_idx] = float(args.force_release_gripper_deg)

                    # Safety clamp during final approach/grasp.
                    # This prevents elbow/wrist pitch from going into floor-scraping poses.
                    if phase in ["approach_late", "grasp"]:
                        if args.grasp_elbow_min_deg is not None or args.grasp_elbow_max_deg is not None:
                            elbow_idx = FOLLOWER_IDS.index(3)
                            lo = -1e9 if args.grasp_elbow_min_deg is None else float(args.grasp_elbow_min_deg)
                            hi =  1e9 if args.grasp_elbow_max_deg is None else float(args.grasp_elbow_max_deg)
                            pred_action[elbow_idx] = max(lo, min(hi, float(pred_action[elbow_idx])))

                        if args.grasp_wrist_pitch_min_deg is not None or args.grasp_wrist_pitch_max_deg is not None:
                            wrist_pitch_idx = FOLLOWER_IDS.index(4)
                            lo = -1e9 if args.grasp_wrist_pitch_min_deg is None else float(args.grasp_wrist_pitch_min_deg)
                            hi =  1e9 if args.grasp_wrist_pitch_max_deg is None else float(args.grasp_wrist_pitch_max_deg)
                            pred_action[wrist_pitch_idx] = max(lo, min(hi, float(pred_action[wrist_pitch_idx])))

                    # keep gripper closed until release once latch is active
                    if args.latch_gripper_after_close and gripper_latched_closed and phase != "release":
                        if args.force_grasp_gripper_deg is not None:
                            gripper_idx = FOLLOWER_IDS.index(6)
                            pred_action[gripper_idx] = float(args.force_grasp_gripper_deg)

                    # keep gripper closed after final close until release
                    if args.keep_gripper_closed_after_final_close and final_gripper_closed and phase != 'release':
                        if args.force_grasp_gripper_deg is not None:
                            gripper_idx = FOLLOWER_IDS.index(6)
                            pred_action[gripper_idx] = float(args.force_grasp_gripper_deg)

                    # Direct phase send mode:
                    # In normal mode, send every step.
                    # In direct mode, calculate every step but send only at the final step of each phase.
                    send_this_step = (not args.direct_phase_send) or (step == steps - 1)

                    if send_this_step:
                        for idx, sid in enumerate(FOLLOWER_IDS):
                            target_deg = float(pred_action[idx])
                            target_deg = clamp(target_deg, 0.0, 360.0)

                            prev = last_cmd[sid]
                            diff = target_deg - prev

                            if abs(diff) > args.max_step_deg:
                                target_deg = prev + args.max_step_deg * (1 if diff > 0 else -1)

                            last_cmd[sid] = target_deg
                            move_to(ser, sid, target_deg, speed=args.speed, acc=args.acc)

                        if step % max(1, int(args.hz)) == 0:
                            print(
                                f"  [{phase}] step={step}/{steps} "
                                f"pose={[round(pose[s],1) for s in FOLLOWER_IDS]} "
                                f"delta={[round(float(d),2) for d in pred_delta]}"
                            )

                        elapsed = time.time() - loop_start
                    # In direct-phase-send mode, some steps do not send servo commands,
                    # so elapsed may not be defined. Treat that case as elapsed=0.
                    elapsed_safe = locals().get("elapsed", 0.0)
                    if dt - elapsed_safe > 0:
                        time.sleep(dt - elapsed_safe)

                # Final close after grasp phase:
                # keep arm pose as-is and close only gripper at the very end of grasp.
                if phase == "grasp" and args.final_close_after_grasp and args.force_grasp_gripper_deg is not None:
                    print("[FINAL CLOSE] closing gripper only after grasp phase")
                    if args.interactive_final_adjust:
                        print("")
                        print("[INTERACTIVE FINAL ADJUST]")
                        print("  Commands:")
                        print("    2 +0.5   / 2 -0.5   : shoulder ID2 nudge")
                        print("    3 +0.5   / 3 -0.5   : elbow ID3 nudge")
                        print("    4 +0.5   / 4 -0.5   : wrist pitch ID4 nudge")
                        print("    6 95                : gripper ID6 absolute close/open")
                        print("    close               : close gripper to force_grasp_gripper_deg")
                        print("    pose                : print current follower pose")
                        print("    go                  : finish adjust and continue final close")
                        print("    q                   : stop here")
                        print("")

                        while True:
                            try:
                                pose_i = read_follower_pose(ser)
                                print("[POSE] " + " ".join([f"ID{sid}={float(pose_i[sid]):.2f}" for sid in FOLLOWER_IDS]))
                            except Exception as e:
                                print("[WARN] pose read failed:", e)

                            cmd = input("final-adjust> ").strip()
                            if cmd == "":
                                continue

                            if cmd.lower() in ["go", "done", "continue"]:
                                break

                            if cmd.lower() in ["q", "quit", "stop"]:
                                print("[STOP] user stopped at interactive final adjust")
                                return

                            if cmd.lower() == "pose":
                                continue

                            if cmd.lower() == "close":
                                if args.force_grasp_gripper_deg is not None:
                                    g = float(args.force_grasp_gripper_deg)
                                    print(f"[CMD] close gripper ID6 -> {g}")
                                    move_to(ser, 6, g, speed=args.speed, acc=args.acc)
                                    last_cmd[6] = g
                                continue

                            parts = cmd.split()
                            if len(parts) != 2:
                                print("[WARN] command format: <id> <delta_or_abs>, example: 3 -0.5 or 6 95")
                                continue

                            try:
                                sid = int(parts[0])
                                val = float(parts[1])
                            except Exception:
                                print("[WARN] parse failed")
                                continue

                            if sid not in FOLLOWER_IDS:
                                print("[WARN] invalid servo id:", sid)
                                continue

                            try:
                                pose_i = read_follower_pose(ser)
                                cur = float(pose_i[sid])
                            except Exception:
                                cur = float(last_cmd.get(sid, 0.0))

                            # For ID6 gripper:
                            #   "6 95"  -> absolute angle 95 deg
                            #   "6 +1"  -> delta +1 deg from current
                            #   "6 -1"  -> delta -1 deg from current
                            # For other joints, values are always delta.
                            raw_val = parts[1].strip()

                            if sid == 6:
                                if raw_val.startswith("+") or raw_val.startswith("-"):
                                    target = cur + val
                                else:
                                    target = val
                            else:
                                target = cur + val

                            print(f"[CMD] ID{sid}: {cur:.2f} -> {target:.2f}")
                            move_to(ser, sid, target, speed=args.speed, acc=args.acc)
                            last_cmd[sid] = target
                            time.sleep(0.40)

                        print("[INTERACTIVE FINAL ADJUST] done")
                        print("")

                    try:
                        pose_now = read_follower_pose(ser)
                        current_g = float(pose_now[6])
                    except Exception:
                        current_g = float(last_cmd.get(6, args.force_approach_gripper_deg if args.force_approach_gripper_deg is not None else 180.0))

                    # Final small wrist pitch correction before closing gripper.
                    # Positive value usually points the gripper more downward on this arm.
                    if args.final_preclose_wrist_pitch_offset_deg != 0.0:
                        print(f"[FINAL PRECLOSE] wrist pitch offset {args.final_preclose_wrist_pitch_offset_deg:.2f} deg")
                        try:
                            pose_now2 = read_follower_pose(ser)
                            current_wrist = float(pose_now2[4])
                        except Exception:
                            current_wrist = float(last_cmd.get(4, 0.0))

                        target_wrist = current_wrist + float(args.final_preclose_wrist_pitch_offset_deg)
                        wrist_steps = 5
                        for kk in range(wrist_steps):
                            aa = (kk + 1) / wrist_steps
                            ww = current_wrist + (target_wrist - current_wrist) * aa
                            move_to(ser, 4, ww, speed=args.speed, acc=args.acc)
                            last_cmd[4] = ww
                            time.sleep(dt)

                    # Apply fixed final pose before closing gripper.
                    # Example: --final-pose-deg "1:150.5,2:206.5,3:157.5,4:259.3,5:49.9"
                    if args.final_pose_delta_deg:
                        print(f"[FINAL POSE DELTA] applying relative final pose correction: {args.final_pose_delta_deg}")

                        try:
                            pose_now_fd = read_follower_pose(ser)
                            start_pose_fd = {sid: float(pose_now_fd[sid]) for sid in FOLLOWER_IDS}
                        except Exception:
                            start_pose_fd = {sid: float(last_cmd.get(sid, 0.0)) for sid in FOLLOWER_IDS}

                        target_pose_fd = dict(start_pose_fd)

                        for item in args.final_pose_delta_deg.split(","):
                            item = item.strip()
                            if not item:
                                continue
                            sid_s, delta_s = item.split(":")
                            sid = int(sid_s.strip())
                            delta = float(delta_s.strip())
                            if sid in FOLLOWER_IDS:
                                target_pose_fd[sid] = start_pose_fd[sid] + delta

                        fp_steps = max(1, int(args.final_pose_steps))
                        for kk in range(fp_steps):
                            aa = (kk + 1) / fp_steps
                            for sid in FOLLOWER_IDS:
                                deg = start_pose_fd[sid] + (target_pose_fd[sid] - start_pose_fd[sid]) * aa
                                move_to(ser, sid, deg, speed=args.speed, acc=args.acc)
                                last_cmd[sid] = deg
                            time.sleep(dt)

                        if args.final_pose_hold_sec > 0:
                            time.sleep(float(args.final_pose_hold_sec))

                    if args.final_pose_deg:
                        print(f"[FINAL POSE] applying final pose override: {args.final_pose_deg}")

                        try:
                            pose_now_fp = read_follower_pose(ser)
                            start_pose_fp = {sid: float(pose_now_fp[sid]) for sid in FOLLOWER_IDS}
                        except Exception:
                            start_pose_fp = {sid: float(last_cmd.get(sid, 0.0)) for sid in FOLLOWER_IDS}

                        target_pose_fp = dict(start_pose_fp)

                        for item in args.final_pose_deg.split(","):
                            item = item.strip()
                            if not item:
                                continue
                            sid_s, deg_s = item.split(":")
                            sid = int(sid_s.strip())
                            deg = float(deg_s.strip())
                            if sid in FOLLOWER_IDS:
                                target_pose_fp[sid] = deg

                        fp_steps = max(1, int(args.final_pose_steps))
                        for kk in range(fp_steps):
                            aa = (kk + 1) / fp_steps
                            for sid in FOLLOWER_IDS:
                                # final pose should not close gripper unless ID6 is explicitly included
                                deg = start_pose_fp[sid] + (target_pose_fp[sid] - start_pose_fp[sid]) * aa
                                move_to(ser, sid, deg, speed=args.speed, acc=args.acc)
                                last_cmd[sid] = deg
                            time.sleep(dt)

                        if args.final_pose_hold_sec > 0:
                            time.sleep(float(args.final_pose_hold_sec))

                    target_g = float(args.force_grasp_gripper_deg)
                    close_steps = max(1, int(args.final_close_steps))

                    for k in range(close_steps):
                        a = (k + 1) / close_steps
                        g = current_g + (target_g - current_g) * a
                        move_to(ser, 6, g, speed=args.speed, acc=args.acc)
                        last_cmd[6] = g
                        time.sleep(dt)

                    final_gripper_closed = True

                    if args.final_close_hold_sec > 0:
                        time.sleep(float(args.final_close_hold_sec))

                    if args.stop_after_final_close:
                        print("[STOP] stop after final close requested")
                        break

                if args.stop_after_phase and phase == args.stop_after_phase:
                    print(f"[STOP] stop after phase requested: {phase}")
                    break

                # Unity-style minimal lift after grasp:
                # after closing, lift only a tiny amount before the normal lift phase.
                if phase == "grasp" and (
                    args.post_grasp_min_lift_shoulder_offset_deg != 0.0
                    or args.post_grasp_min_lift_elbow_offset_deg != 0.0
                ):
                    print("[UNITY-STYLE] post-grasp minimal lift")
                    pose_now = read_follower_pose(ser)
                    start_pose = {sid: float(pose_now[sid]) for sid in FOLLOWER_IDS}

                    target_pose = dict(start_pose)
                    target_pose[2] = target_pose[2] + float(args.post_grasp_min_lift_shoulder_offset_deg)
                    target_pose[3] = target_pose[3] + float(args.post_grasp_min_lift_elbow_offset_deg)

                    lift_steps = max(1, int(args.post_grasp_min_lift_steps))
                    for k in range(lift_steps):
                        a = (k + 1) / lift_steps
                        for sid in FOLLOWER_IDS:
                            deg = start_pose[sid] + (target_pose[sid] - start_pose[sid]) * a
                            move_to(ser, sid, deg, speed=args.speed, acc=args.acc)
                            last_cmd[sid] = deg
                        time.sleep(dt)

                    if args.post_grasp_min_lift_hold_sec > 0:
                        time.sleep(args.post_grasp_min_lift_hold_sec)

            print("[DONE] execute complete.")

        except KeyboardInterrupt:
            print("\n[STOP] interrupted by user")


if __name__ == "__main__":
    main()
