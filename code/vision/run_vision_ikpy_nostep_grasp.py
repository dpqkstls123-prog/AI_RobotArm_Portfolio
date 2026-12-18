import os
import time
import json
import argparse
import importlib.util
from pathlib import Path

import serial
import numpy as np
from ikpy.chain import Chain

# 기존 코드의 카메라/Gemini/서보 함수 재사용
spec = importlib.util.spec_from_file_location("policy", "run_subphase_policy_test.py")
policy = importlib.util.module_from_spec(spec)
spec.loader.exec_module(policy)

FOLLOWER_IDS = [1, 2, 3, 4, 5, 6]


def clamp(x, lo, hi):
    return max(lo, min(hi, x))


def median_depth(depth, x, y, r=5):
    h, w = depth.shape[:2]
    x = int(clamp(x, 0, w - 1))
    y = int(clamp(y, 0, h - 1))
    x0, x1 = max(0, x - r), min(w, x + r + 1)
    y0, y1 = max(0, y - r), min(h, y + r + 1)
    patch = depth[y0:y1, x0:x1]
    valid = patch[patch > 0]
    if valid.size == 0:
        return 0.0
    return float(np.median(valid))


def capture_and_detect(args):
    redist = os.environ.get("OPENNI2_REDIST", "")
    if not redist:
        raise RuntimeError("OPENNI2_REDIST is not set")

    print("[INFO] capturing Astra RGB/depth...")
    rgb, depth, rgb_path, depth_path = policy.capture_astra(redist, args.prefix)

    print("[INFO] asking Gemini for target...")
    gemini = policy.ask_gemini_target(rgb_path, args.target, args.gemini_model)
    print("[GEMINI JSON]", gemini)

    if not gemini.get("object_detected", False):
        raise RuntimeError("Gemini did not detect target")

    conf = float(gemini.get("confidence", 0.0))
    if conf < args.min_confidence:
        raise RuntimeError(f"Gemini confidence too low: {conf:.3f}")

    # 기존 ask_gemini_target 출력은 target_point=[y,x] 형태로 쓰였음
    raw_y, raw_x = gemini["target_point"]
    target_x = float(raw_x) + args.target_x_offset_px
    target_y = float(raw_y) + args.target_y_offset_px

    h, w = depth.shape[:2]

    # Gemini 좌표가 1024계열이면 depth image 크기로 변환
    if target_x > w or target_y > h:
        depth_x = int(round(target_x / 1024.0 * w))
        depth_y = int(round(target_y / 1024.0 * h))
    else:
        depth_x = int(round(target_x))
        depth_y = int(round(target_y))

    depth_x = int(clamp(depth_x, 0, w - 1))
    depth_y = int(clamp(depth_y, 0, h - 1))

    if args.grasp_mode == "roi-depth":
        orig_target_uses_1024 = (target_x > w or target_y > h)
        depth_x, depth_y, depth_mm = roi_depth_target(depth, depth_x, depth_y, args)

        if orig_target_uses_1024:
            target_x = float(depth_x) / float(w) * 1024.0
            target_y = float(depth_y) / float(h) * 1024.0
        else:
            target_x = float(depth_x)
            target_y = float(depth_y)
    else:
        depth_mm = median_depth(depth, depth_x, depth_y, args.depth_radius_px)

    print("[TARGET]")
    print(f"  target_x = {target_x:.1f}")
    print(f"  target_y = {target_y:.1f}")
    print(f"  depth_xy = {depth_x}, {depth_y}")
    print(f"  depth_mm = {depth_mm:.1f}")

    if depth_mm <= 0:
        raise RuntimeError("Invalid depth")

    return {
        "gemini": gemini,
        "target_x": target_x,
        "target_y": target_y,
        "depth_x": depth_x,
        "depth_y": depth_y,
        "depth_mm": depth_mm,
        "rgb_path": str(rgb_path),
        "depth_path": str(depth_path),
    }



def roi_depth_target(depth, depth_x, depth_y, args):
    h, w = depth.shape[:2]

    rx = int(args.roi_half_width_px)
    ry = int(args.roi_half_height_px)

    x1 = max(0, depth_x - rx)
    x2 = min(w, depth_x + rx + 1)
    y1 = max(0, depth_y - ry)
    y2 = min(h, depth_y + ry + 1)

    roi = depth[y1:y2, x1:x2].astype("float32")
    valid = roi[(roi > args.roi_depth_min_mm) & (roi < args.roi_depth_max_mm)]

    if valid.size < 20:
        print("[ROI_DEPTH] not enough valid pixels, fallback to point depth")
        return depth_x, depth_y, median_depth(depth, depth_x, depth_y, args.depth_radius_px)

    near_depth = float(np.percentile(valid, args.roi_depth_percentile))
    mask = (roi > 0) & (np.abs(roi - near_depth) <= args.roi_depth_band_mm)

    ys, xs = np.where(mask)
    if xs.size < 20:
        print("[ROI_DEPTH] not enough cluster pixels, fallback to point depth")
        return depth_x, depth_y, median_depth(depth, depth_x, depth_y, args.depth_radius_px)

    new_x = x1 + int(round(float(np.median(xs))))
    new_y = y1 + int(round(float(np.median(ys))))
    new_depth = float(np.median(roi[mask]))

    print("[ROI_DEPTH]")
    print(f"  roi=({x1},{y1})-({x2},{y2})")
    print(f"  near_depth={near_depth:.1f}, cluster_pixels={xs.size}")
    print(f"  adjusted_depth_xy=({new_x},{new_y}), depth_mm={new_depth:.1f}")

    return new_x, new_y, new_depth

def target_to_ik_xyz(args, info):
    """
    중심 기준점에서 target_x/depth 차이를 IK target XYZ로 변환.
    처음에는 단순 선형 변환으로 시작한다.

    calib_target_x/y/depth:
      기준 물체 위치의 Gemini target/depth 값

    calib_ik_x/y/z:
      그 기준 위치에 대응시키고 싶은 IK target XYZ
      예: x=0.20, y=0.00, z=0.10
    """

    dx_px = float(info["target_x"]) - float(args.calib_target_x)
    dy_px = float(info["target_y"]) - float(args.calib_target_y)
    dz_mm = float(info["depth_mm"]) - float(args.calib_depth_mm)

    # 좌우: target_x 변화 -> IK y 변화
    ik_y = args.calib_ik_y + dx_px * args.k_px_to_ik_y

    # 거리: depth 변화 -> IK x 변화
    # depth가 작아졌다는 것은 카메라에 가까워졌다는 뜻.
    # 부호는 실제 배치 보고 바꿀 수 있게 옵션으로 둠.
    # Forward reach:
    # - depth correction: closer object -> less reach, farther object -> more reach
    # - side correction: when target moves left/right from center, add extra reach
    side_px = abs(dx_px)
    ik_x = args.calib_ik_x + dz_mm * args.k_depth_to_ik_x + side_px * args.k_side_to_ik_x

    # 화면 y 또는 depth 변화로 높이 z 보정
    ik_z = args.calib_ik_z + dy_px * args.k_px_to_ik_z + dz_mm * args.k_depth_to_ik_z

    print("[IK BIAS]")
    print(f"  x_bias={args.ik_x_bias:.4f}, y_bias={args.ik_y_bias:.4f}, z_bias={args.ik_z_bias:.4f}")

    ik_x += float(args.ik_x_bias)
    ik_y += float(args.ik_y_bias)
    ik_z += float(args.ik_z_bias)

    ik_x = clamp(ik_x, args.ik_x_min, args.ik_x_max)
    ik_y = clamp(ik_y, args.ik_y_min, args.ik_y_max)
    ik_z = clamp(ik_z, args.ik_z_min, args.ik_z_max)

    print("[IK TARGET]")
    print(f"  dx_px = {dx_px:.2f}")
    print(f"  dy_px = {dy_px:.2f}")
    print(f"  dz_mm = {dz_mm:.2f}")
    print(f"  side_px = {abs(dx_px):.2f}")
    print(f"  ik_xyz = [{ik_x:.4f}, {ik_y:.4f}, {ik_z:.4f}]")

    return [ik_x, ik_y, ik_z], {"dx_px": dx_px, "dy_px": dy_px, "dz_mm": dz_mm}


def ik_to_servo_pose(args, ik_xyz):
    chain = Chain.from_urdf_file(
        args.urdf,
        active_links_mask=[False, True, True, True, True, False, False]
    )

    ik = chain.inverse_kinematics(target_position=ik_xyz)
    deg = np.rad2deg(ik)

    joint = {
        1: float(deg[1]),
        2: float(deg[2]),
        3: float(deg[3]),
        4: float(deg[4]),
    }

    servo = {
        1: 178 + args.dir1 * joint[1],
        2: 178 + args.dir2 * joint[2],
        3: 178 + args.dir3 * joint[3],
        4: 180 + args.dir4 * joint[4],
        5: args.wrist_roll_servo,
        6: args.gripper_open_deg,
    }

    servo[1] = clamp(servo[1], 80, 270)
    servo[2] = clamp(servo[2], 68, 280)
    servo[3] = clamp(servo[3], 80, 265)
    servo[4] = clamp(servo[4], 90, 275)
    servo[5] = clamp(servo[5], 15, 345)
    servo[6] = clamp(servo[6], 78, 200)

    print("[IK JOINT DEG]")
    print(f"  shoulder_pan  = {joint[1]:.2f}")
    print(f"  shoulder_lift = {joint[2]:.2f}")
    print(f"  elbow_flex    = {joint[3]:.2f}")
    print(f"  wrist_flex    = {joint[4]:.2f}")

    print("[SERVO POSE]")
    print("  " + ", ".join([f"ID{sid}={servo[sid]:.2f}" for sid in [1,2,3,4,5,6]]))

    return servo, joint


def send_pose_once(ser, pose, speed, acc, label="pose"):
    print(f"[SEND] {label}")
    for sid in [1, 2, 3, 4, 5, 6]:
        deg = float(pose[sid])
        print(f"  ID{sid} -> {deg:.2f}")
        policy.move_to(ser, sid, deg, speed=speed, acc=acc)


def read_pose_safe(ser):
    try:
        p = policy.read_follower_pose(ser)
        return {sid: float(p[sid]) for sid in FOLLOWER_IDS}
    except Exception as e:
        print("[WARN] read pose failed:", e)
        return None


def main():
    ap = argparse.ArgumentParser()

    ap.add_argument("--port", required=True)
    ap.add_argument("--baud", type=int, default=1000000)
    ap.add_argument("--urdf", default="./SO101/so101_new_calib.urdf")

    ap.add_argument("--target", default="cube")
    ap.add_argument("--gemini-model", default="gemini-robotics-er-1.6-preview")
    ap.add_argument("--prefix", default="vision_ikpy")
    ap.add_argument("--min-confidence", type=float, default=0.85)
    ap.add_argument("--depth-radius-px", type=int, default=5)
    ap.add_argument("--grasp-mode", choices=["point", "roi-depth"], default="point")
    ap.add_argument("--roi-half-width-px", type=int, default=45)
    ap.add_argument("--roi-half-height-px", type=int, default=35)
    ap.add_argument("--roi-depth-percentile", type=float, default=25.0)
    ap.add_argument("--roi-depth-band-mm", type=float, default=40.0)
    ap.add_argument("--roi-depth-min-mm", type=float, default=250.0)
    ap.add_argument("--roi-depth-max-mm", type=float, default=1200.0)

    ap.add_argument("--speed", type=int, default=500)
    ap.add_argument("--acc", type=int, default=8)

    # 현재 center dry-run 기준값
    ap.add_argument("--calib-target-x", type=float, default=305.0)
    ap.add_argument("--calib-target-y", type=float, default=655.0)
    ap.add_argument("--calib-depth-mm", type=float, default=595.0)

    # 기준 물체 위치를 IK 좌표계 어디로 보낼지
    ap.add_argument("--calib-ik-x", type=float, default=0.20)
    ap.add_argument("--calib-ik-y", type=float, default=0.00)
    ap.add_argument("--calib-ik-z", type=float, default=0.10)

    # pixel/depth -> IK xyz 변환 계수
    # 시작값은 보수적으로. 필요하면 부호/크기 조정.
    ap.add_argument("--k-px-to-ik-y", type=float, default=0.00035)
    ap.add_argument("--k-px-to-ik-z", type=float, default=0.00000)
    ap.add_argument("--k-depth-to-ik-x", type=float, default=0.00040)
    ap.add_argument("--k-side-to-ik-x", type=float, default=0.0)
    ap.add_argument("--k-depth-to-ik-z", type=float, default=0.00000)
    # Final IK target bias in meters.
    # Use this for hardware/tool offset calibration.
    ap.add_argument("--ik-x-bias", type=float, default=0.0)
    ap.add_argument("--ik-y-bias", type=float, default=0.0)
    ap.add_argument("--ik-z-bias", type=float, default=0.0)

    ap.add_argument("--target-x-offset-px", type=float, default=0.0)
    ap.add_argument("--target-y-offset-px", type=float, default=0.0)

    # IK target 안전 범위
    ap.add_argument("--ik-x-min", type=float, default=0.12)
    ap.add_argument("--ik-x-max", type=float, default=0.28)
    ap.add_argument("--ik-y-min", type=float, default=-0.12)
    ap.add_argument("--ik-y-max", type=float, default=0.12)
    ap.add_argument("--ik-z-min", type=float, default=0.04)
    ap.add_argument("--ik-z-max", type=float, default=0.18)

    # IK joint deg -> servo deg 방향
    ap.add_argument("--dir1", type=float, default=1.0)
    ap.add_argument("--dir2", type=float, default=1.0)
    ap.add_argument("--dir3", type=float, default=1.0)
    ap.add_argument("--dir4", type=float, default=1.0)

    ap.add_argument("--wrist-roll-servo", type=float, default=90.0)
    ap.add_argument("--gripper-open-deg", type=float, default=180.0)
    ap.add_argument("--gripper-close-deg", type=float, default=110.0)
    ap.add_argument("--gripper-speed", type=int, default=900)
    ap.add_argument("--gripper-acc", type=int, default=30)

    ap.add_argument("--pose-hold-sec", type=float, default=0.8)
    ap.add_argument("--pre-open-hold-sec", type=float, default=0.6)
    ap.add_argument("--close-hold-sec", type=float, default=1.0)

    ap.add_argument("--stop-after-pose", action="store_true")
    ap.add_argument("--do-lift", action="store_true")
    ap.add_argument("--lift-elbow-offset-deg", type=float, default=-10.0)
    ap.add_argument("--lift-hold-sec", type=float, default=0.8)
    ap.add_argument("--move-to-box", action="store_true")
    ap.add_argument("--box-id1", type=float, default=225.0)
    ap.add_argument("--box-id2", type=float, default=155.0)
    ap.add_argument("--box-id3", type=float, default=220.0)
    ap.add_argument("--box-id4", type=float, default=190.0)
    ap.add_argument("--box-id5", type=float, default=180.0)
    ap.add_argument("--box-speed", type=int, default=350)
    ap.add_argument("--box-acc", type=int, default=5)
    ap.add_argument("--box-servo-gap-sec", type=float, default=0.15)
    ap.add_argument("--box-hold-sec", type=float, default=1.0)
    ap.add_argument("--release-at-box", action="store_true")
    ap.add_argument("--release-hold-sec", type=float, default=1.0)
    ap.add_argument("--box-drop-before-release", action="store_true")
    ap.add_argument("--drop-id1", type=float, default=150.0)
    ap.add_argument("--drop-id2", type=float, default=140.0)
    ap.add_argument("--drop-id3", type=float, default=225.0)
    ap.add_argument("--drop-id4", type=float, default=195.0)
    ap.add_argument("--drop-id5", type=float, default=180.0)
    ap.add_argument("--drop-speed", type=int, default=150)
    ap.add_argument("--drop-acc", type=int, default=3)
    ap.add_argument("--drop-servo-gap-sec", type=float, default=0.20)
    ap.add_argument("--drop-hold-sec", type=float, default=0.8)

    ap.add_argument("--dry-run", action="store_true")
    ap.add_argument("--execute-robot", action="store_true")

    args = ap.parse_args()

    info = capture_and_detect(args)
    ik_xyz, correction = target_to_ik_xyz(args, info)
    servo_pose, joint_deg = ik_to_servo_pose(args, ik_xyz)

    audit = {
        "prefix": args.prefix,
        "target": info,
        "correction": correction,
        "ik_xyz": ik_xyz,
        "ik_joint_deg": joint_deg,
        "servo_pose": {str(k): float(v) for k, v in servo_pose.items()},
    }
    audit_path = f"{args.prefix}_ikpy_audit.json"
    Path(audit_path).write_text(json.dumps(audit, indent=2, ensure_ascii=False))
    print(f"[AUDIT] saved {audit_path}")

    if args.dry_run or not args.execute_robot:
        print("[DRY RUN] robot execution disabled.")
        return

    print("[INFO] opening serial:", args.port)
    ser = serial.Serial(args.port, args.baud, timeout=0.2)
    time.sleep(0.2)

    p0 = read_pose_safe(ser)
    if p0:
        print("[CURRENT POSE]")
        print("  " + ", ".join([f"ID{sid}={p0[sid]:.2f}" for sid in FOLLOWER_IDS]))

    print(f"[STEP] pre-open gripper ID6 -> {args.gripper_open_deg:.2f}")
    policy.move_to(ser, 6, args.gripper_open_deg, speed=args.gripper_speed, acc=args.gripper_acc)
    time.sleep(args.pre_open_hold_sec)

    print("[STEP] move to IK pose")
    send_pose_once(ser, servo_pose, args.speed, args.acc, label="ik_pose")
    time.sleep(args.pose_hold_sec)

    if args.stop_after_pose:
        print("[STOP] stop after IK pose")
        return

    print(f"[STEP] close gripper ID6 -> {args.gripper_close_deg:.2f}")
    policy.move_to(ser, 6, args.gripper_close_deg, speed=args.gripper_speed, acc=args.gripper_acc)
    time.sleep(args.close_hold_sec)


    if args.move_to_box:
        print("[STEP] move to box pose")
        box_pose = [
            (2, args.box_id2),
            (3, args.box_id3),
            (4, args.box_id4),
            (1, args.box_id1),
            (5, args.box_id5),
        ]
        for sid, deg in box_pose:
            print(f"  ID{sid} -> {deg:.2f}")
            policy.move_to(ser, sid, deg, speed=args.box_speed, acc=args.box_acc)
            time.sleep(args.box_servo_gap_sec)

        time.sleep(args.box_hold_sec)

        if args.box_drop_before_release:
            print("[STEP] lower into box before release")
            drop_pose = [
                (1, args.drop_id1),
                (2, args.drop_id2),
                (3, args.drop_id3),
                (4, args.drop_id4),
                (5, args.drop_id5),
            ]
            for sid, deg in drop_pose:
                print(f"  ID{sid} -> {deg:.2f}")
                policy.move_to(ser, sid, deg, speed=args.drop_speed, acc=args.drop_acc)
                time.sleep(args.drop_servo_gap_sec)
            time.sleep(args.drop_hold_sec)

        if args.release_at_box:
            print(f"[STEP] release at box ID6 -> {args.gripper_open_deg:.2f}")
            policy.move_to(ser, 6, args.gripper_open_deg, speed=args.gripper_speed, acc=args.gripper_acc)
            time.sleep(args.release_hold_sec)
    if args.do_lift:
        print("[STEP] lift")
        current = read_pose_safe(ser)
        if current is None:
            raise RuntimeError("cannot read pose before lift")

        lift_pose = dict(current)
        lift_pose[3] = lift_pose[3] + float(args.lift_elbow_offset_deg)
        lift_pose[6] = float(args.gripper_close_deg)

        send_pose_once(ser, lift_pose, args.speed, args.acc, label="lift_pose")
        time.sleep(args.lift_hold_sec)

    print("[DONE] vision IKPy no-step grasp complete")


if __name__ == "__main__":
    main()
