import time
import argparse
import serial
import importlib.util
from pathlib import Path

# 기존 파일의 서보 통신 함수만 재사용
spec = importlib.util.spec_from_file_location("policy", "run_subphase_policy_test.py")
policy = importlib.util.module_from_spec(spec)
spec.loader.exec_module(policy)

FOLLOWER_IDS = [1, 2, 3, 4, 5, 6]


def parse_pose(text):
    pose = {}
    if not text:
        return pose

    for item in text.split(","):
        item = item.strip()
        if not item:
            continue
        sid_s, deg_s = item.split(":")
        pose[int(sid_s.strip())] = float(deg_s.strip())

    return pose


def read_pose_safe(ser):
    try:
        return {sid: float(policy.read_follower_pose(ser)[sid]) for sid in FOLLOWER_IDS}
    except Exception as e:
        print("[WARN] read pose failed:", e)
        return None


def send_pose_once(ser, pose, speed, acc, label="pose"):
    print(f"[SEND] {label}: " + ", ".join([f"ID{sid}={deg:.2f}" for sid, deg in pose.items()]))

    # step 없음. 목표각을 한 번만 보냄.
    for sid, deg in pose.items():
        policy.move_to(ser, sid, float(deg), speed=speed, acc=acc)


def main():
    ap = argparse.ArgumentParser()

    ap.add_argument("--port", required=True)
    ap.add_argument("--baud", type=int, default=1000000)

    ap.add_argument("--speed", type=int, default=700)
    ap.add_argument("--acc", type=int, default=12)

    ap.add_argument("--start-from-current", action="store_true")

    ap.add_argument(
        "--ready-pose",
        type=str,
        default="1:178,2:68,3:265,4:255,5:180,6:180",
        help="open ready pose",
    )

    ap.add_argument(
        "--grasp-pose",
        type=str,
        default="1:150.5,2:206.5,3:157.5,4:259.3,5:49.9,6:180",
        help="direct final grasp pose",
    )

    ap.add_argument("--gripper-close-deg", type=float, default=110.0)
    ap.add_argument("--gripper-open-deg", type=float, default=180.0)

    ap.add_argument("--ready-hold-sec", type=float, default=0.8)
    ap.add_argument("--grasp-hold-sec", type=float, default=0.8)
    ap.add_argument("--close-hold-sec", type=float, default=0.8)

    ap.add_argument("--do-lift", action="store_true")
    ap.add_argument("--lift-elbow-offset-deg", type=float, default=-10.0)
    ap.add_argument("--lift-shoulder-offset-deg", type=float, default=0.0)
    ap.add_argument("--lift-hold-sec", type=float, default=0.8)

    ap.add_argument("--release-after", action="store_true")
    ap.add_argument("--stop-after-grasp-pose", action="store_true")
    ap.add_argument("--release-hold-sec", type=float, default=0.5)

    args = ap.parse_args()

    print("[INFO] opening serial:", args.port)
    ser = serial.Serial(args.port, args.baud, timeout=0.2)
    time.sleep(0.2)

    ready_pose = parse_pose(args.ready_pose)
    grasp_pose = parse_pose(args.grasp_pose)

    print("[INFO] initial pose:")
    pose0 = read_pose_safe(ser)
    if pose0:
        print("  " + ", ".join([f"ID{sid}={pose0[sid]:.2f}" for sid in FOLLOWER_IDS]))

    if not args.start_from_current:
        print("[STEP] ready/open")
        send_pose_once(ser, ready_pose, args.speed, args.acc, label="ready")
        time.sleep(args.ready_hold_sec)

    print("[STEP] direct final grasp pose")
    send_pose_once(ser, grasp_pose, args.speed, args.acc, label="grasp_pose")
    time.sleep(args.grasp_hold_sec)

    if args.stop_after_grasp_pose:
        print("[STOP] stop after grasp pose")
        return

    print(f"[STEP] close gripper: ID6 -> {args.gripper_close_deg:.2f}")
    policy.move_to(ser, 6, args.gripper_close_deg, speed=args.speed, acc=args.acc)
    time.sleep(args.close_hold_sec)

    if args.do_lift:
        print("[STEP] direct lift")
        current = read_pose_safe(ser)
        if current is None:
            raise RuntimeError("cannot read current pose before lift")

        lift_pose = dict(current)
        lift_pose[2] = lift_pose[2] + float(args.lift_shoulder_offset_deg)
        lift_pose[3] = lift_pose[3] + float(args.lift_elbow_offset_deg)
        lift_pose[6] = float(args.gripper_close_deg)

        send_pose_once(ser, lift_pose, args.speed, args.acc, label="lift_pose")
        time.sleep(args.lift_hold_sec)

    if args.release_after:
        print(f"[STEP] release gripper: ID6 -> {args.gripper_open_deg:.2f}")
        policy.move_to(ser, 6, args.gripper_open_deg, speed=args.speed, acc=args.acc)
        time.sleep(args.release_hold_sec)

    print("[INFO] final pose:")
    pose1 = read_pose_safe(ser)
    if pose1:
        print("  " + ", ".join([f"ID{sid}={pose1[sid]:.2f}" for sid in FOLLOWER_IDS]))

    print("[DONE] no-step grasp/lift complete")


if __name__ == "__main__":
    main()
