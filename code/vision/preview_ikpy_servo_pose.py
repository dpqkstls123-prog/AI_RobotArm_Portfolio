import argparse
import numpy as np
from ikpy.chain import Chain

def clamp(x, lo, hi):
    return max(lo, min(hi, x))

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--urdf", default="./SO101/so101_new_calib.urdf")
    ap.add_argument("--x", type=float, required=True)
    ap.add_argument("--y", type=float, required=True)
    ap.add_argument("--z", type=float, required=True)

    # 방향은 나중에 실제 테스트하면서 바꿀 수 있게 옵션화
    ap.add_argument("--dir1", type=float, default=1.0)
    ap.add_argument("--dir2", type=float, default=1.0)
    ap.add_argument("--dir3", type=float, default=1.0)
    ap.add_argument("--dir4", type=float, default=1.0)

    ap.add_argument("--wrist-roll-servo", type=float, default=90.0)
    ap.add_argument("--gripper-servo", type=float, default=180.0)

    args = ap.parse_args()

    chain = Chain.from_urdf_file(
        args.urdf,
        active_links_mask=[False, True, True, True, True, False, False]
    )

    target = [args.x, args.y, args.z]
    ik = chain.inverse_kinematics(target_position=target)
    deg = np.rad2deg(ik)

    joint = {
        1: deg[1],
        2: deg[2],
        3: deg[3],
        4: deg[4],
    }

    servo = {
        1: 178 + args.dir1 * joint[1],
        2: 178 + args.dir2 * joint[2],
        3: 178 + args.dir3 * joint[3],
        4: 180 + args.dir4 * joint[4],
        5: args.wrist_roll_servo,
        6: args.gripper_servo,
    }

    # 안전 범위 clamp
    servo[1] = clamp(servo[1], 80, 270)
    servo[2] = clamp(servo[2], 68, 280)
    servo[3] = clamp(servo[3], 80, 265)
    servo[4] = clamp(servo[4], 90, 275)
    servo[5] = clamp(servo[5], 15, 345)
    servo[6] = clamp(servo[6], 78, 200)

    print("[TARGET XYZ]", target)

    print("\n[IK JOINT DEG]")
    for sid in [1, 2, 3, 4]:
        print(f"ID{sid}: {joint[sid]: .2f}")

    print("\n[SERVO PREVIEW]")
    for sid in [1, 2, 3, 4, 5, 6]:
        print(f"ID{sid}: {servo[sid]: .2f}")

    print("\n[POSE STRING]")
    print(",".join([f"{sid}:{servo[sid]:.2f}" for sid in [1,2,3,4,5,6]]))

if __name__ == "__main__":
    main()
