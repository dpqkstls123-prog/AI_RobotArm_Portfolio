import argparse
import numpy as np
from ikpy.chain import Chain

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--urdf", default="./SO101/so101_new_calib.urdf")
    ap.add_argument("--x", type=float, default=0.20)
    ap.add_argument("--y", type=float, default=0.00)
    ap.add_argument("--z", type=float, default=0.10)
    args = ap.parse_args()

    chain = Chain.from_urdf_file(
        args.urdf,
        active_links_mask=[False, True, True, True, True, False, False]
    )

    target = [args.x, args.y, args.z]
    print("[TARGET XYZ]", target)

    ik = chain.inverse_kinematics(target_position=target)
    ik_deg = np.rad2deg(ik)

    print("\n[IK RESULT]")
    for i, link in enumerate(chain.links):
        print(f"{i:02d} {link.name:25s} rad={ik[i]: .4f} deg={ik_deg[i]: .2f}")

    print("\n[JOINT DEG CANDIDATES]")
    print(f"ID1 shoulder_pan   = {ik_deg[1]: .2f}")
    print(f"ID2 shoulder_lift  = {ik_deg[2]: .2f}")
    print(f"ID3 elbow_flex     = {ik_deg[3]: .2f}")
    print(f"ID4 wrist_flex     = {ik_deg[4]: .2f}")
    print(f"ID5 wrist_roll     = fixed manually")

if __name__ == '__main__':
    main()
