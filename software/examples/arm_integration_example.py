"""Minimal canonical example for integrating PaXini Tactile Gripper into a robot arm stack.

Run offline without hardware:
    python software/examples/arm_integration_example.py --mock

Run on real hardware (FE-URT-1 + PaXini High-Speed Board auto-detected):
    python software/examples/arm_integration_example.py
"""

from __future__ import annotations

import argparse
import math

from paxini_gripper import (
    GripperController,
    MJCF_PATH,
    URDF_XACRO_PATH,
)
from paxini_gripper.adapters import GenericArmGripperAdapter


def main() -> None:
    parser = argparse.ArgumentParser(description="Generic robot arm integration example")
    parser.add_argument("--mock", action="store_true", help="Run offline with simulated hardware")
    parser.add_argument("--force", type=float, default=2.0, help="Target grasp normal force (N)")
    args = parser.parse_args()

    print(f"URDF Xacro : {URDF_XACRO_PATH}")
    print(f"MuJoCo MJCF: {MJCF_PATH}")

    with GripperController(mock=args.mock) as ctrl:
        ee = GenericArmGripperAdapter(ctrl)

        # 1. Open and move fingers to neutral 0 deg
        ee.release()

        # 2. Safe tactile grasp (automatically falls back to STS3250 torque if tactile is stale/offline)
        res = ee.grasp(target_force_n=args.force)
        print(
            f"Grasp -> contact={res.contact_reached} ({res.reason}, fallback={res.used_fallback}), "
            f"width={res.final_width_mm:.2f} mm, F_L={res.left_normal_force_n:.2f} N, "
            f"F_R={res.right_normal_force_n:.2f} N"
        )

        # 3. Read unified observation dict (ready for arm policy / logging / ROS)
        obs = ee.get_observation()
        print(f"TCP 6-DOF wrench (N, N*m): {obs['tcp_wrench_6d'].round(4)}")
        print(f"Left CoP (m): {obs['left_cop_m']} | taxels shape: {obs['left_taxels_n'].shape}")

        # 4. In-hand finger roll (+25 deg synchronized on both claws without moving the arm)
        ee.send_action(left_finger_rad=math.radians(25.0), right_finger_rad=math.radians(25.0))

        # 5. Return neutral and release
        ee.release()


if __name__ == "__main__":
    main()
