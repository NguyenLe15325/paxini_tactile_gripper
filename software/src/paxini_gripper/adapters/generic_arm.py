"""Framework-agnostic Python adapter for attaching PaXini Gripper to any robot arm.

Designed to plug cleanly into reBot B601 RS (LeRobot, custom Python controllers,
or any 6-DOF manipulator) as a self-contained 3-DOF tactile end-effector.
"""

from __future__ import annotations

from typing import Any

import numpy as np

from paxini_gripper.controller import GraspResult, GripperController


class GenericArmGripperAdapter:
    """Normalized observation/action end-effector adapter for generic arm pipelines.

    Action space (3-DOF):
      [width_norm (0..1), left_finger_rad (-pi/2..+pi/2), right_finger_rad (-pi/2..+pi/2)]
    Observation dict:
      joint_positions, width_mm, width_norm, left_finger_rad, right_finger_rad,
      left_force_base_n, right_force_base_n, left_normal_force_n, right_normal_force_n,
      left_taxels_n, right_taxels_n
    """

    JOINT_NAMES = (
        "left_slider_joint",
        "right_slider_joint",
        "left_finger_joint",
        "right_finger_joint",
    )

    def __init__(self, controller: GripperController) -> None:
        self.ctrl = controller

    def get_observation(self) -> dict[str, Any]:
        st = self.ctrl.get_state()
        geom = self.ctrl.cfg.geometry
        span = max(geom.max_width_mm - geom.min_width_mm, 1e-6)
        width_norm = float(np.clip((st.width_mm - geom.min_width_mm) / span, 0.0, 1.0))
        return {
            "joint_names": self.JOINT_NAMES,
            "joint_positions": np.array(
                [st.slide_m, st.slide_m, st.left_finger_rad, st.right_finger_rad],
                dtype=np.float64,
            ),
            "width_mm": st.width_mm,
            "width_norm": width_norm,
            "left_finger_rad": st.left_finger_rad,
            "right_finger_rad": st.right_finger_rad,
            "left_force_base_n": np.array(st.left_force_base_n, dtype=np.float64),
            "right_force_base_n": np.array(st.right_force_base_n, dtype=np.float64),
            "left_torque_base_nm": np.array(st.left_torque_base_nm, dtype=np.float64),
            "right_torque_base_nm": np.array(st.right_torque_base_nm, dtype=np.float64),
            "tcp_wrench_6d": np.array([*st.tcp_force_base_n, *st.tcp_torque_base_nm], dtype=np.float64),
            "left_cop_m": st.tactile.left.cop_m,
            "right_cop_m": st.tactile.right.cop_m,
            "left_normal_force_n": st.tactile.left.normal_force_n,
            "right_normal_force_n": st.tactile.right.normal_force_n,
            "left_taxels_n": st.tactile.left.taxels_n,
            "right_taxels_n": st.tactile.right.taxels_n,
            "timestamp": st.timestamp,
        }

    def send_action(
        self,
        *,
        width_norm: float | None = None,
        width_mm: float | None = None,
        left_finger_rad: float | None = None,
        right_finger_rad: float | None = None,
    ) -> None:
        if width_norm is not None:
            geom = self.ctrl.cfg.geometry
            w = geom.min_width_mm + float(np.clip(width_norm, 0.0, 1.0)) * (geom.max_width_mm - geom.min_width_mm)
            self.ctrl.set_width(w)
        elif width_mm is not None:
            self.ctrl.set_width(width_mm)

        if left_finger_rad is not None or right_finger_rad is not None:
            cur = self.ctrl.get_finger_angles()
            l_deg = float(np.degrees(left_finger_rad)) if left_finger_rad is not None else cur.left_deg
            r_deg = float(np.degrees(right_finger_rad)) if right_finger_rad is not None else cur.right_deg
            self.ctrl.set_finger_angles(l_deg, r_deg)

    def grasp(self, target_force_n: float = 2.0) -> GraspResult:
        return self.ctrl.grasp_until_contact(target_force_n=target_force_n)

    def release(self) -> None:
        self.ctrl.reset_neutral(open_jaws=True)
