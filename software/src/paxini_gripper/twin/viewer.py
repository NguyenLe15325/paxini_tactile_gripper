"""Live MuJoCo 3D digital twin for PaXini Tactile Gripper v2.0.0.

Mirrors:
  - Parallel jaw opening (left_slider_joint & right_slider_joint)
  - Independent ±160° finger rotations (left_finger_joint & right_finger_joint)
  - Real-time pad contact intensity coloring (blue -> yellow -> red by normal force)
  - 3D tactile resultant force arrows rendered directly on both CP-L5325-Omega sensor pads
"""

from __future__ import annotations

import math
import time
from pathlib import Path
from typing import Callable

import numpy as np

from paxini_gripper.controller import GripperController, GripperState
from paxini_gripper.tactile_geometry import load_default_taxel_geometry

DEFAULT_SCENE_XML = Path(__file__).resolve().parents[3] / "description" / "mjcf" / "scene.xml"


def _force_to_rgba(force_n: float, max_force_n: float = 8.0) -> np.ndarray:
    """Map normal contact force (N) to an intuitive blue -> cyan -> yellow -> red RGBA."""
    t = min(max(force_n / max(max_force_n, 1e-3), 0.0), 1.0)
    if t < 0.05:
        return np.array([0.15, 0.55, 0.85, 0.95], dtype=np.float32)
    if t < 0.5:
        u = (t - 0.05) / 0.45
        return np.array([0.15 + 0.85 * u, 0.75 + 0.20 * u, 0.85 * (1.0 - u), 0.98], dtype=np.float32)
    u = (t - 0.5) / 0.5
    return np.array([1.0, 0.95 * (1.0 - u), 0.05, 1.0], dtype=np.float32)


class GripperDigitalTwin:
    """Kinematic & visual MuJoCo digital twin synchronized to a GripperController."""

    def __init__(
        self,
        scene_xml: str | Path | None = None,
        *,
        force_arrow_scale_m_per_n: float = 0.015,
        max_arrow_len_m: float = 0.09,
        max_color_force_n: float = 8.0,
    ) -> None:
        try:
            import mujoco
        except ImportError as exc:
            raise RuntimeError(
                "MuJoCo is required for the digital twin viewer. Install with: pip install mujoco"
            ) from exc

        self._mj = mujoco
        self.scene_xml = Path(scene_xml) if scene_xml is not None else DEFAULT_SCENE_XML
        self.force_arrow_scale = force_arrow_scale_m_per_n
        self.max_arrow_len_m = max_arrow_len_m
        self.max_color_force_n = max_color_force_n

        self.model = mujoco.MjModel.from_xml_path(str(self.scene_xml))
        self.data = mujoco.MjData(self.model)

        self._qpos_left_slide = self._joint_qpos_adr("left_slider_joint")
        self._qpos_right_slide = self._joint_qpos_adr("right_slider_joint")
        self._qpos_left_finger = self._joint_qpos_adr("left_finger_joint")
        self._qpos_right_finger = self._joint_qpos_adr("right_finger_joint")

        self._site_left = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_SITE, "left_tactile_site")
        self._site_right = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_SITE, "right_tactile_site")
        self._taxel_geom = load_default_taxel_geometry()

    def _joint_qpos_adr(self, joint_name: str) -> int:
        jid = self._mj.mj_name2id(self.model, self._mj.mjtObj.mjOBJ_JOINT, joint_name)
        if jid < 0:
            raise ValueError(f"Joint {joint_name!r} not found in MJCF {self.scene_xml}.")
        return int(self.model.jnt_qposadr[jid])

    def apply_state(self, state: GripperState) -> None:
        """Update MuJoCo qpos and forward kinematics from a GripperState."""
        slide = state.slide_m
        self.data.qpos[self._qpos_left_slide] = slide
        self.data.qpos[self._qpos_right_slide] = slide
        self.data.qpos[self._qpos_left_finger] = state.left_finger_rad
        self.data.qpos[self._qpos_right_finger] = state.right_finger_rad
        self._mj.mj_forward(self.model, self.data)

    def _draw_force_arrows(self, viewer, state: GripperState) -> None:
        mj = self._mj
        scn = viewer.user_scn
        scn.ngeom = 0
        eye3 = np.eye(3, dtype=np.float64).ravel()

        pairs = [
            (self._site_left, state.left_force_base_n, state.tactile.left),
            (self._site_right, state.right_force_base_n, state.tactile.right),
        ]
        for site_id, f_base, tframe in pairs:
            if site_id < 0 or scn.ngeom >= scn.maxgeom:
                continue
            site_pos = self.data.site_xpos[site_id]
            site_rot = self.data.site_xmat[site_id].reshape(3, 3)

            # 1. Draw resultant force arrow anchored at real-time 3D Center of Pressure (CoP)
            vec = np.asarray(f_base, dtype=np.float64)
            mag = float(np.linalg.norm(vec))
            if mag >= 0.05:
                length = min(mag * self.force_arrow_scale, self.max_arrow_len_m)
                if tframe.cop_m is not None:
                    p0 = site_pos + site_rot @ np.asarray(tframe.cop_m, dtype=np.float64)
                else:
                    p0 = site_pos.copy()
                p1 = p0 + (vec / mag) * length
                rgba = _force_to_rgba(tframe.normal_force_n, self.max_color_force_n)
                geom = scn.geoms[scn.ngeom]
                mj.mjv_initGeom(geom, mj.mjtGeom.mjGEOM_ARROW, np.zeros(3), np.zeros(3), np.zeros(9), rgba)
                mj.mjv_connector(geom, mj.mjtGeom.mjGEOM_ARROW, 0.003, p0, p1)
                scn.ngeom += 1

            # 2. Render active taxel contact heatmap dots across the 239-point curved pad
            if (
                self._taxel_geom is not None
                and tframe.taxels_n.shape == (self._taxel_geom.num_taxels, 3)
            ):
                mags = np.linalg.norm(tframe.taxels_n, axis=1)
                active_idx = np.flatnonzero(mags >= 0.04)
                for idx in active_idx:
                    if scn.ngeom >= scn.maxgeom:
                        break
                    pos_w = site_pos + site_rot @ self._taxel_geom.positions_m[idx]
                    f_i = float(mags[idx])
                    rgba = _force_to_rgba(f_i, max_force_n=0.6)
                    radius = min(0.0012 + 0.0015 * min(f_i / 0.5, 1.0), 0.0028)
                    geom = scn.geoms[scn.ngeom]
                    mj.mjv_initGeom(
                        geom,
                        mj.mjtGeom.mjGEOM_SPHERE,
                        np.array([radius, 0.0, 0.0]),
                        pos_w,
                        eye3,
                        rgba,
                    )
                    scn.ngeom += 1

    def run_live(
        self,
        controller: GripperController,
        *,
        hz: float = 60.0,
        demo_motion: bool = False,
        on_step: Callable[[GripperState, float], None] | None = None,
    ) -> None:
        """Launch interactive MuJoCo passive viewer mirroring the controller in real time."""
        import mujoco.viewer

        period = 1.0 / max(hz, 5.0)
        t0 = time.monotonic()

        with mujoco.viewer.launch_passive(self.model, self.data) as viewer:
            while viewer.is_running():
                t_now = time.monotonic() - t0
                if demo_motion and controller.mock:
                    # Smooth showcase: open/close jaws and roll both fingers ±60 deg
                    w = 52.0 + 45.0 * math.sin(t_now * 0.9)
                    ang = 60.0 * math.sin(t_now * 1.4)
                    controller.set_width(w, speed=2400)
                    controller.roll_fingers(ang, speed=2400)

                state = controller.get_state()
                if on_step is not None:
                    on_step(state, t_now)

                with viewer.lock():
                    self.apply_state(state)
                    self._draw_force_arrows(viewer, state)
                viewer.sync()
                time.sleep(period)
