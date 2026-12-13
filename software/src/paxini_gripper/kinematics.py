"""Kinematic conversions and tactile force frame transforms for PaXini Gripper v2.0.0.

Coordinate frame (gripper_base_link):
    +Z : forward (bottom of 2-M7-STATOR -> fingertips)
    +Y : up (reBot B601 RS wrist camera side)
    +X : left claw (+X x +Y = +Z)
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from paxini_gripper.config import (
    FingerServoConfig,
    GripperConfig,
    TICKS_PER_REV,
)

RAD_PER_TICK = (2.0 * math.pi) / TICKS_PER_REV
DEG_PER_TICK = 360.0 / TICKS_PER_REV
TICKS_PER_DEG = TICKS_PER_REV / 360.0


@dataclass(frozen=True)
class SoftTickBounds:
    eeprom_min: int
    eeprom_max: int
    soft_min: int
    soft_max: int


class GripperKinematics:
    """Maps between Feetech servo ticks, physical gripper units, and 3D frames."""

    def __init__(self, config: GripperConfig) -> None:
        self.cfg = config

    # ------------------------------------------------------------------
    # Theoretical pinion gear kinematics (m=1.25, 20T -> d=25.0 mm)
    # ------------------------------------------------------------------
    @property
    def theoretical_mm_per_tick(self) -> float:
        """Total jaw opening change (mm) per STS3250 encoder tick.

        Both opposing racks engage a single pinion of pitch diameter d = m * Z.
        delta_width = 2 * (d / 2) * delta_theta = d * delta_theta.
        """
        return self.cfg.geometry.pitch_diameter_mm * RAD_PER_TICK

    def expected_stroke_ticks(self) -> float:
        stroke_mm = self.cfg.geometry.max_width_mm - self.cfg.geometry.min_width_mm
        return stroke_mm / self.theoretical_mm_per_tick

    # ------------------------------------------------------------------
    # Gripper width (mm) <-> STS3250 ticks
    # ------------------------------------------------------------------
    def gripper_tick_bounds(self) -> SoftTickBounds:
        g = self.cfg.servos.gripper
        return SoftTickBounds(
            eeprom_min=g.min_tick,
            eeprom_max=g.max_tick,
            soft_min=g.min_tick + g.soft_margin_ticks,
            soft_max=g.max_tick - g.soft_margin_ticks,
        )

    def width_mm_to_tick(self, width_mm: float, clamp_soft: bool = True) -> int:
        geom = self.cfg.geometry
        g = self.cfg.servos.gripper

        if clamp_soft:
            width_mm = min(max(width_mm, g.soft_min_width_mm), g.soft_max_width_mm)
        width_mm = min(max(width_mm, geom.min_width_mm), geom.max_width_mm)

        frac = (width_mm - geom.min_width_mm) / (geom.max_width_mm - geom.min_width_mm)
        if not g.open_is_higher_tick:
            frac = 1.0 - frac

        tick = int(round(g.min_tick + frac * (g.max_tick - g.min_tick)))
        bounds = self.gripper_tick_bounds()
        if clamp_soft:
            return min(max(tick, bounds.soft_min), bounds.soft_max)
        return min(max(tick, bounds.eeprom_min), bounds.eeprom_max)

    def tick_to_width_mm(self, tick: float) -> float:
        geom = self.cfg.geometry
        g = self.cfg.servos.gripper
        span = g.max_tick - g.min_tick
        if span <= 0:
            return geom.min_width_mm
        frac = (tick - g.min_tick) / span
        if not g.open_is_higher_tick:
            frac = 1.0 - frac
        return geom.min_width_mm + frac * (geom.max_width_mm - geom.min_width_mm)

    def width_mm_to_slide_m(self, width_mm: float) -> float:
        """Convert total opening width (mm) to per-jaw prismatic joint position (m)."""
        return 0.5 * (width_mm / 1000.0)

    # ------------------------------------------------------------------
    # Finger angle (deg/rad) <-> STS3215 ticks
    # ------------------------------------------------------------------
    def _finger_cfg(self, side: str) -> FingerServoConfig:
        if side == "left":
            return self.cfg.servos.left_finger
        if side == "right":
            return self.cfg.servos.right_finger
        raise ValueError(f"Unknown finger side {side!r}; expected 'left' or 'right'.")

    def finger_tick_bounds(self, side: str) -> SoftTickBounds:
        fc = self._finger_cfg(side)
        return SoftTickBounds(
            eeprom_min=fc.min_tick,
            eeprom_max=fc.max_tick,
            soft_min=fc.min_tick + fc.soft_margin_ticks,
            soft_max=fc.max_tick - fc.soft_margin_ticks,
        )

    def finger_deg_to_tick(self, side: str, angle_deg: float, clamp_soft: bool = True) -> int:
        geom = self.cfg.geometry
        fc = self._finger_cfg(side)

        if clamp_soft:
            angle_deg = min(max(angle_deg, fc.soft_min_deg), fc.soft_max_deg)
        angle_deg = min(max(angle_deg, geom.finger_min_deg), geom.finger_max_deg)

        neutral = fc.resolved_neutral_tick
        tick = int(round(neutral + fc.direction_sign * angle_deg * TICKS_PER_DEG))
        bounds = self.finger_tick_bounds(side)
        if clamp_soft:
            return min(max(tick, bounds.soft_min), bounds.soft_max)
        return min(max(tick, bounds.eeprom_min), bounds.eeprom_max)

    def tick_to_finger_deg(self, side: str, tick: float) -> float:
        fc = self._finger_cfg(side)
        return fc.direction_sign * (tick - fc.resolved_neutral_tick) * DEG_PER_TICK

    def tick_to_finger_rad(self, side: str, tick: float) -> float:
        return math.radians(self.tick_to_finger_deg(side, tick))

    # ------------------------------------------------------------------
    # 3D Forward Kinematics & Tactile Force Frame Transforms
    # ------------------------------------------------------------------
    def pad_center_in_base(self, side: str, width_mm: float) -> np.ndarray:
        """Return (x, y, z) in meters of the tactile pad surface center in gripper_base_link."""
        half_m = self.width_mm_to_slide_m(width_mm)
        x = half_m if side == "left" else -half_m
        z = self.cfg.geometry.finger_axis_z_mm / 1000.0
        return np.array([x, 0.0, z], dtype=np.float64)

    @staticmethod
    def pad_rotation_in_base(side: str, finger_angle_rad: float) -> np.ndarray:
        """3x3 rotation matrix mapping CP-L5325-Omega sensor frame -> gripper_base_link.

        Verified physical sensor orientation (from PaXini PXSR at 0 deg neutral):
          - Both sensors: +Y_sensor aligns with +Z_base (forward toward fingertips)
          - +Z_sensor faces INWARD toward the opposite claw (out of the sensing pad):
              * Left pad  (+X side): +Z_s = -X_base, +Y_s = +Z_base, +X_s = -Y_base
              * Right pad (-X side): +Z_s = +X_base, +Y_s = +Z_base, +X_s = +Y_base
          - Finger rotation rotates around +X_base by finger_angle_rad.
        """
        c = math.cos(finger_angle_rad)
        s = math.sin(finger_angle_rad)
        rx = np.array(
            [
                [1.0, 0.0, 0.0],
                [0.0, c, -s],
                [0.0, s, c],
            ],
            dtype=np.float64,
        )
        if side == "left":
            # rpy = (+pi/2, 0, -pi/2) -> columns [X_s, Y_s, Z_s] = [-Y_base, +Z_base, -X_base]
            r_mount = np.array(
                [
                    [0.0, 0.0, -1.0],
                    [-1.0, 0.0, 0.0],
                    [0.0, 1.0, 0.0],
                ],
                dtype=np.float64,
            )
        elif side == "right":
            # rpy = (+pi/2, 0, +pi/2) -> columns [X_s, Y_s, Z_s] = [+Y_base, +Z_base, +X_base]
            r_mount = np.array(
                [
                    [0.0, 0.0, 1.0],
                    [1.0, 0.0, 0.0],
                    [0.0, 1.0, 0.0],
                ],
                dtype=np.float64,
            )
        else:
            raise ValueError(f"Unknown side {side!r}")
        return rx @ r_mount

    def force_pad_to_base(
        self,
        side: str,
        force_pad_n: np.ndarray | tuple[float, float, float],
        finger_angle_rad: float,
    ) -> np.ndarray:
        """Transform a 3D force vector (Fx, Fy, Fz) from pad frame into gripper_base_link."""
        r = self.pad_rotation_in_base(side, finger_angle_rad)
        return r @ np.asarray(force_pad_n, dtype=np.float64)
