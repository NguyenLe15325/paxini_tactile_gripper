"""CP-L5325-Omega 239-taxel curved surface geometry, 6-DOF wrench, and CoP computation.

Taxel 3D positions (in meters relative to the pad surface center = STS3215 rotation shaft axis)
and per-taxel 3x3 local-to-sensor rotation matrices are loaded from
`software/config/cp_l5325_omega_taxels.npz` (extracted from PaXini PXSR GEN3 CP-L5325).

Sensor frame convention (PXSR verified):
    +Y_s : longitudinal along 53 mm pad length (toward fingertip at 0 deg)
    +Z_s : normal outward from sensing surface (inward toward opposite claw)
    +X_s : transverse across 25 mm pad width (right-hand rule: X x Y = Z)
"""

from __future__ import annotations

from dataclasses import dataclass
from functools import lru_cache
from pathlib import Path

import numpy as np

DEFAULT_TAXEL_GEOMETRY_PATH = (
    Path(__file__).resolve().parents[2] / "config" / "cp_l5325_omega_taxels.npz"
)


@dataclass(frozen=True)
class Wrench6D:
    """6-DOF force/torque + Center of Pressure in the sensor's local frame."""

    force_n: tuple[float, float, float]       # (Fx, Fy, Fz) in Newtons
    torque_nm: tuple[float, float, float]     # (Tx, Ty, Tz) in N*m around pad center
    cop_m: tuple[float, float, float] | None  # Center of Pressure (x, y, z) in m, or None if no contact
    active_taxels: int
    taxel_forces_sensor_n: np.ndarray         # shape (N, 3) rotated into unified sensor frame


class TaxelGeometry:
    """Vectorized 6-DOF wrench & CoP estimator for the curved 239-taxel CP-L5325-Omega pad."""

    def __init__(self, positions_m: np.ndarray, rotations: np.ndarray) -> None:
        self.positions_m = np.asarray(positions_m, dtype=np.float64)  # (N, 3)
        self.rotations = np.asarray(rotations, dtype=np.float64)      # (N, 3, 3)
        if self.positions_m.ndim != 2 or self.positions_m.shape[1] != 3:
            raise ValueError(f"positions_m must have shape (N, 3), got {self.positions_m.shape}")
        if self.rotations.shape != (len(self.positions_m), 3, 3):
            raise ValueError(f"rotations shape {self.rotations.shape} does not match positions {self.positions_m.shape}")

    @property
    def num_taxels(self) -> int:
        return len(self.positions_m)

    @classmethod
    def from_npz(cls, path: str | Path = DEFAULT_TAXEL_GEOMETRY_PATH) -> "TaxelGeometry":
        data = np.load(Path(path))
        return cls(positions_m=data["positions_m"], rotations=data["rotations"])

    def compute_wrench(
        self,
        taxels_local_n: np.ndarray,
        *,
        contact_threshold_n: float = 0.02,
        cop_min_total_normal_n: float = 0.05,
        rotate_to_sensor_frame: bool = True,
    ) -> Wrench6D:
        """Compute full 6-DOF wrench (F, tau = sum r_i x f_i) and 3D CoP from distributed taxels.

        Args:
            taxels_local_n: Distributed taxel forces of shape (N, 3) in Newtons.
            contact_threshold_n: Minimum per-taxel force magnitude (N) counted as active contact.
            cop_min_total_normal_n: Minimum total normal force (N) to report a valid CoP.
            rotate_to_sensor_frame: Apply per-taxel curved-surface rotation matrices R_i.
        """
        arr = np.asarray(taxels_local_n, dtype=np.float64)
        if arr.size == 0 or arr.shape != (self.num_taxels, 3):
            return Wrench6D(
                force_n=(0.0, 0.0, 0.0),
                torque_nm=(0.0, 0.0, 0.0),
                cop_m=None,
                active_taxels=0,
                taxel_forces_sensor_n=np.zeros((0, 3), dtype=np.float64),
            )

        if rotate_to_sensor_frame:
            # f_sensor[i] = R[i] @ f_local[i]
            f_sensor = np.einsum("nij,nj->ni", self.rotations, arr)
        else:
            f_sensor = arr

        net_force = f_sensor.sum(axis=0)
        net_torque = np.cross(self.positions_m, f_sensor).sum(axis=0)

        mags = np.linalg.norm(f_sensor, axis=1)
        active_count = int(np.count_nonzero(mags >= contact_threshold_n))

        # Center of Pressure weighted by positive local normal load
        weights = np.maximum(0.0, arr[:, 2])
        w_sum = float(weights.sum())
        if w_sum >= cop_min_total_normal_n:
            cop = (self.positions_m * weights[:, None]).sum(axis=0) / w_sum
            cop_tuple: tuple[float, float, float] | None = (float(cop[0]), float(cop[1]), float(cop[2]))
        else:
            cop_tuple = None

        return Wrench6D(
            force_n=(float(net_force[0]), float(net_force[1]), float(net_force[2])),
            torque_nm=(float(net_torque[0]), float(net_torque[1]), float(net_torque[2])),
            cop_m=cop_tuple,
            active_taxels=active_count,
            taxel_forces_sensor_n=f_sensor,
        )


@lru_cache(maxsize=2)
def load_default_taxel_geometry() -> TaxelGeometry | None:
    if DEFAULT_TAXEL_GEOMETRY_PATH.exists():
        return TaxelGeometry.from_npz(DEFAULT_TAXEL_GEOMETRY_PATH)
    return None
