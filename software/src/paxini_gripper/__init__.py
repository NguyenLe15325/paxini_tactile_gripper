"""PaXini Tactile Gripper v2.0.0 control & digital twin package."""

from pathlib import Path

from paxini_gripper.config import DEFAULT_CONFIG_PATH, GripperConfig, load_config
from paxini_gripper.controller import (
    FingerAngles,
    GraspResult,
    GripperController,
    GripperState,
)
from paxini_gripper.drivers.paxini_sensor import TactileFrame, TactilePairFrame
from paxini_gripper.kinematics import GripperKinematics
from paxini_gripper.tactile_geometry import (
    DEFAULT_TAXEL_GEOMETRY_PATH,
    TaxelGeometry,
    Wrench6D,
    load_default_taxel_geometry,
)

_DESCRIPTION_DIR = Path(__file__).resolve().parents[2] / "description"
URDF_PATH = _DESCRIPTION_DIR / "urdf" / "paxini_gripper_v2.urdf"
URDF_XACRO_PATH = _DESCRIPTION_DIR / "urdf" / "paxini_gripper_v2.urdf.xacro"
MJCF_PATH = _DESCRIPTION_DIR / "mjcf" / "paxini_gripper_v2.xml"
MJCF_SCENE_PATH = _DESCRIPTION_DIR / "mjcf" / "scene.xml"

__all__ = [
    "DEFAULT_CONFIG_PATH",
    "DEFAULT_TAXEL_GEOMETRY_PATH",
    "FingerAngles",
    "GraspResult",
    "GripperConfig",
    "GripperController",
    "GripperKinematics",
    "GripperState",
    "MJCF_PATH",
    "MJCF_SCENE_PATH",
    "TactileFrame",
    "TactilePairFrame",
    "TaxelGeometry",
    "URDF_PATH",
    "URDF_XACRO_PATH",
    "Wrench6D",
    "load_config",
    "load_default_taxel_geometry",
]
