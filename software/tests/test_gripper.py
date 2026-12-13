"""Unit and digital-twin tests for PaXini Tactile Gripper v2.0.0."""

from __future__ import annotations

import math
from pathlib import Path

import numpy as np
import pytest

from paxini_gripper.adapters.generic_arm import GenericArmGripperAdapter
from paxini_gripper.config import (
    ConfigError,
    DEFAULT_CONFIG_PATH,
    GripperConfig,
    load_config,
    validate_single_turn_limits,
)
from paxini_gripper.controller import GripperController
from paxini_gripper.drivers.feetech_bus import (
    INST_PING,
    MockFeetechBus,
    SafetyLimitError,
    build_packet,
)
from paxini_gripper.drivers.paxini_sensor import (
    MockPaxiniSensor,
    interactive_bind_channels,
)
from paxini_gripper.kinematics import GripperKinematics


def test_default_config_loads_and_validates() -> None:
    from paxini_gripper import (
        DEFAULT_TAXEL_GEOMETRY_PATH,
        MJCF_PATH,
        MJCF_SCENE_PATH,
        URDF_PATH,
        URDF_XACRO_PATH,
    )

    for p in (DEFAULT_CONFIG_PATH, DEFAULT_TAXEL_GEOMETRY_PATH, URDF_PATH, URDF_XACRO_PATH, MJCF_PATH, MJCF_SCENE_PATH):
        assert p.exists(), f"Missing exported asset path: {p}"

    cfg = load_config(DEFAULT_CONFIG_PATH)
    assert cfg.version == "2.0.0"
    assert cfg.geometry.max_width_mm == pytest.approx(103.05)
    assert cfg.geometry.pitch_diameter_mm == pytest.approx(25.0)
    assert cfg.servos.baudrate == 1_000_000
    assert {cfg.servos.gripper.id, cfg.servos.left_finger.id, cfg.servos.right_finger.id} == {1, 2, 3}


def test_single_turn_safety_rejects_wrapping_limits() -> None:
    validate_single_turn_limits(704, 3391, label="ok")

    for bad_min, bad_max in [(0, 4095), (0, 3000), (1000, 4095), (2500, 2500), (3000, 1000)]:
        with pytest.raises(ConfigError):
            validate_single_turn_limits(bad_min, bad_max, label="bad")


def test_duplicate_servo_ids_rejected() -> None:
    cfg = GripperConfig()
    cfg.servos.right_finger.id = cfg.servos.left_finger.id  # both ID 2
    with pytest.raises(ConfigError):
        cfg.validate()


def test_kinematics_rack_pinion_and_soft_clamping() -> None:
    cfg = load_config()
    kin = GripperKinematics(cfg)

    # 103.05 mm on d=25.0 mm pinion -> 4.122 rad = 2687.2 ticks
    assert kin.expected_stroke_ticks() == pytest.approx(2687.2, abs=1.0)

    # Round-trip inside soft limits
    tick_mid = kin.width_mm_to_tick(51.525)
    assert kin.tick_to_width_mm(tick_mid) == pytest.approx(51.525, abs=0.1)

    # Soft clamp strictly inside EEPROM limits (respects both soft_margin_ticks and soft_max_width_mm)
    bounds = kin.gripper_tick_bounds()
    t_closed = kin.width_mm_to_tick(-50.0, clamp_soft=True)
    t_open = kin.width_mm_to_tick(250.0, clamp_soft=True)
    assert bounds.soft_min <= t_closed <= bounds.soft_max
    assert bounds.soft_min <= t_open <= bounds.soft_max
    assert kin.tick_to_width_mm(t_open) == pytest.approx(cfg.servos.gripper.soft_max_width_mm, abs=0.1)
    assert bounds.eeprom_min < bounds.soft_min < bounds.soft_max < bounds.eeprom_max


def test_finger_kinematics_and_tactile_frame_rotation() -> None:
    cfg = load_config()
    kin = GripperKinematics(cfg)

    # Opposite mounting polarity: left (+1), right (-1)
    lt_pos = kin.finger_deg_to_tick("left", 45.0)
    rt_pos = kin.finger_deg_to_tick("right", 45.0)
    assert lt_pos > 2048
    assert rt_pos < 2048
    assert kin.tick_to_finger_deg("left", lt_pos) == pytest.approx(45.0, abs=0.2)
    assert kin.tick_to_finger_deg("right", rt_pos) == pytest.approx(45.0, abs=0.2)

    # Verified PXSR sensor orientation at 0 deg:
    # +Y_s -> +Z_base (both); +Z_s -> inward (-X_base on left, +X_base on right); +X_s -> -Y_base (left) / +Y_base (right)
    assert np.allclose(kin.force_pad_to_base("left", (0.0, 0.0, 1.0), 0.0), [-1.0, 0.0, 0.0], atol=1e-6)
    assert np.allclose(kin.force_pad_to_base("right", (0.0, 0.0, 1.0), 0.0), [1.0, 0.0, 0.0], atol=1e-6)
    assert np.allclose(kin.force_pad_to_base("left", (0.0, 1.0, 0.0), 0.0), [0.0, 0.0, 1.0], atol=1e-6)
    assert np.allclose(kin.force_pad_to_base("right", (0.0, 1.0, 0.0), 0.0), [0.0, 0.0, 1.0], atol=1e-6)
    assert np.allclose(kin.force_pad_to_base("left", (1.0, 0.0, 0.0), 0.0), [0.0, -1.0, 0.0], atol=1e-6)
    assert np.allclose(kin.force_pad_to_base("right", (1.0, 0.0, 0.0), 0.0), [0.0, 1.0, 0.0], atol=1e-6)

    # At +90 deg finger rotation around +X_base, sensor +Y_s (+Z_base) rotates to -Y_base
    fl_rot = kin.force_pad_to_base("left", (0.0, 1.0, 0.0), math.pi / 2.0)
    assert np.allclose(fl_rot, [0.0, -1.0, 0.0], atol=1e-6)


def test_feetech_packet_checksum() -> None:
    pkt = build_packet(1, INST_PING)
    # FF FF 01 02 01 FB
    assert pkt == bytes([0xFF, 0xFF, 0x01, 0x02, 0x01, 0xFB])


def test_startup_refuses_out_of_bounds_servo_position() -> None:
    cfg = load_config()
    bus = MockFeetechBus(
        {
            1: (704, 3391, 50),  # Way outside EEPROM limits (simulating wrapped encoder!)
            2: (1024, 3072, 2048),
            3: (1024, 3072, 2048),
        }
    )
    ctrl = GripperController(cfg, mock=True, bus=bus)
    with pytest.raises(SafetyLimitError):
        ctrl.connect()


def test_mock_controller_grasp_until_contact_and_arm_adapter() -> None:
    cfg = load_config()
    cfg.control.grasp_loop_hz = 200.0
    cfg.control.grasp_step_mm = 2.0

    with GripperController(cfg, mock=True, mock_object_width_mm=45.0) as ctrl:
        res = ctrl.grasp_until_contact(target_force_n=2.0, speed=3000)
        assert res.contact_reached is True
        assert res.reason == "target_force_reached"
        assert 35.0 <= res.final_width_mm <= 46.0
        assert res.left_normal_force_n >= 2.0

        # Synchronized in-hand finger roll
        ctrl.roll_fingers(45.0, speed=3000, wait=True)
        ang = ctrl.get_finger_angles()
        assert ang.left_deg == pytest.approx(45.0, abs=2.0)
        assert ang.right_deg == pytest.approx(45.0, abs=2.0)

        # Generic arm adapter observation & action
        ee = GenericArmGripperAdapter(ctrl)
        obs = ee.get_observation()
        assert obs["joint_positions"].shape == (4,)
        assert obs["left_normal_force_n"] >= 2.0
        ee.release()


def test_interactive_bind_channels_touch_detection() -> None:
    sensor = MockPaxiniSensor(left_channel="port_3", right_channel="port_5", virtual_object_width_mm=None)
    sensor.connect()
    # Simulate user tapping port_5 as the LEFT pad
    sensor.inject_forces(left_n=(0.0, 0.0, 0.0), right_n=(0.0, 0.0, 1.8))

    # Read baseline first with zero, then spike during binding
    call_count = {"n": 0}
    orig_read = sensor.read_raw_channels

    def scripted_read():
        call_count["n"] += 1
        if call_count["n"] == 1:
            sensor.inject_forces(left_n=(0.0, 0.0, 0.0), right_n=(0.0, 0.0, 0.0))
        else:
            sensor.inject_forces(left_n=(0.0, 0.0, 0.0), right_n=(0.0, 0.0, 1.8))
        return orig_read()

    sensor.read_raw_channels = scripted_read  # type: ignore[method-assign]
    left_ch, right_ch = interactive_bind_channels(sensor, force_threshold_n=0.5, timeout_s=2.0, prompt_fn=lambda _: None)
    assert left_ch == "port_5"
    assert right_ch == "port_3"


def test_mujoco_digital_twin_loads_and_matches_geometry() -> None:
    mujoco = pytest.importorskip("mujoco")
    from paxini_gripper.twin.viewer import GripperDigitalTwin

    twin = GripperDigitalTwin()
    assert twin.model.njnt == 4

    cfg = load_config()
    with GripperController(cfg, mock=True, mock_object_width_mm=45.0) as ctrl:
        # At fully open (103.05 mm), left & right tactile sites should be ~103.05 mm apart at Z=152.95 mm
        ctrl.set_width(102.0, speed=3400, wait=True)
        st_open = ctrl.get_state()
        twin.apply_state(st_open)

        site_l = mujoco.mj_name2id(twin.model, mujoco.mjtObj.mjOBJ_SITE, "left_tactile_site")
        site_r = mujoco.mj_name2id(twin.model, mujoco.mjtObj.mjOBJ_SITE, "right_tactile_site")
        pos_l = twin.data.site_xpos[site_l]
        pos_r = twin.data.site_xpos[site_r]

        assert pos_l[2] == pytest.approx(0.15295, abs=1e-4)
        assert pos_r[2] == pytest.approx(0.15295, abs=1e-4)
        assert (pos_l[0] - pos_r[0]) * 1000.0 == pytest.approx(st_open.width_mm, abs=0.5)


def test_cp_l5325_omega_6dof_wrench_and_cop() -> None:
    from paxini_gripper.tactile_geometry import load_default_taxel_geometry

    geom = load_default_taxel_geometry()
    assert geom is not None
    assert geom.num_taxels == 239

    # 1. Press near the fingertip (+Y > 0, centered on X=0) with 2.0 N normal (+Z) -> positive Tx = y * Fz
    tip_idx = int(np.argmax(geom.positions_m[:, 1] - np.abs(geom.positions_m[:, 0]) * 5.0))
    taxels = np.zeros((239, 3), dtype=np.float64)
    taxels[tip_idx, 2] = 2.0
    w = geom.compute_wrench(taxels, rotate_to_sensor_frame=False)
    assert w.force_n[2] == pytest.approx(2.0, abs=1e-6)
    assert w.torque_nm[0] > 0.04  # ~25 mm * 2 N = 0.05 N*m
    assert w.cop_m is not None
    assert w.cop_m[1] == pytest.approx(geom.positions_m[tip_idx, 1], abs=1e-6)

    # 2. Pure tangential couple (+Fx at -Y, -Fx at +Y) -> positive Tz twisting torque around pad normal (= STS3215 shaft)
    base_idx = int(np.argmin(geom.positions_m[:, 1] + np.abs(geom.positions_m[:, 0]) * 5.0))
    taxels2 = np.zeros((239, 3), dtype=np.float64)
    taxels2[tip_idx, 0] = -1.0   # -Fx at +Y -> r x f gives +Tz
    taxels2[base_idx, 0] = +1.0  # +Fx at -Y -> r x f gives +Tz
    w2 = geom.compute_wrench(taxels2, rotate_to_sensor_frame=False)
    assert w2.force_n[0] == pytest.approx(0.0, abs=1e-6)
    assert w2.torque_nm[2] > 0.04  # pure twist torque with zero net force!


def test_tactile_fault_holds_or_disables_servo() -> None:
    # 1. Default on_tactile_fault='hold': stops immediately and holds current position without squeezing
    cfg_hold = load_config()
    cfg_hold.control.on_tactile_fault = "hold"
    with GripperController(cfg_hold, mock=True, mock_object_width_mm=50.0) as ctrl:
        assert isinstance(ctrl.sensor, MockPaxiniSensor)
        start_w = ctrl.get_width_mm()
        ctrl.sensor.set_stale(True)
        assert ctrl.is_tactile_healthy() is False

        res = ctrl.grasp_until_contact(target_force_n=2.0, speed=3000)
        assert res.contact_reached is False
        assert res.tactile_fault is True
        assert res.reason == "tactile_fault_hold"
        assert ctrl.torque_enabled is True
        assert ctrl.get_width_mm() == pytest.approx(start_w, abs=0.5)

        # Guarded set_width also blocks closing while tactile is stale, but allows opening
        ctrl.set_width(10.0, speed=3000, wait=True)
        assert ctrl.get_width_mm() == pytest.approx(start_w, abs=1.0)

    # 2. on_tactile_fault='disable': immediately disables servo torque on tactile disconnect
    cfg_dis = load_config()
    cfg_dis.control.on_tactile_fault = "disable"
    with GripperController(cfg_dis, mock=True, mock_object_width_mm=50.0) as ctrl:
        assert isinstance(ctrl.sensor, MockPaxiniSensor)
        ctrl.sensor.set_stale(True)
        res = ctrl.grasp_until_contact(target_force_n=2.0, speed=3000)
        assert res.contact_reached is False
        assert res.tactile_fault is True
        assert res.reason == "tactile_fault_disabled"
        assert ctrl.torque_enabled is False


def test_max_safe_force_clamp_and_emergency_jam_stop() -> None:
    cfg = load_config()
    cfg.control.grasp_loop_hz = 200.0
    cfg.control.grasp_step_mm = 2.0
    cfg.control.max_safe_force_n = 5.0

    # 1. close_jaws(safe=True) stops safely at max_safe_force_n (5 N) instead of crushing
    with GripperController(cfg, mock=True, mock_object_width_mm=50.0) as ctrl:
        res_safe = ctrl.close_jaws(safe=True, speed=3000)
        assert res_safe.contact_reached is True
        assert res_safe.reason == "target_force_reached"
        assert res_safe.left_normal_force_n < 7.0

    # 2. Direct set_width(0.0, wait=True) respects max_safe_force_n force guard; reopening always allowed
    with GripperController(cfg, mock=True, mock_object_width_mm=50.0) as ctrl:
        ctrl.set_width(0.0, speed=3000, wait=True)
        assert ctrl.get_width_mm() > 35.0
        ctrl.set_width(90.0, speed=3000, wait=True)
        assert ctrl.get_width_mm() > 85.0

    # 3. Emergency jam cutoff stops grasping if STS3250 hits load limit while object misses pad
    with GripperController(cfg, mock=True, mock_object_width_mm=None) as ctrl:
        assert isinstance(ctrl.bus, MockFeetechBus)
        ctrl.bus.inject_load(cfg.servos.gripper.id, load_pct=45.0)
        res_jam = ctrl.grasp_until_contact(target_force_n=2.0, speed=3000)
        assert res_jam.contact_reached is False
        assert res_jam.reason == "emergency_servo_jam_stop"



