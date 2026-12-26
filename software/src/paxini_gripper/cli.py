"""Command-line interface for PaXini Tactile Gripper v2.0.0."""

from __future__ import annotations

import argparse
import sys
import time

from paxini_gripper.config import DEFAULT_CONFIG_PATH, load_config, save_tactile_channels
from paxini_gripper.controller import GripperController
from paxini_gripper.drivers.feetech_bus import FeetechSTSBus
from paxini_gripper.drivers.paxini_sensor import (
    MockPaxiniSensor,
    PaxiniHighSpeedSensor,
    interactive_bind_channels,
)


def cmd_inspect_eeprom(args: argparse.Namespace) -> int:
    cfg = load_config(args.config)
    bus = FeetechSTSBus(port=cfg.servos.port, baudrate=cfg.servos.baudrate, timeout_s=cfg.servos.timeout_s)
    bus.connect()
    try:
        print(f"Connected to FE-URT-1 on {bus.port} @ {bus.baudrate} baud")
        for name, sc in [
            ("gripper (STS3250)", cfg.servos.gripper),
            ("left_finger (STS3215)", cfg.servos.left_finger),
            ("right_finger (STS3215)", cfg.servos.right_finger),
        ]:
            if not bus.ping(sc.id):
                print(f"  [MISSING] {name:24s} ID={sc.id}")
                continue
            info = bus.read_eeprom_info(sc.id)
            safe = 0 < info.min_tick < info.max_tick < 4095 and info.operating_mode == 0
            status = "SAFE single-turn" if safe else "UNSAFE (check limits/mode!)"
            print(
                f"  [OK]      {name:24s} ID={sc.id}  min={info.min_tick:4d}  max={info.max_tick:4d}  "
                f"pos={info.present_position:4d}  span={info.max_tick - info.min_tick:4d}  "
                f"mode={info.operating_mode}  max_torque={info.max_torque_limit}  -> {status}"
            )
    finally:
        bus.close()
    return 0


def cmd_bind_sensors(args: argparse.Namespace) -> int:
    cfg = load_config(args.config)
    cfg_path = args.config or DEFAULT_CONFIG_PATH
    if args.mock:
        sensor = MockPaxiniSensor()
        sensor.connect()
        sensor.inject_forces(left_n=(0.0, 0.0, 1.5), right_n=(0.0, 0.0, 0.0))
    else:
        sensor = PaxiniHighSpeedSensor(port=cfg.tactile.port)
        sensor.connect(require_binding=False)
        print(f"Connected to PaXini High-Speed Board on {sensor.port}")

    try:
        left_ch, right_ch = interactive_bind_channels(
            sensor,
            force_threshold_n=args.threshold,
            timeout_s=args.timeout,
        )
        if not args.no_save:
            save_tactile_channels(cfg_path, left_ch, right_ch)
            print(f"Saved left_channel={left_ch!r}, right_channel={right_ch!r} to {cfg_path}")
    finally:
        sensor.close()
    return 0


def cmd_calibrate_sensors(args: argparse.Namespace) -> int:
    cfg = load_config(args.config)
    sensor = PaxiniHighSpeedSensor(
        port=cfg.tactile.port,
        left_channel=cfg.tactile.left_channel,
        right_channel=cfg.tactile.right_channel,
    )
    sensor.connect(require_binding=False)
    print(f"Connected to PaXini High-Speed Board on {sensor.port}")
    try:
        if not args.yes:
            input("Keep BOTH sensor pads completely still with NO external force, then press Enter...")
        else:
            print("Keep BOTH sensor pads completely still with NO external force (calibrating in 1.0s)...")
            time.sleep(1.0)

        before = sensor.read_raw_channels()
        print("Before calibration:")
        for ch, fr in before.items():
            print(f"  {ch:16s}: ({fr.fx:+6.2f}, {fr.fy:+6.2f}, {fr.fz:+6.2f}) N")

        sensor.hardware_calibrate()
        time.sleep(0.3)

        after = sensor.read_raw_channels()
        print("After hardware calibration:")
        for ch, fr in after.items():
            print(f"  {ch:16s}: ({fr.fx:+6.2f}, {fr.fy:+6.2f}, {fr.fz:+6.2f}) N")
    finally:
        sensor.close()
    return 0


def cmd_move(args: argparse.Namespace) -> int:
    cfg = load_config(args.config)
    with GripperController(cfg, mock=args.mock, enable_tactile=False) as ctrl:
        if args.width is not None:
            tick = ctrl.set_width(args.width, wait=True)
            print(f"Width -> {ctrl.get_width_mm():.2f} mm (tick {tick})")
        if args.left is not None or args.right is not None:
            cur = ctrl.get_finger_angles()
            l_deg = args.left if args.left is not None else cur.left_deg
            r_deg = args.right if args.right is not None else cur.right_deg
            ticks = ctrl.set_finger_angles(l_deg, r_deg, wait=True)
            ang = ctrl.get_finger_angles()
            print(f"Fingers -> left={ang.left_deg:.1f} deg, right={ang.right_deg:.1f} deg (ticks {ticks})")
    return 0


def cmd_grasp(args: argparse.Namespace) -> int:
    cfg = load_config(args.config)
    with GripperController(cfg, mock=args.mock, mock_object_width_mm=args.mock_object_width) as ctrl:
        print(f"Grasping until normal force >= {args.force:.2f} N...")
        res = ctrl.grasp_until_contact(
            target_force_n=args.force,
            min_width_mm=args.min_width,
            require_both_pads=args.both_pads,
        )
        print(
            f"Done ({res.reason}): width={res.final_width_mm:.2f} mm, "
            f"F_left={res.left_normal_force_n:.2f} N, F_right={res.right_normal_force_n:.2f} N, "
            f"elapsed={res.elapsed_s:.2f} s"
        )
    return 0


def cmd_stream(args: argparse.Namespace) -> int:
    cfg = load_config(args.config)
    with GripperController(cfg, mock=args.mock, enable_torque_on_connect=args.torque) as ctrl:
        period = 1.0 / max(args.hz, 1.0)
        end = time.monotonic() + args.duration if args.duration > 0 else float("inf")
        try:
            while time.monotonic() < end:
                st = ctrl.get_state()
                print(
                    f"w={st.width_mm:5.1f}mm L={st.left_finger_deg:+5.1f} R={st.right_finger_deg:+5.1f} | "
                    f"FL=({st.tactile.left.fx:+5.2f},{st.tactile.left.fy:+5.2f},{st.tactile.left.fz:+5.2f})N "
                    f"TL=({st.tactile.left.tx*1e3:+5.1f},{st.tactile.left.ty*1e3:+5.1f},{st.tactile.left.tz*1e3:+5.1f})mNm | "
                    f"FR=({st.tactile.right.fx:+5.2f},{st.tactile.right.fy:+5.2f},{st.tactile.right.fz:+5.2f})N "
                    f"TR=({st.tactile.right.tx*1e3:+5.1f},{st.tactile.right.ty*1e3:+5.1f},{st.tactile.right.tz*1e3:+5.1f})mNm"
                )
                time.sleep(period)
        except KeyboardInterrupt:
            pass
    return 0


def cmd_twin(args: argparse.Namespace) -> int:
    from paxini_gripper.twin.viewer import GripperDigitalTwin

    cfg = load_config(args.config)
    twin = GripperDigitalTwin()
    enable_torque = bool(args.torque or args.demo)
    with GripperController(
        cfg,
        mock=args.mock,
        enable_tactile=not args.no_tactile,
        enable_torque_on_connect=enable_torque,
    ) as ctrl:
        if args.gui:
            from paxini_gripper.twin.gui import GripperControlGUI

            print("Launching MuJoCo 3D digital twin + Control GUI (close either window to exit)...")
            GripperControlGUI(ctrl, twin, hz=args.hz).run()
        else:
            mode_str = "torque ON" if enable_torque else "torque OFF (free to move by hand)"
            print(f"Launching MuJoCo 3D digital twin viewer [{mode_str}] (close window to exit)...")
            twin.run_live(ctrl, hz=args.hz, demo_motion=args.demo)
    return 0


def cmd_gui(args: argparse.Namespace) -> int:
    from paxini_gripper.twin.gui import GripperControlGUI
    from paxini_gripper.twin.viewer import GripperDigitalTwin

    cfg = load_config(args.config)
    twin = None if args.no_twin else GripperDigitalTwin()
    with GripperController(
        cfg,
        mock=args.mock,
        enable_tactile=not args.no_tactile,
        enable_torque_on_connect=args.torque,
        mock_object_width_mm=args.mock_object_width,
    ) as ctrl:
        print("Launching Control GUI + MuJoCo 3D digital twin (close either window to exit)...")
        GripperControlGUI(ctrl, twin, hz=args.hz).run()
    return 0


def cmd_torque(args: argparse.Namespace) -> int:
    cfg = load_config(args.config)
    enable = args.state == "on"
    with GripperController(
        cfg,
        mock=args.mock,
        enable_tactile=False,
        enable_torque_on_connect=enable,
    ):
        print(f"All 3 servos torque -> {'ON' if enable else 'OFF'}")
    return 0


def cmd_ros2(args: argparse.Namespace) -> int:
    from paxini_gripper.adapters.ros2_node import run_ros2_node

    run_ros2_node(config_path=args.config, mock=args.mock, publish_hz=args.hz)
    return 0


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(prog="paxini-gripper", description="PaXini Tactile Gripper v2.0.0 CLI")
    p.add_argument("-c", "--config", default=None, help="Path to gripper YAML config (default: config/gripper_v2.yaml)")

    sub = p.add_subparsers(dest="command", required=True)

    sp = sub.add_parser("inspect-eeprom", help="Ping all 3 Feetech servos and verify single-turn EEPROM limits")
    sp.set_defaults(func=cmd_inspect_eeprom)

    sp = sub.add_parser("bind-sensors", help="Auto-detect 5-port PaXini board & tap-to-bind Left/Right pads")
    sp.add_argument("--threshold", type=float, default=0.35, help="Tap force threshold in Newtons")
    sp.add_argument("--timeout", type=float, default=15.0, help="Seconds to wait for tap")
    sp.add_argument("--no-save", action="store_true", help="Do not write bound channels to YAML")
    sp.add_argument("--mock", action="store_true", help="Run with mock sensor")
    sp.set_defaults(func=cmd_bind_sensors)

    sp = sub.add_parser(
        "calibrate-sensors",
        help="Run PaXini High-Speed Board hardware zero calibration (keep pads completely untouched!)",
    )
    sp.add_argument("-y", "--yes", action="store_true", help="Skip Enter confirmation prompt")
    sp.set_defaults(func=cmd_calibrate_sensors)

    sp = sub.add_parser("move", help="Command gripper width (mm) and/or finger angles (deg)")
    sp.add_argument("--width", type=float, default=None, help="Target opening width in mm")
    sp.add_argument("--left", type=float, default=None, help="Left finger angle in deg (-158..+158)")
    sp.add_argument("--right", type=float, default=None, help="Right finger angle in deg (-158..+158)")
    sp.add_argument("--mock", action="store_true", help="Run with mock hardware")
    sp.set_defaults(func=cmd_move)

    sp = sub.add_parser("grasp", help="Close jaws until tactile contact force reaches target")
    sp.add_argument("--force", type=float, default=2.0, help="Target normal contact force in N")
    sp.add_argument("--min-width", type=float, default=0.0, help="Minimum jaw width in mm")
    sp.add_argument("--both-pads", action="store_true", help="Require contact on both pads")
    sp.add_argument("--mock", action="store_true", help="Run with mock hardware")
    sp.add_argument("--mock-object-width", type=float, default=45.0, help="Virtual object width in mock mode (mm)")
    sp.set_defaults(func=cmd_grasp)

    sp = sub.add_parser("stream", help="Print live servo + tactile state stream (torque OFF by default)")
    sp.add_argument("--hz", type=float, default=20.0, help="Print rate in Hz")
    sp.add_argument("--duration", type=float, default=0.0, help="Duration in seconds (0 = until Ctrl+C)")
    sp.add_argument("--torque", action="store_true", help="Keep servo torque enabled while streaming")
    sp.add_argument("--mock", action="store_true", help="Run with mock hardware")
    sp.set_defaults(func=cmd_stream)

    sp = sub.add_parser("twin", help="Launch live MuJoCo 3D digital twin (torque OFF by default so you can move by hand)")
    sp.add_argument("--hz", type=float, default=60.0, help="Viewer update rate in Hz")
    sp.add_argument("--gui", action="store_true", help="Also open the interactive Tkinter control GUI panel")
    sp.add_argument("--torque", action="store_true", help="Keep servo torque enabled while viewing")
    sp.add_argument("--mock", action="store_true", help="Run with mock hardware")
    sp.add_argument("--demo", action="store_true", help="Animate mock jaws & finger roll + virtual contact")
    sp.add_argument("--no-tactile", action="store_true", help="Disable tactile sensor board connection")
    sp.set_defaults(func=cmd_twin)

    sp = sub.add_parser("gui", help="Launch interactive Control GUI alongside the live MuJoCo 3D digital twin")
    sp.add_argument("--hz", type=float, default=30.0, help="GUI & twin refresh rate in Hz")
    sp.add_argument("--torque", action="store_true", help="Start with servo torque enabled (default OFF)")
    sp.add_argument("--no-twin", action="store_true", help="Open control GUI without MuJoCo 3D window")
    sp.add_argument("--no-tactile", action="store_true", help="Disable tactile sensor board connection")
    sp.add_argument("--mock", action="store_true", help="Run with mock hardware")
    sp.add_argument("--mock-object-width", type=float, default=45.0, help="Virtual object width in mock mode (mm)")
    sp.set_defaults(func=cmd_gui)

    sp = sub.add_parser("torque", help="Enable or disable torque on all 3 servos")
    sp.add_argument("state", choices=["on", "off"], help="Target torque state")
    sp.add_argument("--mock", action="store_true", help="Run with mock hardware")
    sp.set_defaults(func=cmd_torque)

    sp = sub.add_parser("ros2", help="Start optional ROS 2 JointState + WrenchStamped bridge node")
    sp.add_argument("--hz", type=float, default=50.0, help="Publish rate in Hz")
    sp.add_argument("--mock", action="store_true", help="Run with mock hardware")
    sp.set_defaults(func=cmd_ros2)

    return p


def main(argv: list[str] | None = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)
    return int(args.func(args))


if __name__ == "__main__":
    sys.exit(main())
