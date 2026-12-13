"""High-level GripperController unifying FE-URT-1 servos, PaXini sensors, and kinematics."""

from __future__ import annotations

import logging
import math
import threading
import time
from dataclasses import dataclass

import numpy as np

logger = logging.getLogger(__name__)

from paxini_gripper.config import GripperConfig, load_config
from paxini_gripper.drivers.feetech_bus import (
    FeetechSTSBus,
    MockFeetechBus,
    ServoBusProtocol,
    ServoEEPROMInfo,
    ServoTelemetry,
)
from paxini_gripper.drivers.paxini_sensor import (
    MockPaxiniSensor,
    PaxiniHighSpeedSensor,
    TactilePairFrame,
    TactileSensorProtocol,
)
from paxini_gripper.kinematics import GripperKinematics


@dataclass(frozen=True)
class FingerAngles:
    left_deg: float
    right_deg: float

    @property
    def left_rad(self) -> float:
        return math.radians(self.left_deg)

    @property
    def right_rad(self) -> float:
        return math.radians(self.right_deg)


@dataclass(frozen=True)
class GripperState:
    """Complete kinematic + actuator + 6-DOF tactile snapshot of the gripper."""

    width_mm: float
    left_finger_deg: float
    right_finger_deg: float
    gripper_servo: ServoTelemetry
    left_servo: ServoTelemetry
    right_servo: ServoTelemetry
    tactile: TactilePairFrame
    left_force_base_n: tuple[float, float, float]
    right_force_base_n: tuple[float, float, float]
    left_torque_base_nm: tuple[float, float, float]
    right_torque_base_nm: tuple[float, float, float]
    tcp_force_base_n: tuple[float, float, float]
    tcp_torque_base_nm: tuple[float, float, float]
    tactile_healthy: bool
    timestamp: float

    @property
    def slide_m(self) -> float:
        return 0.5 * (self.width_mm / 1000.0)

    @property
    def left_finger_rad(self) -> float:
        return math.radians(self.left_finger_deg)

    @property
    def right_finger_rad(self) -> float:
        return math.radians(self.right_finger_deg)


@dataclass(frozen=True)
class GraspResult:
    contact_reached: bool
    reason: str
    final_width_mm: float
    left_normal_force_n: float
    right_normal_force_n: float
    elapsed_s: float
    used_fallback: bool = False
    servo_load_pct: float = 0.0
    servo_current_ma: float = 0.0


class GripperController:
    """Unified control interface for the PaXini v2.0.0 3-DOF tactile gripper.

    Supports both real hardware (`mock=False`) and simulated offline operation (`mock=True`).
    """

    def __init__(
        self,
        config: GripperConfig | None = None,
        *,
        mock: bool = False,
        enable_tactile: bool = True,
        enable_torque_on_connect: bool = True,
        bus: ServoBusProtocol | None = None,
        sensor: TactileSensorProtocol | None = None,
        mock_object_width_mm: float | None = 45.0,
    ) -> None:
        self.cfg = config if config is not None else load_config()
        self.cfg.validate()
        self.kin = GripperKinematics(self.cfg)
        self.mock = mock
        self.enable_tactile = enable_tactile
        self._enable_torque_on_connect = enable_torque_on_connect

        if bus is not None:
            self.bus: ServoBusProtocol = bus
        elif mock:
            g = self.cfg.servos.gripper
            lf = self.cfg.servos.left_finger
            rf = self.cfg.servos.right_finger
            open_tick = g.max_tick if g.open_is_higher_tick else g.min_tick
            self.bus = MockFeetechBus(
                {
                    g.id: (g.min_tick, g.max_tick, open_tick),
                    lf.id: (lf.min_tick, lf.max_tick, int(round(lf.resolved_neutral_tick))),
                    rf.id: (rf.min_tick, rf.max_tick, int(round(rf.resolved_neutral_tick))),
                }
            )
        else:
            self.bus = FeetechSTSBus(
                port=self.cfg.servos.port,
                baudrate=self.cfg.servos.baudrate,
                timeout_s=self.cfg.servos.timeout_s,
            )

        self.sensor: TactileSensorProtocol | None
        if not enable_tactile:
            self.sensor = None
        elif sensor is not None:
            self.sensor = sensor
        elif mock:
            self.sensor = MockPaxiniSensor(
                left_channel=self.cfg.tactile.left_channel or "port_1",
                right_channel=self.cfg.tactile.right_channel or "port_2",
                virtual_object_width_mm=mock_object_width_mm,
            )
        else:
            self.sensor = PaxiniHighSpeedSensor(
                port=self.cfg.tactile.port,
                left_channel=self.cfg.tactile.left_channel,
                right_channel=self.cfg.tactile.right_channel,
                poll_hz=self.cfg.tactile.poll_hz,
            )

        self.eeprom_info: dict[str, ServoEEPROMInfo] = {}
        self._connected = False
        self._torque_enabled = False
        self._cancel_motion = threading.Event()

    def __enter__(self) -> "GripperController":
        self.connect(enable_torque=self._enable_torque_on_connect)
        return self

    def __exit__(self, exc_type, exc_val, exc_tb) -> None:
        self.close()

    def connect(self, enable_torque: bool = True) -> None:
        """Connect to servos & sensors, verify EEPROM single-turn limits, and optionally enable torque."""
        self.bus.connect()

        s_cfg = self.cfg.servos
        servo_map = [
            ("gripper", s_cfg.gripper),
            ("left_finger", s_cfg.left_finger),
            ("right_finger", s_cfg.right_finger),
        ]

        # 1. Verify all 3 servos pass single-turn non-wrapping EEPROM safety checks BEFORE torque-on
        for name, sc in servo_map:
            info = self.bus.verify_single_turn_safety(
                sc.id,
                tolerance_ticks=s_cfg.startup_position_tolerance_ticks,
                require_non_wrapping=s_cfg.require_non_wrapping_eeprom,
            )
            self.eeprom_info[name] = info
            if s_cfg.read_eeprom_limits_on_connect:
                sc.min_tick = info.min_tick
                sc.max_tick = info.max_tick

        # Re-validate after syncing live EEPROM bounds
        self.cfg.validate()

        # 2. Apply runtime torque limits and set torque state explicitly
        for _, sc in servo_map:
            self.bus.set_torque_limit(sc.id, s_cfg.default_torque_limit)
            self.bus.set_torque_enable(sc.id, enable_torque)
        self._torque_enabled = bool(enable_torque)

        # 3. Connect tactile sensor board (excluding FE-URT-1 serial port from auto-discovery)
        if self.sensor is not None:
            if isinstance(self.sensor, PaxiniHighSpeedSensor) and isinstance(self.bus, FeetechSTSBus):
                self.sensor._exclude_ports.add(self.bus.port)
            if isinstance(self.sensor, MockPaxiniSensor):
                self.sensor.set_width_provider(self.get_width_mm)
            self.sensor.connect()
            if self.cfg.tactile.tare_on_connect:
                self.sensor.tare()

        self._connected = True

    def close(self, disable_torque: bool = False) -> None:
        if self.sensor is not None:
            try:
                self.sensor.close()
            except Exception:
                pass
        if self._connected and disable_torque:
            for sid in (
                self.cfg.servos.gripper.id,
                self.cfg.servos.left_finger.id,
                self.cfg.servos.right_finger.id,
            ):
                try:
                    self.bus.set_torque_enable(sid, False)
                except Exception:
                    pass
        try:
            self.bus.close()
        finally:
            self._connected = False

    @property
    def torque_enabled(self) -> bool:
        return self._torque_enabled

    def set_torque(self, enable: bool) -> None:
        for sid in (
            self.cfg.servos.gripper.id,
            self.cfg.servos.left_finger.id,
            self.cfg.servos.right_finger.id,
        ):
            self.bus.set_torque_enable(sid, enable)
        self._torque_enabled = bool(enable)

    def stop_motion(self) -> None:
        """Cancel any active grasp/safe-close loop and hold current jaw position."""
        self._cancel_motion.set()
        if self._connected and self._torque_enabled:
            try:
                cur_w = self.get_width_mm()
                self.set_width(cur_w)
            except Exception:
                pass

    def is_tactile_healthy(self, frame: TactilePairFrame | None = None) -> bool:
        """Return True iff tactile sensor is attached, streaming fresh frames, and values are finite."""
        if self.sensor is None:
            return False
        if hasattr(self.sensor, "has_received_frame") and not self.sensor.has_received_frame:
            return False
        tf = frame if frame is not None else self.get_tactile()
        age = time.monotonic() - tf.timestamp
        if age < 0.0 or age > self.cfg.control.tactile_stale_timeout_s:
            return False
        vals = (*tf.left.resultant_force_n, *tf.right.resultant_force_n)
        return all(math.isfinite(v) for v in vals)

    def tare_tactile(self, samples: int = 10) -> None:
        if self.sensor is not None:
            self.sensor.tare(samples=samples)

    def hardware_calibrate_tactile(self) -> None:
        """Trigger official hardware zero calibration on PaXini board (pads must be untouched)."""
        if isinstance(self.sensor, PaxiniHighSpeedSensor):
            self.sensor.hardware_calibrate()
        elif self.sensor is not None:
            self.sensor.tare()

    # ------------------------------------------------------------------
    # State Readout
    # ------------------------------------------------------------------
    def get_width_mm(self) -> float:
        t = self.bus.read_telemetry(self.cfg.servos.gripper.id)
        return self.kin.tick_to_width_mm(t.position_tick)

    def get_finger_angles(self) -> FingerAngles:
        tl = self.bus.read_telemetry(self.cfg.servos.left_finger.id)
        tr = self.bus.read_telemetry(self.cfg.servos.right_finger.id)
        return FingerAngles(
            left_deg=self.kin.tick_to_finger_deg("left", tl.position_tick),
            right_deg=self.kin.tick_to_finger_deg("right", tr.position_tick),
        )

    def get_tactile(self) -> TactilePairFrame:
        if self.sensor is None:
            from paxini_gripper.drivers.paxini_sensor import TactileFrame
            now = time.monotonic()
            return TactilePairFrame(
                left=TactileFrame.zero("disabled"),
                right=TactileFrame.zero("disabled"),
                timestamp=now,
            )
        return self.sensor.get_latest()

    def get_state(self) -> GripperState:
        tg = self.bus.read_telemetry(self.cfg.servos.gripper.id)
        tl = self.bus.read_telemetry(self.cfg.servos.left_finger.id)
        tr = self.bus.read_telemetry(self.cfg.servos.right_finger.id)
        tactile = self.get_tactile()

        width_mm = self.kin.tick_to_width_mm(tg.position_tick)
        left_deg = self.kin.tick_to_finger_deg("left", tl.position_tick)
        right_deg = self.kin.tick_to_finger_deg("right", tr.position_tick)

        l_rad = math.radians(left_deg)
        r_rad = math.radians(right_deg)
        lf_base = self.kin.force_pad_to_base("left", tactile.left.resultant_force_n, l_rad)
        rf_base = self.kin.force_pad_to_base("right", tactile.right.resultant_force_n, r_rad)
        lt_base = self.kin.force_pad_to_base("left", tactile.left.torque_nm, l_rad)
        rt_base = self.kin.force_pad_to_base("right", tactile.right.torque_nm, r_rad)

        # Net 6-DOF wrench at gripper_tcp_link (between both pad centers at Z=152.95 mm)
        half_m = self.kin.width_mm_to_slide_m(width_mm)
        p_l_from_tcp = np.array([half_m, 0.0, 0.0], dtype=np.float64)
        p_r_from_tcp = np.array([-half_m, 0.0, 0.0], dtype=np.float64)
        tcp_f = lf_base + rf_base
        tcp_t = (lt_base + np.cross(p_l_from_tcp, lf_base)) + (rt_base + np.cross(p_r_from_tcp, rf_base))

        return GripperState(
            width_mm=width_mm,
            left_finger_deg=left_deg,
            right_finger_deg=right_deg,
            gripper_servo=tg,
            left_servo=tl,
            right_servo=tr,
            tactile=tactile,
            left_force_base_n=(float(lf_base[0]), float(lf_base[1]), float(lf_base[2])),
            right_force_base_n=(float(rf_base[0]), float(rf_base[1]), float(rf_base[2])),
            left_torque_base_nm=(float(lt_base[0]), float(lt_base[1]), float(lt_base[2])),
            right_torque_base_nm=(float(rt_base[0]), float(rt_base[1]), float(rt_base[2])),
            tcp_force_base_n=(float(tcp_f[0]), float(tcp_f[1]), float(tcp_f[2])),
            tcp_torque_base_nm=(float(tcp_t[0]), float(tcp_t[1]), float(tcp_t[2])),
            tactile_healthy=self.is_tactile_healthy(tactile),
            timestamp=time.monotonic(),
        )

    # ------------------------------------------------------------------
    # Motion Commands
    # ------------------------------------------------------------------
    def set_width(
        self,
        width_mm: float,
        *,
        speed: int | None = None,
        acc: int | None = None,
        torque_limit: int | None = None,
        wait: bool = False,
        timeout_s: float = 5.0,
        tolerance_mm: float = 1.0,
        force_guard: bool = True,
        max_force_n: float | None = None,
    ) -> int:
        """Command parallel jaw opening width (mm), clamped safely inside software/EEPROM limits.

        When `force_guard=True` (default), closing moves (`width_mm < current_width`) are
        guarded by `max_force_n` (default `control.max_safe_force_n`) and STS3250 torque/current
        fallback: if contact force or stall load is already exceeded, further closing is blocked
        (opening wider is always allowed), and `wait=True` stops immediately on impact.
        """
        c_cfg = self.cfg.control
        f_limit = max_force_n if max_force_n is not None else c_cfg.max_safe_force_n
        spd = speed if speed is not None else self.cfg.servos.default_speed_ticks_s
        acc_v = acc if acc is not None else self.cfg.servos.default_acc

        closing = False
        if force_guard and self._connected:
            telem = self.bus.read_telemetry(self.cfg.servos.gripper.id)
            cur_w = self.kin.tick_to_width_mm(telem.position_tick)
            closing = width_mm < cur_w - 0.2
            if closing:
                tactile = self.get_tactile()
                healthy = self.is_tactile_healthy(tactile)
                over_force = healthy and max(tactile.left.normal_force_n, tactile.right.normal_force_n) >= f_limit
                over_servo = (
                    abs(telem.load_pct) >= c_cfg.grasp_stall_load_pct
                    or telem.current_ma >= c_cfg.grasp_stall_current_ma
                )
                if over_force or (not healthy and over_servo):
                    width_mm = cur_w
                    closing = False

        tick = self.kin.width_mm_to_tick(width_mm, clamp_soft=True)
        self.bus.write_goal(
            self.cfg.servos.gripper.id,
            position_tick=tick,
            speed_ticks_s=spd,
            acc=acc_v,
            torque_limit=torque_limit,
        )
        if wait:
            target_mm = self.kin.tick_to_width_mm(tick)
            deadline = time.monotonic() + timeout_s
            while time.monotonic() < deadline:
                telem = self.bus.read_telemetry(self.cfg.servos.gripper.id)
                cur_w = self.kin.tick_to_width_mm(telem.position_tick)
                if force_guard and closing:
                    tactile = self.get_tactile()
                    healthy = self.is_tactile_healthy(tactile)
                    over_force = healthy and max(tactile.left.normal_force_n, tactile.right.normal_force_n) >= f_limit
                    over_servo = (
                        abs(telem.load_pct) >= c_cfg.grasp_stall_load_pct
                        or telem.current_ma >= c_cfg.grasp_stall_current_ma
                    )
                    if over_force or over_servo:
                        hold_tick = self.kin.width_mm_to_tick(cur_w, clamp_soft=True)
                        self.bus.write_goal(
                            self.cfg.servos.gripper.id,
                            position_tick=hold_tick,
                            speed_ticks_s=spd,
                            acc=acc_v,
                            torque_limit=torque_limit,
                        )
                        return hold_tick
                if abs(cur_w - target_mm) <= tolerance_mm:
                    break
                time.sleep(0.02)
        return tick

    def open(self, *, speed: int | None = None, wait: bool = False) -> int:
        return self.set_width(self.cfg.servos.gripper.soft_max_width_mm, speed=speed, wait=wait)

    def close_jaws(
        self,
        *,
        safe: bool = True,
        max_force_n: float | None = None,
        speed: int | None = None,
        wait: bool = False,
    ) -> int | GraspResult:
        """Close jaws safely with automatic max_safe_force_n + servo-torque stop (default safe=True).

        Pass `safe=False` only if you intentionally want an unmonitored position move.
        """
        if safe:
            limit = max_force_n if max_force_n is not None else self.cfg.control.max_safe_force_n
            return self.grasp_until_contact(
                target_force_n=limit,
                min_width_mm=self.cfg.servos.gripper.soft_min_width_mm,
                speed=speed,
            )
        return self.set_width(self.cfg.servos.gripper.soft_min_width_mm, speed=speed, wait=wait)

    def set_finger_angles(
        self,
        left_deg: float,
        right_deg: float,
        *,
        speed: int | None = None,
        acc: int | None = None,
        wait: bool = False,
        timeout_s: float = 4.0,
        tolerance_deg: float = 2.0,
    ) -> tuple[int, int]:
        """Command both rotating fingers (degrees in gripper frame, 0 = neutral straight)."""
        l_tick = self.kin.finger_deg_to_tick("left", left_deg, clamp_soft=True)
        r_tick = self.kin.finger_deg_to_tick("right", right_deg, clamp_soft=True)
        spd = speed if speed is not None else self.cfg.servos.default_speed_ticks_s
        acc_v = acc if acc is not None else self.cfg.servos.default_acc

        self.bus.sync_write_goals(
            {
                self.cfg.servos.left_finger.id: (l_tick, spd, acc_v),
                self.cfg.servos.right_finger.id: (r_tick, spd, acc_v),
            }
        )
        if wait:
            target_l = self.kin.tick_to_finger_deg("left", l_tick)
            target_r = self.kin.tick_to_finger_deg("right", r_tick)
            deadline = time.monotonic() + timeout_s
            while time.monotonic() < deadline:
                ang = self.get_finger_angles()
                if abs(ang.left_deg - target_l) <= tolerance_deg and abs(ang.right_deg - target_r) <= tolerance_deg:
                    break
                time.sleep(0.02)
        return l_tick, r_tick

    def roll_fingers(
        self,
        angle_deg: float,
        *,
        speed: int | None = None,
        acc: int | None = None,
        wait: bool = False,
    ) -> tuple[int, int]:
        """Rotate both fingers synchronously to the same gripper-frame angle for in-hand rolling."""
        return self.set_finger_angles(angle_deg, angle_deg, speed=speed, acc=acc, wait=wait)

    def reset_neutral(self, *, open_jaws: bool = True, wait: bool = False) -> None:
        self.set_finger_angles(0.0, 0.0, wait=wait)
        if open_jaws:
            self.open(wait=wait)

    # ------------------------------------------------------------------
    # Tactile-Reactive Grasp Primitive (4-Layer Safety & Servo Fallback)
    # ------------------------------------------------------------------
    def grasp_until_contact(
        self,
        target_force_n: float | None = None,
        *,
        min_width_mm: float = 0.0,
        step_mm: float | None = None,
        speed: int | None = None,
        acc: int | None = None,
        torque_limit: int | None = None,
        timeout_s: float = 8.0,
        require_both_pads: bool = False,
        allow_unsafe_force: bool = False,
    ) -> GraspResult:
        """Close the gripper incrementally until contact is detected safely.

        4-Layer Defense-in-Depth:
          1. Tactile force stop at `target_force_n` (clamped <= `max_safe_force_n` unless overridden).
          2. Automatic tactile health/staleness guard: if tactile stream is offline or stale
             (> `tactile_stale_timeout_s`), automatically drops STS3250 torque cap to
             `fallback_torque_limit` and falls back cleanly to servo torque/stall sensing.
          3. Servo load (`load_pct`), current (`current_ma`), and persistent position-following
             stall detection always run as simultaneous safety backup.
          4. Firmware EEPROM protection (hard limits + 60% torque cap + overload timer).
        """
        c_cfg = self.cfg.control
        req_force = target_force_n if target_force_n is not None else c_cfg.grasp_default_target_force_n
        if not allow_unsafe_force and req_force > c_cfg.max_safe_force_n:
            logger.warning(
                "Requested grasp force %.2f N exceeds max_safe_force_n=%.2f N; clamping.",
                req_force,
                c_cfg.max_safe_force_n,
            )
            target_f = c_cfg.max_safe_force_n
        else:
            target_f = max(0.05, float(req_force))

        step = step_mm if step_mm is not None else c_cfg.grasp_step_mm
        period = 1.0 / max(c_cfg.grasp_loop_hz, 5.0)
        spd = speed if speed is not None else max(300, self.cfg.servos.default_speed_ticks_s // 2)
        acc_v = acc if acc is not None else self.cfg.servos.default_acc
        min_w = max(min_width_mm, self.cfg.servos.gripper.soft_min_width_mm)

        self._cancel_motion.clear()
        if not self._torque_enabled:
            self.set_torque(True)

        t0 = time.monotonic()
        used_fallback = False
        fallback_cap_applied = False
        stall_start: float | None = None
        stall_ref_width: float | None = None
        last_cmd_width: float | None = None
        active_torque_limit = torque_limit if torque_limit is not None else self.cfg.servos.default_torque_limit

        try:
            while True:
                now = time.monotonic()
                elapsed = now - t0

                telem = self.bus.read_telemetry(self.cfg.servos.gripper.id)
                current_width = self.kin.tick_to_width_mm(telem.position_tick)
                tactile = self.get_tactile()
                healthy = self.is_tactile_healthy(tactile)
                fl = tactile.left.normal_force_n if healthy else 0.0
                fr = tactile.right.normal_force_n if healthy else 0.0

                if self._cancel_motion.is_set():
                    self.set_width(current_width, speed=spd, acc=acc_v, torque_limit=active_torque_limit)
                    return GraspResult(
                        contact_reached=False,
                        reason="cancelled",
                        final_width_mm=current_width,
                        left_normal_force_n=fl,
                        right_normal_force_n=fr,
                        elapsed_s=elapsed,
                        used_fallback=used_fallback,
                        servo_load_pct=telem.load_pct,
                        servo_current_ma=telem.current_ma,
                    )

                # Layer 2: Automatic fallback to gentler servo torque cap when tactile is unhealthy/stale
                if not healthy and not fallback_cap_applied:
                    used_fallback = True
                    fallback_cap_applied = True
                    active_torque_limit = min(active_torque_limit, c_cfg.fallback_torque_limit)
                    self.bus.set_torque_limit(self.cfg.servos.gripper.id, active_torque_limit)
                    logger.warning(
                        "Tactile sensor unavailable or stale; falling back to STS3250 torque/stall sensing "
                        "(torque_limit=%d).",
                        active_torque_limit,
                    )

                # Layer 1: Primary tactile contact force stop (only when tactile stream is fresh & healthy)
                if healthy:
                    reached = (
                        (fl >= target_f and fr >= target_f)
                        if require_both_pads
                        else (max(fl, fr) >= target_f)
                    )
                    if reached:
                        self.set_width(current_width, speed=spd, acc=acc_v, torque_limit=active_torque_limit)
                        return GraspResult(
                            contact_reached=True,
                            reason="target_force_reached",
                            final_width_mm=current_width,
                            left_normal_force_n=fl,
                            right_normal_force_n=fr,
                            elapsed_s=elapsed,
                            used_fallback=used_fallback,
                            servo_load_pct=telem.load_pct,
                            servo_current_ma=telem.current_ma,
                        )

                # Layer 3: Servo torque / current / position-following stall sensing (always active!)
                load_tripped = abs(telem.load_pct) >= c_cfg.grasp_stall_load_pct
                current_tripped = telem.current_ma >= c_cfg.grasp_stall_current_ma

                pos_stalled = False
                if last_cmd_width is not None and (current_width - last_cmd_width) >= 0.4:
                    # True stall: jaws stopped closing (< 0.3 mm motion) while still commanded to close
                    if stall_ref_width is None or abs(current_width - stall_ref_width) >= 0.3:
                        stall_ref_width = current_width
                        stall_start = now
                    elif stall_start is not None and (now - stall_start) >= c_cfg.grasp_stall_duration_s:
                        pos_stalled = True
                else:
                    stall_ref_width = None
                    stall_start = None

                if load_tripped or current_tripped or pos_stalled:
                    self.set_width(current_width, speed=spd, acc=acc_v, torque_limit=active_torque_limit)
                    if used_fallback:
                        reason = "servo_torque_fallback"
                    elif load_tripped:
                        reason = "servo_load_limit_reached"
                    elif current_tripped:
                        reason = "servo_current_limit_reached"
                    else:
                        reason = "servo_position_stall"
                    return GraspResult(
                        contact_reached=True,
                        reason=reason,
                        final_width_mm=current_width,
                        left_normal_force_n=fl,
                        right_normal_force_n=fr,
                        elapsed_s=elapsed,
                        used_fallback=used_fallback,
                        servo_load_pct=telem.load_pct,
                        servo_current_ma=telem.current_ma,
                    )

                if current_width <= min_w + 0.5:
                    return GraspResult(
                        contact_reached=False,
                        reason="min_width_reached",
                        final_width_mm=current_width,
                        left_normal_force_n=fl,
                        right_normal_force_n=fr,
                        elapsed_s=elapsed,
                        used_fallback=used_fallback,
                        servo_load_pct=telem.load_pct,
                        servo_current_ma=telem.current_ma,
                    )

                if elapsed >= timeout_s:
                    self.set_width(current_width, speed=spd, acc=acc_v, torque_limit=active_torque_limit)
                    return GraspResult(
                        contact_reached=False,
                        reason="timeout",
                        final_width_mm=current_width,
                        left_normal_force_n=fl,
                        right_normal_force_n=fr,
                        elapsed_s=elapsed,
                        used_fallback=used_fallback,
                        servo_load_pct=telem.load_pct,
                        servo_current_ma=telem.current_ma,
                    )

                # Advance goal smoothly just ahead of actual current width
                next_width = max(min_w, current_width - step)
                last_cmd_width = next_width
                self.set_width(
                    next_width,
                    speed=spd,
                    acc=acc_v,
                    torque_limit=active_torque_limit,
                    force_guard=False,
                )
                time.sleep(period)
        finally:
            # Restore default runtime torque cap if we dropped it during fallback
            if fallback_cap_applied:
                try:
                    self.bus.set_torque_limit(self.cfg.servos.gripper.id, self.cfg.servos.default_torque_limit)
                except Exception:
                    pass
