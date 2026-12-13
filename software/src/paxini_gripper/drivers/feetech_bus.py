"""Feetech STS3250 / STS3215 half-duplex serial bus driver (via FE-URT-1).

Implements Feetech STS Protocol 0 (little-endian 16-bit registers) directly on pyserial
with zero platform-specific binary dependencies, plus a MockFeetechBus for testing.
"""

from __future__ import annotations

import threading
import time
from dataclasses import dataclass
from typing import Iterable, Protocol

import serial
from serial.tools import list_ports

from paxini_gripper.config import (
    ENCODER_MAX_TICK,
    ENCODER_MIN_TICK,
    validate_single_turn_limits,
)

# Feetech STS Protocol 0 instructions
INST_PING = 0x01
INST_READ = 0x02
INST_WRITE = 0x03
INST_SYNC_READ = 0x82
INST_SYNC_WRITE = 0x83

# Verified STS3215 / STS3250 register addresses (see hardware/README.md)
ADDR_ID = 5
ADDR_MIN_ANGLE_LIMIT = 9        # 2 bytes (uint16 LE, EEPROM)
ADDR_MAX_ANGLE_LIMIT = 11       # 2 bytes (uint16 LE, EEPROM)
ADDR_MAX_TEMP = 13              # 1 byte  (deg C, EEPROM)
ADDR_MAX_VOLTAGE = 14           # 1 byte  (0.1 V, EEPROM)
ADDR_MIN_VOLTAGE = 15           # 1 byte  (0.1 V, EEPROM)
ADDR_MAX_TORQUE_LIMIT = 16      # 2 bytes (0..1000, EEPROM)
ADDR_PROTECTION_SWITCH = 19     # 1 byte  (EEPROM)
ADDR_POSITION_OFFSET = 31       # 2 bytes (sign-magnitude bit 11, EEPROM)
ADDR_OPERATING_MODE = 33        # 1 byte  (0 = position servo, EEPROM)

ADDR_TORQUE_ENABLE = 40         # 1 byte  (RAM)
ADDR_ACC = 41                   # 1 byte  (RAM; 0 = max unrestricted)
ADDR_GOAL_POSITION = 42         # 2 bytes (uint16 LE, RAM)
ADDR_GOAL_TIME = 44             # 2 bytes (uint16 LE, RAM)
ADDR_GOAL_SPEED = 46            # 2 bytes (uint16 LE, RAM; 0 = max unrestricted)
ADDR_TORQUE_LIMIT = 48          # 2 bytes (0..1000, RAM)
ADDR_PRESENT_POSITION = 56      # 2 bytes (uint16 LE, RAM)
ADDR_PRESENT_SPEED = 58         # 2 bytes (sign-magnitude bit 15, RAM)
ADDR_PRESENT_LOAD = 60          # 2 bytes (sign-magnitude bit 10, RAM)
ADDR_PRESENT_VOLTAGE = 62       # 1 byte  (0.1 V, RAM)
ADDR_PRESENT_TEMP = 63          # 1 byte  (deg C, RAM)
ADDR_MOVING = 66                # 1 byte  (RAM)
ADDR_PRESENT_CURRENT = 69       # 2 bytes (6.5 mA/unit, RAM)


class FeetechBusError(RuntimeError):
    """Raised on serial communication or protocol framing errors."""


class SafetyLimitError(RuntimeError):
    """Raised when servo EEPROM limits or startup position violate single-turn safety."""


@dataclass(frozen=True)
class ServoEEPROMInfo:
    servo_id: int
    min_tick: int
    max_tick: int
    max_torque_limit: int
    operating_mode: int
    position_offset: int
    present_position: int


@dataclass(frozen=True)
class ServoTelemetry:
    servo_id: int
    position_tick: int
    speed_ticks_s: int
    load_pct: float
    voltage_v: float
    temperature_c: int
    moving: bool
    current_ma: float
    timestamp: float


def _checksum(body: bytes) -> int:
    return (~sum(body)) & 0xFF


def _decode_sign_magnitude(raw: int, sign_bit: int) -> int:
    mask = (1 << sign_bit) - 1
    mag = raw & mask
    return -mag if (raw & (1 << sign_bit)) else mag


def build_packet(servo_id: int, instruction: int, params: bytes = b"") -> bytes:
    length = len(params) + 2
    body = bytes([servo_id, length, instruction]) + params
    return b"\xff\xff" + body + bytes([_checksum(body)])


# Known USB Vendor IDs for USB-UART bridges used on FE-URT-1 (WCH CH340, CP210x, FTDI)
_FE_URT_VIDS = {0x1A86, 0x10C4, 0x0403}
# Known USB Vendor IDs for PaXini High-Speed Communication Board (GigaDevice GD32, STM32 CDC)
_PAXINI_BOARD_VIDS = {0x28E9, 0x0483}


def discover_fe_urt_port() -> str:
    """Auto-detect the Feetech FE-URT-1 USB-UART adapter (CH340/CP210x/FTDI)."""
    ports = list(list_ports.comports())
    if not ports:
        raise FeetechBusError("No serial ports found for FE-URT-1.")

    # 1. Exact USB VID match for common FE-URT-1 bridges (never pick PaXini GD32/STM32 CDC)
    for p in ports:
        if p.vid in _FE_URT_VIDS:
            return p.device

    # 2. Keyword fallback (excluding PaXini VIDs)
    preferred_keywords = ("ch340", "ch341", "cp210", "ftdi", "fe-urt")
    for p in ports:
        if p.vid in _PAXINI_BOARD_VIDS:
            continue
        desc = f"{p.description} {p.manufacturer or ''} {p.hwid}".lower()
        if any(kw in desc for kw in preferred_keywords):
            return p.device

    remaining = [p for p in ports if p.vid not in _PAXINI_BOARD_VIDS]
    if len(remaining) == 1:
        return remaining[0].device

    names = ", ".join(f"{p.device} ({p.description})" for p in ports)
    raise FeetechBusError(
        f"Could not uniquely identify FE-URT-1 among serial ports [{names}]. "
        f"Set servos.port explicitly in gripper_v2.yaml."
    )


class ServoBusProtocol(Protocol):
    def connect(self) -> None: ...
    def close(self) -> None: ...
    def ping(self, servo_id: int) -> bool: ...
    def read_eeprom_info(self, servo_id: int) -> ServoEEPROMInfo: ...
    def verify_single_turn_safety(
        self,
        servo_id: int,
        tolerance_ticks: int = 40,
        require_non_wrapping: bool = True,
    ) -> ServoEEPROMInfo: ...
    def set_torque_enable(self, servo_id: int, enable: bool) -> None: ...
    def set_torque_limit(self, servo_id: int, limit: int) -> None: ...
    def write_goal(
        self,
        servo_id: int,
        position_tick: int,
        speed_ticks_s: int,
        acc: int,
        torque_limit: int | None = None,
    ) -> None: ...
    def sync_write_goals(
        self,
        commands: dict[int, tuple[int, int, int]],
    ) -> None: ...
    def read_telemetry(self, servo_id: int) -> ServoTelemetry: ...


class FeetechSTSBus:
    """Thread-safe Feetech STS half-duplex serial bus driver over FE-URT-1."""

    def __init__(
        self,
        port: str = "auto",
        baudrate: int = 1_000_000,
        timeout_s: float = 0.05,
    ) -> None:
        self.port = port
        self.baudrate = baudrate
        self.timeout_s = timeout_s
        self._ser: serial.Serial | None = None
        self._lock = threading.RLock()

    @property
    def is_connected(self) -> bool:
        return self._ser is not None and self._ser.is_open

    def connect(self) -> None:
        with self._lock:
            if self.is_connected:
                return
            resolved_port = discover_fe_urt_port() if self.port == "auto" else self.port
            self._ser = serial.Serial(
                port=resolved_port,
                baudrate=self.baudrate,
                bytesize=serial.EIGHTBITS,
                parity=serial.PARITY_NONE,
                stopbits=serial.STOPBITS_ONE,
                timeout=self.timeout_s,
                write_timeout=self.timeout_s,
            )
            self.port = resolved_port
            self._ser.reset_input_buffer()
            self._ser.reset_output_buffer()

    def close(self) -> None:
        with self._lock:
            if self._ser is not None:
                try:
                    self._ser.close()
                finally:
                    self._ser = None

    def _require_serial(self) -> serial.Serial:
        if self._ser is None or not self._ser.is_open:
            raise FeetechBusError("FeetechSTSBus is not connected.")
        return self._ser

    def _read_status_packet(self, expected_id: int) -> tuple[int, bytes]:
        ser = self._require_serial()
        deadline = time.monotonic() + max(self.timeout_s * 3.0, 0.05)

        # Synchronize on 0xFF 0xFF header
        ff_count = 0
        while time.monotonic() < deadline:
            b = ser.read(1)
            if not b:
                break
            if b[0] == 0xFF:
                ff_count += 1
                if ff_count >= 2:
                    break
            else:
                ff_count = 0
        else:
            raise FeetechBusError(f"Timeout waiting for header from servo ID {expected_id}.")

        if ff_count < 2:
            raise FeetechBusError(f"No response from servo ID {expected_id} on {self.port}.")

        hdr = ser.read(2)
        if len(hdr) < 2:
            raise FeetechBusError(f"Truncated header from servo ID {expected_id}.")
        resp_id, length = hdr[0], hdr[1]
        if length < 2:
            raise FeetechBusError(f"Invalid packet length {length} from servo ID {resp_id}.")

        rest = ser.read(length)
        if len(rest) < length:
            raise FeetechBusError(f"Truncated payload from servo ID {resp_id}.")

        err_byte = rest[0]
        params = rest[1:-1]
        rx_crc = rest[-1]
        calc_crc = _checksum(bytes([resp_id, length]) + rest[:-1])
        if rx_crc != calc_crc:
            raise FeetechBusError(
                f"Checksum mismatch from servo ID {resp_id}: rx=0x{rx_crc:02X}, calc=0x{calc_crc:02X}."
            )
        if resp_id != expected_id:
            raise FeetechBusError(f"Unexpected responder ID {resp_id} (expected {expected_id}).")
        return err_byte, params

    def _transact(self, servo_id: int, instruction: int, params: bytes = b"") -> tuple[int, bytes]:
        with self._lock:
            ser = self._require_serial()
            ser.reset_input_buffer()
            pkt = build_packet(servo_id, instruction, params)
            ser.write(pkt)
            ser.flush()
            return self._read_status_packet(servo_id)

    def ping(self, servo_id: int) -> bool:
        try:
            self._transact(servo_id, INST_PING)
            return True
        except FeetechBusError:
            return False

    def read_bytes(self, servo_id: int, addr: int, count: int) -> bytes:
        _, params = self._transact(servo_id, INST_READ, bytes([addr, count]))
        if len(params) != count:
            raise FeetechBusError(
                f"Servo {servo_id} returned {len(params)} bytes at addr {addr} (expected {count})."
            )
        return params

    def write_bytes(self, servo_id: int, addr: int, data: bytes, expect_reply: bool = True) -> None:
        with self._lock:
            ser = self._require_serial()
            ser.reset_input_buffer()
            pkt = build_packet(servo_id, INST_WRITE, bytes([addr]) + data)
            ser.write(pkt)
            ser.flush()
            if expect_reply and servo_id != 0xFE:
                self._read_status_packet(servo_id)

    def read_u16(self, servo_id: int, addr: int) -> int:
        raw = self.read_bytes(servo_id, addr, 2)
        return int.from_bytes(raw, "little", signed=False)

    def read_eeprom_info(self, servo_id: int) -> ServoEEPROMInfo:
        # Read registers 9..33 in one contiguous block (25 bytes)
        block = self.read_bytes(servo_id, ADDR_MIN_ANGLE_LIMIT, 25)
        min_tick = int.from_bytes(block[0:2], "little")
        max_tick = int.from_bytes(block[2:4], "little")
        max_torque = int.from_bytes(block[7:9], "little")
        raw_offset = int.from_bytes(block[22:24], "little")
        offset = _decode_sign_magnitude(raw_offset, 11)
        mode = block[24]
        present_pos = self.read_u16(servo_id, ADDR_PRESENT_POSITION)
        return ServoEEPROMInfo(
            servo_id=servo_id,
            min_tick=min_tick,
            max_tick=max_tick,
            max_torque_limit=max_torque,
            operating_mode=mode,
            position_offset=offset,
            present_position=present_pos,
        )

    def verify_single_turn_safety(
        self,
        servo_id: int,
        tolerance_ticks: int = 40,
        require_non_wrapping: bool = True,
    ) -> ServoEEPROMInfo:
        info = self.read_eeprom_info(servo_id)
        if info.operating_mode != 0:
            raise SafetyLimitError(
                f"Servo ID {servo_id} is in operating mode {info.operating_mode} (expected 0 = position mode)."
            )
        if require_non_wrapping:
            try:
                validate_single_turn_limits(info.min_tick, info.max_tick, label=f"Servo ID {servo_id} EEPROM")
            except Exception as exc:
                raise SafetyLimitError(str(exc)) from exc

        lo = max(ENCODER_MIN_TICK, info.min_tick - tolerance_ticks)
        hi = min(ENCODER_MAX_TICK, info.max_tick + tolerance_ticks)
        if not (lo <= info.present_position <= hi):
            raise SafetyLimitError(
                f"Servo ID {servo_id} present position ({info.present_position}) is outside "
                f"EEPROM range [{info.min_tick}, {info.max_tick}] ± {tolerance_ticks} ticks! "
                f"Refusing to enable torque to prevent mechanical collision (possible encoder wrap-around)."
            )
        return info

    def set_torque_enable(self, servo_id: int, enable: bool) -> None:
        self.write_bytes(servo_id, ADDR_TORQUE_ENABLE, bytes([1 if enable else 0]))

    def set_torque_limit(self, servo_id: int, limit: int) -> None:
        clamped = min(max(int(limit), 0), 1000)
        self.write_bytes(servo_id, ADDR_TORQUE_LIMIT, clamped.to_bytes(2, "little"))

    def write_goal(
        self,
        servo_id: int,
        position_tick: int,
        speed_ticks_s: int,
        acc: int,
        torque_limit: int | None = None,
    ) -> None:
        pos = min(max(int(position_tick), ENCODER_MIN_TICK), ENCODER_MAX_TICK)
        spd = min(max(int(speed_ticks_s), 1), 3400)
        acc_val = min(max(int(acc), 1), 254)

        if torque_limit is not None:
            self.set_torque_limit(servo_id, torque_limit)

        # Contiguous write: ADDR_ACC (41), GOAL_POS (42..43), GOAL_TIME=0 (44..45), GOAL_SPEED (46..47)
        payload = (
            bytes([acc_val])
            + pos.to_bytes(2, "little")
            + (0).to_bytes(2, "little")
            + spd.to_bytes(2, "little")
        )
        self.write_bytes(servo_id, ADDR_ACC, payload)

    def sync_write_goals(
        self,
        commands: dict[int, tuple[int, int, int]],
    ) -> None:
        """Broadcast synchronized (position_tick, speed_ticks_s, acc) to multiple servos."""
        if not commands:
            return
        data_len = 7  # acc(1) + pos(2) + time(2) + speed(2)
        params = bytearray([ADDR_ACC, data_len])
        for sid, (pos, spd, acc) in commands.items():
            pos_c = min(max(int(pos), ENCODER_MIN_TICK), ENCODER_MAX_TICK)
            spd_c = min(max(int(spd), 1), 3400)
            acc_c = min(max(int(acc), 1), 254)
            params.append(sid)
            params.append(acc_c)
            params.extend(pos_c.to_bytes(2, "little"))
            params.extend((0).to_bytes(2, "little"))
            params.extend(spd_c.to_bytes(2, "little"))

        with self._lock:
            ser = self._require_serial()
            pkt = build_packet(0xFE, INST_SYNC_WRITE, bytes(params))
            ser.write(pkt)
            ser.flush()

    def read_telemetry(self, servo_id: int) -> ServoTelemetry:
        # Registers 56..70 (15 bytes): pos(2), speed(2), load(2), volt(1), temp(1), async(1), err(1), moving(1), reserved(2), current(2)
        raw = self.read_bytes(servo_id, ADDR_PRESENT_POSITION, 15)
        now = time.monotonic()
        pos = int.from_bytes(raw[0:2], "little")
        spd = _decode_sign_magnitude(int.from_bytes(raw[2:4], "little"), 15)
        load_raw = _decode_sign_magnitude(int.from_bytes(raw[4:6], "little"), 10)
        voltage_v = raw[6] * 0.1
        temp_c = raw[7]
        moving = bool(raw[10])
        current_raw = int.from_bytes(raw[13:15], "little")
        return ServoTelemetry(
            servo_id=servo_id,
            position_tick=pos,
            speed_ticks_s=spd,
            load_pct=load_raw * 0.1,
            voltage_v=voltage_v,
            temperature_c=temp_c,
            moving=moving,
            current_ma=current_raw * 6.5,
            timestamp=now,
        )


@dataclass
class _MockServoState:
    eeprom_min: int
    eeprom_max: int
    position: float
    goal: float
    speed: float = 1200.0
    torque_enabled: bool = False
    torque_limit: int = 600
    last_update: float = 0.0
    injected_load_pct: float | None = None
    injected_current_ma: float | None = None
    jammed: bool = False


class MockFeetechBus:
    """In-memory Feetech STS bus simulator for testing and offline digital twin operation."""

    def __init__(self, initial_servos: dict[int, tuple[int, int, int]]) -> None:
        """initial_servos maps servo_id -> (min_tick, max_tick, initial_pos_tick)."""
        now = time.monotonic()
        self._servos: dict[int, _MockServoState] = {
            sid: _MockServoState(
                eeprom_min=mn,
                eeprom_max=mx,
                position=float(pos),
                goal=float(pos),
                last_update=now,
            )
            for sid, (mn, mx, pos) in initial_servos.items()
        }
        self._connected = False
        self._lock = threading.RLock()

    def connect(self) -> None:
        self._connected = True

    def close(self) -> None:
        self._connected = False

    def _step(self, st: _MockServoState) -> None:
        now = time.monotonic()
        dt = max(0.0, now - st.last_update)
        st.last_update = now
        if not st.torque_enabled or st.jammed:
            return
        delta = st.goal - st.position
        max_step = max(st.speed, 100.0) * dt
        if abs(delta) <= max_step:
            st.position = st.goal
        else:
            st.position += max_step if delta > 0 else -max_step

    def _get(self, servo_id: int) -> _MockServoState:
        if not self._connected:
            raise FeetechBusError("MockFeetechBus is not connected.")
        if servo_id not in self._servos:
            raise FeetechBusError(f"Mock servo ID {servo_id} not found.")
        return self._servos[servo_id]

    def ping(self, servo_id: int) -> bool:
        return self._connected and servo_id in self._servos

    def read_eeprom_info(self, servo_id: int) -> ServoEEPROMInfo:
        with self._lock:
            st = self._get(servo_id)
            self._step(st)
            return ServoEEPROMInfo(
                servo_id=servo_id,
                min_tick=st.eeprom_min,
                max_tick=st.eeprom_max,
                max_torque_limit=600,
                operating_mode=0,
                position_offset=0,
                present_position=int(round(st.position)),
            )

    def verify_single_turn_safety(
        self,
        servo_id: int,
        tolerance_ticks: int = 40,
        require_non_wrapping: bool = True,
    ) -> ServoEEPROMInfo:
        info = self.read_eeprom_info(servo_id)
        if require_non_wrapping:
            try:
                validate_single_turn_limits(info.min_tick, info.max_tick, label=f"Mock servo ID {servo_id}")
            except Exception as exc:
                raise SafetyLimitError(str(exc)) from exc
        if not (info.min_tick - tolerance_ticks <= info.present_position <= info.max_tick + tolerance_ticks):
            raise SafetyLimitError(f"Mock servo ID {servo_id} position out of EEPROM bounds.")
        return info

    def set_torque_enable(self, servo_id: int, enable: bool) -> None:
        with self._lock:
            st = self._get(servo_id)
            self._step(st)
            st.torque_enabled = bool(enable)
            if enable:
                st.goal = st.position

    def set_torque_limit(self, servo_id: int, limit: int) -> None:
        with self._lock:
            st = self._get(servo_id)
            st.torque_limit = min(max(int(limit), 0), 1000)

    def write_goal(
        self,
        servo_id: int,
        position_tick: int,
        speed_ticks_s: int,
        acc: int,
        torque_limit: int | None = None,
    ) -> None:
        with self._lock:
            st = self._get(servo_id)
            self._step(st)
            clamped = min(max(int(position_tick), st.eeprom_min), st.eeprom_max)
            st.goal = float(clamped)
            st.speed = float(max(speed_ticks_s, 1))
            if torque_limit is not None:
                st.torque_limit = min(max(int(torque_limit), 0), 1000)

    def sync_write_goals(self, commands: dict[int, tuple[int, int, int]]) -> None:
        for sid, (pos, spd, acc) in commands.items():
            self.write_goal(sid, pos, spd, acc)

    def read_telemetry(self, servo_id: int) -> ServoTelemetry:
        with self._lock:
            st = self._get(servo_id)
            self._step(st)
            moving = st.torque_enabled and abs(st.goal - st.position) > 1.0
            spd = int(st.speed if st.goal > st.position else -st.speed) if moving else 0
            load = st.injected_load_pct if st.injected_load_pct is not None else (8.0 if moving else 1.5)
            curr = st.injected_current_ma if st.injected_current_ma is not None else (180.0 if moving else 45.0)
            return ServoTelemetry(
                servo_id=servo_id,
                position_tick=int(round(st.position)),
                speed_ticks_s=spd,
                load_pct=load,
                voltage_v=12.1,
                temperature_c=31,
                moving=moving,
                current_ma=curr,
                timestamp=time.monotonic(),
            )

    def inject_load(
        self,
        servo_id: int,
        *,
        load_pct: float | None = None,
        current_ma: float | None = None,
        jammed: bool = False,
    ) -> None:
        """Test helper to simulate servo load/current spikes or a rigid mechanical jam."""
        with self._lock:
            st = self._servos[servo_id]
            st.injected_load_pct = load_pct
            st.injected_current_ma = current_ma
            st.jammed = jammed

    def force_position(self, servo_id: int, tick: int) -> None:
        """Test helper to inject an arbitrary servo position (e.g. out-of-bounds check)."""
        with self._lock:
            st = self._servos[servo_id]
            st.position = float(tick)
            st.goal = float(tick)
            st.last_update = time.monotonic()
