"""PaXini PX-6AX GEN3 CP-L5325-Omega dual-sensor reader via High-Speed Communication Board.

Wraps the pip-installable `paxini-sdk` (HighSpeedHandBoard) with:
  - Auto-discovery of which 2 of the 5 board ports have connected sensors
  - Persistent Left / Right channel binding + 3-second interactive touch-to-bind
  - Baseline tare / zeroing
  - Background polling thread so control loops never block on serial I/O
  - MockPaxiniSensor backend for offline development, unit testing, and digital twin demos
"""

from __future__ import annotations

import math
import threading
import time
from dataclasses import dataclass, field
from typing import Any, Callable, Protocol

import numpy as np
from serial.tools import list_ports


from paxini_gripper.tactile_geometry import TaxelGeometry, load_default_taxel_geometry


class PaxiniSensorError(RuntimeError):
    """Raised on PaXini High-Speed Board communication or SDK errors."""


class SensorPortMismatchError(PaxiniSensorError):
    """Raised when configured left/right channels do not match currently active board ports."""


@dataclass(frozen=True)
class TactileFrame:
    """Single-pad tactile reading in the CP-L5325-Omega sensor frame (+Y tip, +Z inward)."""

    channel: str | int
    resultant_force_n: tuple[float, float, float]  # (Fx, Fy, Fz) in Newtons
    taxels_n: np.ndarray                           # shape (N, 3) distributed forces in Newtons
    timestamp: float
    sensor_model: str = "CP-L5325-Omega"
    torque_nm: tuple[float, float, float] = (0.0, 0.0, 0.0)  # (Tx, Ty, Tz) in N*m around pad center
    cop_m: tuple[float, float, float] | None = None          # 3D Center of Pressure (m) in sensor frame
    active_taxels: int = 0

    @property
    def fx(self) -> float:
        return self.resultant_force_n[0]

    @property
    def fy(self) -> float:
        return self.resultant_force_n[1]

    @property
    def fz(self) -> float:
        return self.resultant_force_n[2]

    @property
    def tx(self) -> float:
        return self.torque_nm[0]

    @property
    def ty(self) -> float:
        return self.torque_nm[1]

    @property
    def tz(self) -> float:
        return self.torque_nm[2]

    @property
    def wrench_6d(self) -> tuple[float, float, float, float, float, float]:
        """Full 6-DOF wrench (Fx, Fy, Fz [N], Tx, Ty, Tz [N*m]) in sensor frame."""
        return (*self.resultant_force_n, *self.torque_nm)

    @property
    def normal_force_n(self) -> float:
        """Normal contact compression magnitude (Newtons)."""
        return max(0.0, self.resultant_force_n[2])

    @property
    def force_magnitude_n(self) -> float:
        fx, fy, fz = self.resultant_force_n
        return math.sqrt(fx * fx + fy * fy + fz * fz)

    @property
    def shear_force_n(self) -> float:
        fx, fy, _ = self.resultant_force_n
        return math.hypot(fx, fy)

    @classmethod
    def zero(cls, channel: str | int = "none", n_taxels: int = 239) -> "TactileFrame":
        return cls(
            channel=channel,
            resultant_force_n=(0.0, 0.0, 0.0),
            taxels_n=np.zeros((n_taxels, 3), dtype=np.float32),
            timestamp=time.monotonic(),
        )


@dataclass(frozen=True)
class TactilePairFrame:
    """Synchronized left + right claw tactile snapshot."""

    left: TactileFrame
    right: TactileFrame
    timestamp: float

    @property
    def total_normal_force_n(self) -> float:
        return self.left.normal_force_n + self.right.normal_force_n

    @property
    def max_normal_force_n(self) -> float:
        return max(self.left.normal_force_n, self.right.normal_force_n)


class TactileSensorProtocol(Protocol):
    left_channel: str | int | None
    right_channel: str | int | None

    def connect(self) -> None: ...
    def close(self) -> None: ...
    def detect_active_channels(self) -> list[str | int]: ...
    def read_raw_channels(self) -> dict[str | int, TactileFrame]: ...
    def bind_channels(self, left: str | int, right: str | int) -> None: ...
    def tare(self, samples: int = 10) -> None: ...
    def get_latest(self) -> TactilePairFrame: ...


# GigaDevice GD32 (0x28E9:0x018A) and STM32 (0x0483) USB CDC VIDs used by PaXini High-Speed Boards
_PAXINI_VIDS = {0x28E9, 0x0483}
# WCH CH340 (0x1A86) used by FE-URT-1 servo adapter — deprioritize during PaXini discovery
_FE_URT_VIDS = {0x1A86}


def discover_paxini_port(exclude_ports: set[str] | None = None, probe_sdk: bool = True) -> str:
    """Auto-detect the PaXini High-Speed Communication Board serial port.

    Orders candidate ports by USB VID (GigaDevice GD32 / STM32 CDC first, CH340 last)
    and optionally probes with HighSpeedHandBoard.read_version() to guarantee the right port.
    """
    excluded = {p.lower() for p in (exclude_ports or set())}
    candidates = [p for p in list_ports.comports() if p.device.lower() not in excluded]
    if not candidates:
        raise PaxiniSensorError("No available serial ports found for PaXini High-Speed Board.")

    def _priority(p) -> tuple[int, str]:
        desc = f"{p.description} {p.manufacturer or ''} {p.hwid}".lower()
        if p.vid in _PAXINI_VIDS:
            return (0, p.device)
        if any(kw in desc for kw in ("paxini", "usb serial device", "acm", "cdc", "stm")):
            return (1, p.device)
        if p.vid in _FE_URT_VIDS or "ch340" in desc or "ch341" in desc:
            return (3, p.device)
        return (2, p.device)

    ordered = sorted(candidates, key=_priority)

    # Actively verify with a fast handshake probe when paxini-sdk is available
    if probe_sdk:
        try:
            from paxini_sdk import HighSpeedHandBoard  # type: ignore[import-not-found]
        except ImportError:
            HighSpeedHandBoard = None

        if HighSpeedHandBoard is not None:
            for p in ordered:
                board = HighSpeedHandBoard(p.device, response_timeout=0.4)
                try:
                    board.open()
                    board.read_version()
                    return p.device
                except Exception:
                    continue
                finally:
                    try:
                        board.close()
                    except Exception:
                        pass

    # Fallback: return top-ranked non-CH340 match if unambiguous
    if ordered[0].vid in _PAXINI_VIDS or len(ordered) == 1:
        return ordered[0].device

    names = ", ".join(f"{p.device} ({p.description})" for p in ordered)
    raise PaxiniSensorError(
        f"Could not find a responding PaXini High-Speed Board among [{names}]. "
        f"Check USB/power and/or set tactile.port explicitly in gripper_v2.yaml."
    )


class PaxiniHighSpeedSensor:
    """Dual CP-L5325-Omega tactile sensor driver backed by `paxini-sdk`."""

    def __init__(
        self,
        port: str = "auto",
        left_channel: str | int | None = None,
        right_channel: str | int | None = None,
        poll_hz: float = 100.0,
        exclude_ports: set[str] | None = None,
    ) -> None:
        self.port = port
        self.left_channel: str | int | None = left_channel
        self.right_channel: str | int | None = right_channel
        self.poll_hz = max(1.0, float(poll_hz))
        self._exclude_ports = exclude_ports or set()

        self._board: Any = None
        self._geom: TaxelGeometry | None = load_default_taxel_geometry()
        self._active_channels: list[str | int] = []
        self._tare_left = np.zeros(3, dtype=np.float64)
        self._tare_right = np.zeros(3, dtype=np.float64)
        self._tare_taxels_left: np.ndarray | None = None
        self._tare_taxels_right: np.ndarray | None = None
        self._last_raw_left = np.zeros(3, dtype=np.float64)
        self._last_raw_right = np.zeros(3, dtype=np.float64)
        self._last_raw_taxels_left: np.ndarray | None = None
        self._last_raw_taxels_right: np.ndarray | None = None
        self._latest = TactilePairFrame(
            left=TactileFrame.zero("left"),
            right=TactileFrame.zero("right"),
            timestamp=time.monotonic(),
        )
        self._lock = threading.RLock()
        self._stop_event = threading.Event()
        self._first_frame_event = threading.Event()
        self._thread: threading.Thread | None = None

    @staticmethod
    def _import_sdk_board():
        try:
            from paxini_sdk import HighSpeedHandBoard  # type: ignore[import-not-found]
            return HighSpeedHandBoard
        except ImportError as exc:
            raise PaxiniSensorError(
                "paxini-sdk is not installed. Install it with: pip install paxini-sdk"
            ) from exc

    def connect(self, require_binding: bool = True) -> None:
        HighSpeedHandBoard = self._import_sdk_board()
        resolved = (
            discover_paxini_port(exclude_ports=self._exclude_ports)
            if self.port == "auto"
            else self.port
        )
        self._board = HighSpeedHandBoard(resolved)
        if hasattr(self._board, "open"):
            self._board.open()
        elif hasattr(self._board, "connect"):
            self._board.connect()
        self.port = resolved

        self._active_channels = self.detect_active_channels()
        if require_binding:
            self._validate_or_resolve_binding()
            self._start_polling()

    def close(self) -> None:
        self._stop_event.set()
        if self._thread is not None and self._thread.is_alive():
            self._thread.join(timeout=1.0)
        self._thread = None
        if self._board is not None:
            try:
                if hasattr(self._board, "close"):
                    self._board.close()
            finally:
                self._board = None

    def detect_active_channels(self) -> list[str | int]:
        """Inspect the 5-port High-Speed Board and return all currently connected module names."""
        if self._board is None:
            raise PaxiniSensorError("PaXini High-Speed Board is not connected.")

        if hasattr(self._board, "read_active_modules"):
            from paxini_sdk import registers  # type: ignore[import-not-found]

            indices = self._board.read_active_modules()
            return [registers.MODULE_NAMES[i] for i in indices]

        raw = self.read_raw_channels()
        return list(raw.keys())

    def _validate_or_resolve_binding(self) -> None:
        active = self._active_channels
        if len(active) < 2:
            raise SensorPortMismatchError(
                f"Expected 2 CP-L5325-Omega sensors on PaXini High-Speed Board, "
                f"but detected {len(active)} active channel(s): {active}. Check cables."
            )
        if self.left_channel is None or self.right_channel is None:
            raise SensorPortMismatchError(
                f"Detected active channels {active}, but left/right mapping is not configured yet. "
                f"Run `paxini-gripper bind-sensors` to tap-to-bind Left & Right pads."
            )
        if self.left_channel not in active or self.right_channel not in active:
            raise SensorPortMismatchError(
                f"Configured channels (left={self.left_channel}, right={self.right_channel}) "
                f"do not match currently connected board channels {active}. "
                f"Run `paxini-gripper bind-sensors` to update the mapping."
            )
        if self.left_channel == self.right_channel:
            raise SensorPortMismatchError("left_channel and right_channel cannot be identical.")

    def bind_channels(self, left: str | int, right: str | int) -> None:
        if left == right:
            raise ValueError("left and right channels must be distinct.")
        with self._lock:
            self.left_channel = left
            self.right_channel = right
            self._tare_left[:] = 0.0
            self._tare_right[:] = 0.0
        if self._board is not None and (self._thread is None or not self._thread.is_alive()):
            self._start_polling()

    def read_raw_channels(self) -> dict[str | int, TactileFrame]:
        """One-shot read of resultant forces across all active modules on the High-Speed Board.

        PaXini GEN3 reports applied shear (+Fx, +Fy) alongside positive compression (+Fz).
        We convert to a physically consistent 3D reaction force (pad -> object): (-Fx, -Fy, +Fz)
        so all three force components and computed torques (r x F) obey one Newton-3rd-Law frame.
        """
        if self._board is None:
            raise PaxiniSensorError("PaXini High-Speed Board is not connected.")

        now = time.monotonic()
        resultants = self._board.read_resultant_forces_newtons()
        out: dict[str | int, TactileFrame] = {}
        for ch, force in resultants.items():
            fx, fy, fz = -float(force[0]), -float(force[1]), float(force[2])
            out[ch] = TactileFrame(
                channel=ch,
                resultant_force_n=(fx, fy, fz),
                taxels_n=np.zeros((0, 3), dtype=np.float32),
                timestamp=now,
            )
        return out

    def _start_polling(self) -> None:
        self._stop_event.clear()
        self._first_frame_event.clear()
        self._thread = threading.Thread(target=self._poll_loop, name="paxini-tactile-stream", daemon=True)
        self._thread.start()

    def _poll_loop(self) -> None:
        """Background high-speed auto-push streaming loop (resultant + distributed taxels)."""
        if self._board is None:
            return
        try:
            for frame in self._board.stream_auto_push(per_frame_timeout=0.5):
                if self._stop_event.is_set():
                    break
                now = time.monotonic()
                resultants = frame.resultant_forces_newtons
                distributed = frame.distributed_forces_newtons
                raw: dict[str | int, TactileFrame] = {}
                for ch, force in resultants.items():
                    # Convert PaXini raw (applied Fx/Fy, compression +Fz) -> consistent reaction (-Fx, -Fy, +Fz)
                    fx, fy, fz = -float(force[0]), -float(force[1]), float(force[2])
                    pts = distributed.get(ch)
                    if pts:
                        taxels = np.asarray(pts, dtype=np.float32).reshape(-1, 3)
                        taxels[:, 0] = -taxels[:, 0]
                        taxels[:, 1] = -taxels[:, 1]
                    else:
                        taxels = np.zeros((0, 3), dtype=np.float32)
                    raw[ch] = TactileFrame(
                        channel=ch,
                        resultant_force_n=(fx, fy, fz),
                        taxels_n=taxels,
                        timestamp=now,
                    )
                self._update_from_raw(raw)
        except Exception:
            # Clean exit if port closed or device unplugged
            pass

    def _update_from_raw(self, raw: dict[str | int, TactileFrame]) -> None:
        if self.left_channel not in raw or self.right_channel not in raw:
            return
        lf = raw[self.left_channel]
        rf = raw[self.right_channel]

        with self._lock:
            l_vec = lf.resultant_force_n
            r_vec = rf.resultant_force_n
            self._last_raw_left = np.array(l_vec, dtype=np.float64)
            self._last_raw_right = np.array(r_vec, dtype=np.float64)
            if lf.taxels_n.size > 0:
                self._last_raw_taxels_left = lf.taxels_n.copy()
            if rf.taxels_n.size > 0:
                self._last_raw_taxels_right = rf.taxels_n.copy()

            l_tax = lf.taxels_n
            if self._tare_taxels_left is not None and l_tax.shape == self._tare_taxels_left.shape:
                l_tax = (l_tax - self._tare_taxels_left).astype(np.float32)
            r_tax = rf.taxels_n
            if self._tare_taxels_right is not None and r_tax.shape == self._tare_taxels_right.shape:
                r_tax = (r_tax - self._tare_taxels_right).astype(np.float32)

            l_torque, l_cop, l_act = (0.0, 0.0, 0.0), None, 0
            r_torque, r_cop, r_act = (0.0, 0.0, 0.0), None, 0
            if self._geom is not None:
                if l_tax.shape == (self._geom.num_taxels, 3):
                    wl = self._geom.compute_wrench(l_tax)
                    l_torque, l_cop, l_act = wl.torque_nm, wl.cop_m, wl.active_taxels
                if r_tax.shape == (self._geom.num_taxels, 3):
                    wr = self._geom.compute_wrench(r_tax)
                    r_torque, r_cop, r_act = wr.torque_nm, wr.cop_m, wr.active_taxels

            l_zeroed = (
                l_vec[0] - float(self._tare_left[0]),
                l_vec[1] - float(self._tare_left[1]),
                l_vec[2] - float(self._tare_left[2]),
            )
            r_zeroed = (
                r_vec[0] - float(self._tare_right[0]),
                r_vec[1] - float(self._tare_right[1]),
                r_vec[2] - float(self._tare_right[2]),
            )
            now = max(lf.timestamp, rf.timestamp)
            self._latest = TactilePairFrame(
                left=TactileFrame(
                    channel=lf.channel,
                    resultant_force_n=l_zeroed,
                    taxels_n=l_tax,
                    timestamp=lf.timestamp,
                    torque_nm=l_torque,
                    cop_m=l_cop,
                    active_taxels=l_act,
                ),
                right=TactileFrame(
                    channel=rf.channel,
                    resultant_force_n=r_zeroed,
                    taxels_n=r_tax,
                    timestamp=rf.timestamp,
                    torque_nm=r_torque,
                    cop_m=r_cop,
                    active_taxels=r_act,
                ),
                timestamp=now,
            )
            self._first_frame_event.set()

    def hardware_calibrate(self) -> None:
        """Trigger PaXini High-Speed Board hardware calibration (same as PXSR Calibrate).

        IMPORTANT: Both sensor pads must be completely still with NO external force applied.
        Stops auto-push streaming briefly if active, sends the official board calibration
        command, resets software tare offsets, and resumes streaming if it was active.
        """
        if self._board is None:
            raise PaxiniSensorError("PaXini High-Speed Board is not connected.")

        was_streaming = self._thread is not None and self._thread.is_alive()
        if was_streaming:
            self._stop_event.set()
            if self._thread is not None:
                self._thread.join(timeout=1.5)
            self._thread = None

        try:
            self._board.calibrate()
            with self._lock:
                self._tare_left[:] = 0.0
                self._tare_right[:] = 0.0
                self._tare_taxels_left = None
                self._tare_taxels_right = None
        finally:
            if was_streaming:
                self._start_polling()

    def tare(self, samples: int = 10, timeout_s: float = 2.0) -> None:
        """Capture software baseline zero offset (resultant + 239 taxels) without altering board calibration.

        Waits for the first live auto-push frame if streaming has just started.
        """
        streaming = self._thread is not None and self._thread.is_alive()
        if streaming:
            self._first_frame_event.wait(timeout=timeout_s)

        l_acc = np.zeros(3, dtype=np.float64)
        r_acc = np.zeros(3, dtype=np.float64)
        l_tax_acc: np.ndarray | None = None
        r_tax_acc: np.ndarray | None = None
        tax_count_l = 0
        tax_count_r = 0
        count = 0
        for _ in range(max(1, samples)):
            if streaming:
                if not self._first_frame_event.is_set():
                    break
                with self._lock:
                    l_acc += self._last_raw_left
                    r_acc += self._last_raw_right
                    if self._last_raw_taxels_left is not None:
                        tl = self._last_raw_taxels_left.astype(np.float64)
                        l_tax_acc = tl if l_tax_acc is None else l_tax_acc + tl
                        tax_count_l += 1
                    if self._last_raw_taxels_right is not None:
                        tr = self._last_raw_taxels_right.astype(np.float64)
                        r_tax_acc = tr if r_tax_acc is None else r_tax_acc + tr
                        tax_count_r += 1
                count += 1
            else:
                raw = self.read_raw_channels()
                if self.left_channel in raw and self.right_channel in raw:
                    l_acc += np.array(raw[self.left_channel].resultant_force_n, dtype=np.float64)
                    r_acc += np.array(raw[self.right_channel].resultant_force_n, dtype=np.float64)
                    count += 1
            time.sleep(0.015)

        if count > 0:
            with self._lock:
                self._tare_left = l_acc / count
                self._tare_right = r_acc / count
                if l_tax_acc is not None and tax_count_l > 0:
                    self._tare_taxels_left = (l_tax_acc / tax_count_l).astype(np.float32)
                if r_tax_acc is not None and tax_count_r > 0:
                    self._tare_taxels_right = (r_tax_acc / tax_count_r).astype(np.float32)

    def get_latest(self) -> TactilePairFrame:
        with self._lock:
            return self._latest

    @property
    def has_received_frame(self) -> bool:
        return self._first_frame_event.is_set()


def interactive_bind_channels(
    sensor: TactileSensorProtocol,
    force_threshold_n: float = 0.35,
    timeout_s: float = 15.0,
    prompt_fn: Callable[[str], None] = print,
) -> tuple[str | int, str | int]:
    """3-second touch-to-bind helper for mapping any 2 of the 5 board ports to Left & Right.

    Watches force changes across active channels and assigns whichever channel spikes
    when the user taps the LEFT sensor pad (+X claw).
    """
    active = sensor.detect_active_channels()
    if len(active) < 2:
        raise SensorPortMismatchError(
            f"Need at least 2 connected sensors to bind, found: {active}."
        )

    # Record baseline before prompt
    baseline_raw = sensor.read_raw_channels()
    baselines = {
        ch: np.array(frame.resultant_force_n, dtype=np.float64)
        for ch, frame in baseline_raw.items()
    }

    prompt_fn(f"Detected active board channels: {active}")
    prompt_fn("Lightly tap the LEFT sensor pad (+X claw, looking from flange to tips)...")

    deadline = time.monotonic() + timeout_s
    left_ch: str | int | None = None
    while time.monotonic() < deadline:
        snap = sensor.read_raw_channels()
        best_ch = None
        best_delta = 0.0
        for ch in active:
            if ch not in snap:
                continue
            vec = np.array(snap[ch].resultant_force_n, dtype=np.float64)
            base = baselines.get(ch, np.zeros(3))
            delta = float(np.linalg.norm(vec - base))
            if delta > best_delta:
                best_delta = delta
                best_ch = ch
        if best_ch is not None and best_delta >= force_threshold_n:
            left_ch = best_ch
            break
        time.sleep(0.02)

    if left_ch is None:
        raise PaxiniSensorError(
            f"Timed out after {timeout_s:.1f}s waiting for a tap (> {force_threshold_n} N) on LEFT pad."
        )

    remaining = [ch for ch in active if ch != left_ch]
    if len(remaining) == 1:
        right_ch = remaining[0]
        prompt_fn(f"Bound LEFT={left_ch}, RIGHT={right_ch} (inferred from remaining active port).")
    else:
        prompt_fn(f"LEFT bound to {left_ch}. Now lightly tap the RIGHT sensor pad (-X claw)...")
        right_ch = None
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            snap = sensor.read_raw_channels()
            for ch in remaining:
                if ch not in snap:
                    continue
                vec = np.array(snap[ch].resultant_force_n, dtype=np.float64)
                base = baselines.get(ch, np.zeros(3))
                if float(np.linalg.norm(vec - base)) >= force_threshold_n:
                    right_ch = ch
                    break
            if right_ch is not None:
                break
            time.sleep(0.02)
        if right_ch is None:
            raise PaxiniSensorError("Timed out waiting for a tap on RIGHT pad.")
        prompt_fn(f"Bound LEFT={left_ch}, RIGHT={right_ch}.")

    sensor.bind_channels(left_ch, right_ch)
    return left_ch, right_ch


class MockPaxiniSensor:
    """Simulated dual CP-L5325-Omega sensor with virtual object contact for testing & twin demos."""

    def __init__(
        self,
        left_channel: str | int = "port_1",
        right_channel: str | int = "port_2",
        virtual_object_width_mm: float | None = 45.0,
        contact_stiffness_n_per_mm: float = 0.8,
        width_provider: Callable[[], float] | None = None,
    ) -> None:
        self.left_channel: str | int | None = left_channel
        self.right_channel: str | int | None = right_channel
        self.virtual_object_width_mm = virtual_object_width_mm
        self.contact_stiffness_n_per_mm = contact_stiffness_n_per_mm
        self._width_provider = width_provider
        self._injected_left: tuple[float, float, float] | None = None
        self._injected_right: tuple[float, float, float] | None = None
        self._tare_left = np.zeros(3, dtype=np.float64)
        self._tare_right = np.zeros(3, dtype=np.float64)
        self._last_raw_left = np.zeros(3, dtype=np.float64)
        self._last_raw_right = np.zeros(3, dtype=np.float64)
        self._connected = False
        self._stale_override: bool = False

    @property
    def has_received_frame(self) -> bool:
        return self._connected and not self._stale_override

    def set_stale(self, stale: bool) -> None:
        """Test helper to simulate a frozen/disconnected tactile sensor stream."""
        self._stale_override = stale

    def set_width_provider(self, fn: Callable[[], float]) -> None:
        self._width_provider = fn

    def inject_forces(
        self,
        left_n: tuple[float, float, float] | None = None,
        right_n: tuple[float, float, float] | None = None,
    ) -> None:
        self._injected_left = left_n
        self._injected_right = right_n

    def connect(self) -> None:
        self._connected = True

    def close(self) -> None:
        self._connected = False

    def detect_active_channels(self) -> list[str | int]:
        return [self.left_channel or "port_1", self.right_channel or "port_2"]

    def bind_channels(self, left: str | int, right: str | int) -> None:
        self.left_channel = left
        self.right_channel = right

    def _compute_forces(self) -> tuple[tuple[float, float, float], tuple[float, float, float]]:
        if self._injected_left is not None or self._injected_right is not None:
            lf = self._injected_left or (0.0, 0.0, 0.0)
            rf = self._injected_right or (0.0, 0.0, 0.0)
            return lf, rf

        fz = 0.0
        if self.virtual_object_width_mm is not None and self._width_provider is not None:
            width = self._width_provider()
            penetration = max(0.0, self.virtual_object_width_mm - width)
            fz = penetration * self.contact_stiffness_n_per_mm
        return (0.0, 0.0, fz), (0.0, 0.0, fz)

    def read_raw_channels(self) -> dict[str | int, TactileFrame]:
        now = time.monotonic()
        lf, rf = self._compute_forces()
        l_ch = self.left_channel or "port_1"
        r_ch = self.right_channel or "port_2"
        geom = load_default_taxel_geometry()
        n_tax = geom.num_taxels if geom is not None else 239
        taxels_l = np.zeros((n_tax, 3), dtype=np.float32)
        taxels_r = np.zeros((n_tax, 3), dtype=np.float32)
        # Distribute mock contact load across a central patch of taxels
        patch = slice(max(0, n_tax // 2 - 12), min(n_tax, n_tax // 2 + 12))
        patch_len = max(1, len(taxels_l[patch]))
        if lf[2] > 0 or abs(lf[0]) > 0 or abs(lf[1]) > 0:
            taxels_l[patch, 0] = lf[0] / patch_len
            taxels_l[patch, 1] = lf[1] / patch_len
            taxels_l[patch, 2] = lf[2] / patch_len
        if rf[2] > 0 or abs(rf[0]) > 0 or abs(rf[1]) > 0:
            taxels_r[patch, 0] = rf[0] / patch_len
            taxels_r[patch, 1] = rf[1] / patch_len
            taxels_r[patch, 2] = rf[2] / patch_len

        wl = geom.compute_wrench(taxels_l) if geom is not None else None
        wr = geom.compute_wrench(taxels_r) if geom is not None else None
        return {
            l_ch: TactileFrame(
                channel=l_ch,
                resultant_force_n=lf,
                taxels_n=taxels_l,
                timestamp=now,
                torque_nm=wl.torque_nm if wl else (0.0, 0.0, 0.0),
                cop_m=wl.cop_m if wl else None,
                active_taxels=wl.active_taxels if wl else 0,
            ),
            r_ch: TactileFrame(
                channel=r_ch,
                resultant_force_n=rf,
                taxels_n=taxels_r,
                timestamp=now,
                torque_nm=wr.torque_nm if wr else (0.0, 0.0, 0.0),
                cop_m=wr.cop_m if wr else None,
                active_taxels=wr.active_taxels if wr else 0,
            ),
        }

    def tare(self, samples: int = 5) -> None:
        lf, rf = self._compute_forces()
        self._tare_left = np.array(lf, dtype=np.float64)
        self._tare_right = np.array(rf, dtype=np.float64)

    def get_latest(self) -> TactilePairFrame:
        raw = self.read_raw_channels()
        l_ch = self.left_channel or "port_1"
        r_ch = self.right_channel or "port_2"
        lf = raw[l_ch]
        rf = raw[r_ch]
        l_vec = tuple(float(lf.resultant_force_n[i] - self._tare_left[i]) for i in range(3))
        r_vec = tuple(float(rf.resultant_force_n[i] - self._tare_right[i]) for i in range(3))
        ts = 0.0 if self._stale_override else lf.timestamp
        return TactilePairFrame(
            left=TactileFrame(
                l_ch,
                l_vec,
                lf.taxels_n,
                ts,
                torque_nm=lf.torque_nm,
                cop_m=lf.cop_m,
                active_taxels=lf.active_taxels,
            ),
            right=TactileFrame(
                r_ch,
                r_vec,
                rf.taxels_n,
                ts,
                torque_nm=rf.torque_nm,
                cop_m=rf.cop_m,
                active_taxels=rf.active_taxels,
            ),
            timestamp=ts,
        )
