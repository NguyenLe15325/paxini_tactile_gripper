"""Simple Tkinter control GUI synchronized with the live MuJoCo 3D digital twin.

Runs Tkinter on the main thread while MuJoCo's passive viewer runs side-by-side,
giving real-time sliders, safe force-limited grasping, torque toggle, stop button,
calibration controls, and live 6-DOF tactile + servo telemetry.
"""

from __future__ import annotations

import threading
import tkinter as tk
from tkinter import messagebox, ttk

from paxini_gripper.controller import GraspResult, GripperController, GripperState
from paxini_gripper.twin.viewer import GripperDigitalTwin


class GripperControlGUI:
    """Compact control panel paired with a live MuJoCo 3D digital twin viewer."""

    def __init__(
        self,
        controller: GripperController,
        twin: GripperDigitalTwin | None = None,
        *,
        hz: float = 30.0,
    ) -> None:
        self.ctrl = controller
        self.twin = twin
        self.period_ms = max(16, int(round(1000.0 / max(hz, 5.0))))

        self._viewer = None
        self._busy_motion = False
        self._suppress_slider_cb = False
        self._closing = False
        self._cmd_width_mm: float | None = None

        self.root = tk.Tk()
        self.root.title("PaXini Tactile Gripper v2.0.0 — Control & Twin")
        self.root.geometry("460x640")
        self.root.resizable(True, True)
        self.root.protocol("WM_DELETE_WINDOW", self._on_close)

        g_cfg = self.ctrl.cfg.servos.gripper
        lf_cfg = self.ctrl.cfg.servos.left_finger
        rf_cfg = self.ctrl.cfg.servos.right_finger
        c_cfg = self.ctrl.cfg.control

        self.var_width = tk.DoubleVar(value=g_cfg.soft_max_width_mm)
        self.var_left = tk.DoubleVar(value=0.0)
        self.var_right = tk.DoubleVar(value=0.0)
        self.var_sync_roll = tk.BooleanVar(value=True)
        self.var_speed = tk.IntVar(value=self.ctrl.cfg.servos.default_speed_ticks_s)
        self.var_force = tk.DoubleVar(value=c_cfg.grasp_default_target_force_n)

        self._build_ui(
            min_w=g_cfg.soft_min_width_mm,
            max_w=g_cfg.soft_max_width_mm,
            min_l=lf_cfg.soft_min_deg,
            max_l=lf_cfg.soft_max_deg,
            min_r=rf_cfg.soft_min_deg,
            max_r=rf_cfg.soft_max_deg,
            max_f=c_cfg.max_safe_force_n,
        )

    def _build_ui(
        self,
        *,
        min_w: float,
        max_w: float,
        min_l: float,
        max_l: float,
        min_r: float,
        max_r: float,
        max_f: float,
    ) -> None:
        pad = {"padx": 8, "pady": 4}

        # --- Top Bar: Torque Toggle + STOP ---
        top = ttk.Frame(self.root)
        top.pack(fill="x", **pad)

        self.btn_torque = tk.Button(
            top,
            text="Torque: OFF (Move by Hand)",
            command=self._toggle_torque,
            bg="#3b4252",
            fg="white",
            font=("Segoe UI", 10, "bold"),
            relief="raised",
            padx=10,
            pady=6,
        )
        self.btn_torque.pack(side="left", fill="x", expand=True, padx=(0, 6))

        self.btn_stop = tk.Button(
            top,
            text="STOP",
            command=self._on_stop,
            bg="#c0392b",
            fg="white",
            font=("Segoe UI", 10, "bold"),
            relief="raised",
            padx=16,
            pady=6,
        )
        self.btn_stop.pack(side="right")

        # --- Joint Control Sliders ---
        frm_j = ttk.LabelFrame(self.root, text="Joint Control (enable Torque to command)")
        frm_j.pack(fill="x", **pad)

        self.lbl_width_val = self._add_slider(
            frm_j, "Jaw Width (mm)", self.var_width, min_w, max_w, self._on_width_slider, fmt="{:.1f} mm"
        )
        self.lbl_left_val = self._add_slider(
            frm_j, "Left Finger (+X)", self.var_left, min_l, max_l, self._on_left_slider, fmt="{:+.1f}°"
        )
        self.lbl_right_val = self._add_slider(
            frm_j, "Right Finger (-X)", self.var_right, min_r, max_r, self._on_right_slider, fmt="{:+.1f}°"
        )

        row_opts = ttk.Frame(frm_j)
        row_opts.pack(fill="x", padx=8, pady=(2, 4))
        ttk.Checkbutton(
            row_opts,
            text="Sync L/R Finger Roll (in-hand object rotation)",
            variable=self.var_sync_roll,
        ).pack(side="left")

        self.lbl_speed_val = self._add_slider(
            frm_j, "Speed (ticks/s)", self.var_speed, 200, 2600, self._on_speed_slider, fmt="{:.0f}"
        )

        # --- Tactile Grasp & Quick Actions ---
        frm_g = ttk.LabelFrame(self.root, text="Grasp & Quick Actions (Tactile Fail-Safe)")
        frm_g.pack(fill="x", **pad)

        self.lbl_force_val = self._add_slider(
            frm_g,
            f"Target Force (max {max_f:.1f} N)",
            self.var_force,
            0.3,
            max_f,
            self._on_force_slider,
            fmt="{:.2f} N",
        )

        btn_row1 = ttk.Frame(frm_g)
        btn_row1.pack(fill="x", padx=6, pady=4)
        ttk.Button(btn_row1, text="Grasp (Force)", command=self._on_grasp).pack(side="left", expand=True, fill="x", padx=2)
        ttk.Button(btn_row1, text="Safe Close", command=self._on_safe_close).pack(side="left", expand=True, fill="x", padx=2)
        ttk.Button(btn_row1, text="Open", command=self._on_open).pack(side="left", expand=True, fill="x", padx=2)
        ttk.Button(btn_row1, text="Neutral 0°", command=self._on_neutral).pack(side="left", expand=True, fill="x", padx=2)

        btn_row2 = ttk.Frame(frm_g)
        btn_row2.pack(fill="x", padx=6, pady=(0, 6))
        ttk.Button(btn_row2, text="Tare (Soft Zero)", command=self._on_tare).pack(side="left", expand=True, fill="x", padx=2)
        ttk.Button(btn_row2, text="HW Calibrate Pads", command=self._on_hw_calibrate).pack(side="left", expand=True, fill="x", padx=2)

        # --- Live Telemetry & 6-DOF Tactile Status ---
        frm_t = ttk.LabelFrame(self.root, text="Live Telemetry & 6-DOF Tactile Feedback")
        frm_t.pack(fill="both", expand=True, **pad)

        self.lbl_health = tk.Label(
            frm_t,
            text="TACTILE: INITIALIZING",
            bg="#555",
            fg="white",
            font=("Segoe UI", 9, "bold"),
            pady=3,
        )
        self.lbl_health.pack(fill="x", padx=6, pady=(4, 4))

        self.lbl_telem = tk.Label(
            frm_t,
            text="",
            justify="left",
            anchor="nw",
            font=("Consolas", 9),
            padx=6,
            pady=4,
        )
        self.lbl_telem.pack(fill="both", expand=True)

        # --- Status Bar ---
        self.lbl_status = ttk.Label(self.root, text="Ready.", relief="sunken", anchor="w", padding=(6, 3))
        self.lbl_status.pack(fill="x", side="bottom")

        self._refresh_torque_button()

    def _add_slider(self, parent, label: str, var, lo: float, hi: float, cb, fmt: str) -> ttk.Label:
        row = ttk.Frame(parent)
        row.pack(fill="x", padx=8, pady=2)
        ttk.Label(row, text=label, width=22).pack(side="left")
        val_lbl = ttk.Label(row, text=fmt.format(var.get()), width=10, anchor="e")
        val_lbl.pack(side="right")
        scale = ttk.Scale(row, from_=lo, to=hi, variable=var, command=cb)
        scale.pack(side="left", fill="x", expand=True, padx=4)
        return val_lbl

    def _set_status(self, msg: str) -> None:
        if not self._closing:
            self.lbl_status.config(text=msg)

    def _refresh_torque_button(self) -> None:
        if self.ctrl.torque_enabled:
            self.btn_torque.config(text="Torque: ON (Motor Control)", bg="#27ae60")
        else:
            self.btn_torque.config(text="Torque: OFF (Move by Hand)", bg="#3b4252")

    def _ensure_torque_on(self) -> None:
        if not self.ctrl.torque_enabled:
            self.ctrl.set_torque(True)
            self._refresh_torque_button()

    def _toggle_torque(self) -> None:
        if self._busy_motion:
            self.ctrl.stop_motion()
        new_state = not self.ctrl.torque_enabled
        try:
            self.ctrl.set_torque(new_state)
            self._refresh_torque_button()
            self._set_status(f"Torque {'ENABLED' if new_state else 'DISABLED (free to move by hand)'}.")
        except Exception as exc:
            self._set_status(f"Torque toggle failed: {exc}")

    def _on_stop(self) -> None:
        self.ctrl.stop_motion()
        self._set_status("STOP triggered — motion cancelled, holding position.")

    def _on_width_slider(self, _val: str) -> None:
        w = self.var_width.get()
        self.lbl_width_val.config(text=f"{w:.1f} mm")
        if self._suppress_slider_cb or self._busy_motion or not self.ctrl.torque_enabled:
            return
        try:
            self._cmd_width_mm = w
            self.ctrl.set_width(w, speed=int(self.var_speed.get()), force_guard=True)
        except Exception as exc:
            self._set_status(f"Width command error: {exc}")

    def _on_left_slider(self, _val: str) -> None:
        ang = self.var_left.get()
        self.lbl_left_val.config(text=f"{ang:+.1f}°")
        if self._suppress_slider_cb or self._busy_motion or not self.ctrl.torque_enabled:
            return
        if self.var_sync_roll.get():
            self._suppress_slider_cb = True
            self.var_right.set(ang)
            self.lbl_right_val.config(text=f"{ang:+.1f}°")
            self._suppress_slider_cb = False
        try:
            self.ctrl.set_finger_angles(ang, self.var_right.get(), speed=int(self.var_speed.get()))
        except Exception as exc:
            self._set_status(f"Finger command error: {exc}")

    def _on_right_slider(self, _val: str) -> None:
        ang = self.var_right.get()
        self.lbl_right_val.config(text=f"{ang:+.1f}°")
        if self._suppress_slider_cb or self._busy_motion or not self.ctrl.torque_enabled:
            return
        if self.var_sync_roll.get():
            self._suppress_slider_cb = True
            self.var_left.set(ang)
            self.lbl_left_val.config(text=f"{ang:+.1f}°")
            self._suppress_slider_cb = False
        try:
            self.ctrl.set_finger_angles(self.var_left.get(), ang, speed=int(self.var_speed.get()))
        except Exception as exc:
            self._set_status(f"Finger command error: {exc}")

    def _on_speed_slider(self, _val: str) -> None:
        self.lbl_speed_val.config(text=f"{int(self.var_speed.get())}")

    def _on_force_slider(self, _val: str) -> None:
        self.lbl_force_val.config(text=f"{self.var_force.get():.2f} N")

    def _on_open(self) -> None:
        if self._busy_motion:
            self.ctrl.stop_motion()
        self._ensure_torque_on()
        spd = int(self.var_speed.get())
        self.ctrl.open(speed=spd)
        self._sync_sliders_to(width_mm=self.ctrl.cfg.servos.gripper.soft_max_width_mm)
        self._set_status("Opening jaws...")

    def _on_neutral(self) -> None:
        if self._busy_motion:
            return
        self._ensure_torque_on()
        self.ctrl.set_finger_angles(0.0, 0.0, speed=int(self.var_speed.get()))
        self._sync_sliders_to(left_deg=0.0, right_deg=0.0)
        self._set_status("Fingers -> 0.0° neutral.")

    def _run_async_grasp(self, label: str, target_force_n: float) -> None:
        if self._busy_motion:
            self._set_status("A grasp/close is already running (press STOP to cancel).")
            return
        self._ensure_torque_on()
        self._busy_motion = True
        self._set_status(f"{label} (target <= {target_force_n:.2f} N)...")
        spd = max(300, int(self.var_speed.get()) // 2)

        def worker() -> None:
            try:
                res: GraspResult = self.ctrl.grasp_until_contact(
                    target_force_n=target_force_n,
                    speed=spd,
                )
                fault = " [TACTILE FAULT]" if res.tactile_fault else ""
                msg = (
                    f"{label}: {res.reason}{fault} | w={res.final_width_mm:.1f} mm | "
                    f"FL={res.left_normal_force_n:.2f} N, FR={res.right_normal_force_n:.2f} N | "
                    f"load={res.servo_load_pct:.0f}%"
                )
            except Exception as exc:
                msg = f"{label} error: {exc}"
            finally:
                self._busy_motion = False
            if not self._closing:
                self.root.after(0, lambda: (self._refresh_torque_button(), self._set_status(msg)))

        threading.Thread(target=worker, name="gui-grasp-worker", daemon=True).start()

    def _on_grasp(self) -> None:
        self._run_async_grasp("Grasp", float(self.var_force.get()))

    def _on_safe_close(self) -> None:
        self._run_async_grasp("Safe Close", float(self.ctrl.cfg.control.max_safe_force_n))

    def _on_tare(self) -> None:
        if self._busy_motion:
            return
        self._set_status("Taring software tactile baseline (hands off pads)...")

        def worker() -> None:
            try:
                self.ctrl.tare_tactile(samples=10)
                msg = "Software tactile baseline tared."
            except Exception as exc:
                msg = f"Tare failed: {exc}"
            if not self._closing:
                self.root.after(0, lambda: self._set_status(msg))

        threading.Thread(target=worker, daemon=True).start()

    def _on_hw_calibrate(self) -> None:
        if self._busy_motion:
            return
        ok = messagebox.askokcancel(
            "Hardware Zero Calibration",
            "Make sure BOTH tactile sensor pads are completely still with NO external force.\n\n"
            "Proceed with PaXini High-Speed Board hardware calibration?",
        )
        if not ok:
            return
        self._set_status("Running hardware zero calibration on PaXini board...")

        def worker() -> None:
            try:
                self.ctrl.hardware_calibrate_tactile()
                msg = "Hardware tactile calibration complete."
            except Exception as exc:
                msg = f"Hardware calibration failed: {exc}"
            if not self._closing:
                self.root.after(0, lambda: self._set_status(msg))

        threading.Thread(target=worker, daemon=True).start()

    def _sync_sliders_to(
        self,
        *,
        width_mm: float | None = None,
        left_deg: float | None = None,
        right_deg: float | None = None,
    ) -> None:
        self._suppress_slider_cb = True
        try:
            if width_mm is not None:
                self.var_width.set(width_mm)
                self.lbl_width_val.config(text=f"{width_mm:.1f} mm")
            if left_deg is not None:
                self.var_left.set(left_deg)
                self.lbl_left_val.config(text=f"{left_deg:+.1f}°")
            if right_deg is not None:
                self.var_right.set(right_deg)
                self.lbl_right_val.config(text=f"{right_deg:+.1f}°")
        finally:
            self._suppress_slider_cb = False

    def _update_tick(self) -> None:
        if self._closing:
            return
        if self._viewer is not None and not self._viewer.is_running():
            self._on_close()
            return

        try:
            st: GripperState = self.ctrl.get_state()

            # Sync MuJoCo 3D twin
            if self.twin is not None and self._viewer is not None:
                with self._viewer.lock():
                    self.twin.apply_state(st)
                    self.twin._draw_force_arrows(self._viewer, st)
                self._viewer.sync()

            # Continuous fail-safe force & tactile-health guard while closing with Jaw Width slider
            if (
                self.ctrl.torque_enabled
                and not self._busy_motion
                and self._cmd_width_mm is not None
                and self._cmd_width_mm < st.width_mm - 0.5
            ):
                c_cfg = self.ctrl.cfg.control
                if self.ctrl.sensor is not None and not st.tactile_healthy:
                    self._cmd_width_mm = st.width_mm
                    reason = self.ctrl._apply_tactile_fault_action(
                        st.width_mm, speed=int(self.var_speed.get()), acc=self.ctrl.cfg.servos.default_acc
                    )
                    self._refresh_torque_button()
                    self._sync_sliders_to(width_mm=st.width_mm)
                    self._set_status(f"TACTILE FAULT ({reason}): halted jaw at {st.width_mm:.1f} mm")
                else:
                    max_f = max(st.tactile.left.normal_force_n, st.tactile.right.normal_force_n)
                    over_tactile = st.tactile_healthy and max_f >= c_cfg.max_safe_force_n
                    over_jam = (
                        abs(st.gripper_servo.load_pct) >= c_cfg.grasp_stall_load_pct
                        or st.gripper_servo.current_ma >= c_cfg.grasp_stall_current_ma
                    )
                    if over_tactile or over_jam:
                        self._cmd_width_mm = st.width_mm
                        self.ctrl.set_width(st.width_mm, speed=int(self.var_speed.get()), force_guard=False)
                        self._sync_sliders_to(width_mm=st.width_mm)
                        reason = (
                            f"F={max_f:.2f} N >= {c_cfg.max_safe_force_n:.1f} N"
                            if over_tactile
                            else f"emergency jam: load={st.gripper_servo.load_pct:.0f}% / I={st.gripper_servo.current_ma:.0f} mA"
                        )
                        self._set_status(f"SAFE FORCE GUARD: stopped jaw at {st.width_mm:.1f} mm ({reason})")

            # Keep sliders mirrored to real hardware while Torque is OFF or during grasp
            if not self.ctrl.torque_enabled or self._busy_motion:
                self._sync_sliders_to(
                    width_mm=st.width_mm,
                    left_deg=st.left_finger_deg,
                    right_deg=st.right_finger_deg,
                )

            # Update health badge
            if st.tactile_healthy:
                self.lbl_health.config(
                    text=f"TACTILE: OK  (active taxels L={st.tactile.left.active_taxels}, R={st.tactile.right.active_taxels})",
                    bg="#27ae60",
                )
            else:
                mode_lbl = "TORQUE OFF" if self.ctrl.cfg.control.on_tactile_fault == "disable" else "HOLD POSITION"
                self.lbl_health.config(
                    text=f"TACTILE: DISCONNECTED / STALE — FAIL-SAFE ({mode_lbl})",
                    bg="#c0392b",
                )

            tl = st.tactile.left
            tr = st.tactile.right
            gs = st.gripper_servo
            cop_l = f"({tl.cop_m[0]*1e3:+5.1f},{tl.cop_m[1]*1e3:+5.1f})mm" if tl.cop_m else "   none     "
            cop_r = f"({tr.cop_m[0]*1e3:+5.1f},{tr.cop_m[1]*1e3:+5.1f})mm" if tr.cop_m else "   none     "

            text = (
                f"Joints : w={st.width_mm:6.2f} mm | L={st.left_finger_deg:+6.1f}° | R={st.right_finger_deg:+6.1f}°\n"
                f"STS3250: load={gs.load_pct:+5.1f}% | I={gs.current_ma:5.0f} mA | "
                f"V={gs.voltage_v:4.1f}V | T={gs.temperature_c:2d}°C\n"
                f"-----------------------------------------------------\n"
                f"LEFT  F: ({tl.fx:+6.2f}, {tl.fy:+6.2f}, {tl.fz:+6.2f}) N\n"
                f"LEFT  T: ({tl.tx*1e3:+6.1f}, {tl.ty*1e3:+6.1f}, {tl.tz*1e3:+6.1f}) mN·m  CoP={cop_l}\n"
                f"RIGHT F: ({tr.fx:+6.2f}, {tr.fy:+6.2f}, {tr.fz:+6.2f}) N\n"
                f"RIGHT T: ({tr.tx*1e3:+6.1f}, {tr.ty*1e3:+6.1f}, {tr.tz*1e3:+6.1f}) mN·m  CoP={cop_r}\n"
                f"-----------------------------------------------------\n"
                f"TCP   F: ({st.tcp_force_base_n[0]:+6.2f}, {st.tcp_force_base_n[1]:+6.2f}, {st.tcp_force_base_n[2]:+6.2f}) N\n"
                f"TCP   T: ({st.tcp_torque_base_nm[0]*1e3:+6.1f}, {st.tcp_torque_base_nm[1]*1e3:+6.1f}, {st.tcp_torque_base_nm[2]*1e3:+6.1f}) mN·m"
            )
            self.lbl_telem.config(text=text)
        except Exception as exc:
            self._set_status(f"Read error: {exc}")

        if not self._closing:
            self.root.after(self.period_ms, self._update_tick)

    def _on_close(self) -> None:
        if self._closing:
            return
        self._closing = True
        self.ctrl.stop_motion()
        if self._viewer is not None:
            try:
                self._viewer.close()
            except Exception:
                pass
            self._viewer = None
        try:
            self.root.quit()
            self.root.destroy()
        except Exception:
            pass

    def run(self) -> None:
        """Start the MuJoCo passive viewer (if provided) and enter the Tkinter main loop."""
        if self.twin is not None:
            import mujoco.viewer

            self._viewer = mujoco.viewer.launch_passive(self.twin.model, self.twin.data)

        try:
            self.root.after(self.period_ms, self._update_tick)
            self.root.mainloop()
        finally:
            self._on_close()
