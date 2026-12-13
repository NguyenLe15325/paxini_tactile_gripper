# AGENTS.md — PaXini Tactile Gripper (v2.0.0) Integration Context

This repository contains the mechanical CAD (`v2.0.0`), safe servo EEPROM configs, digital twin models (URDF/Xacro + MuJoCo MJCF), and cross-platform Python control library for a **3-DOF parallel tactile gripper** designed to mount onto the **reBot Arm B601 RS** (`2-M7-STATOR` flange) or any generic robot arm.

## Hardware Summary
- **Parallel jaw actuator**: 1× Feetech **STS3250** (12 V, ID `1`) driving opposing racks via an `m=1.25, 20T` spur pinion (`25.0 mm` pitch diameter) on a `200 mm` MGN12C rail (`0.0–103.05 mm` opening, `open_is_higher_tick: false`).
- **Finger rotation (in-hand 1-DOF roll)**: 2× Feetech **STS3215** (12 V, **ID `2` = Left `+X`**, **ID `3` = Right `-X`**), `±90°` (`0°` = sensor pads straight/parallel).
- **Servo bus**: **FE-URT-1** USB-to-TTL (`1,000,000` baud), auto-discovered by USB-UART VID (`CH340`/`CP210x`/`FTDI`).
- **Tactile sensors**: 2× **PaXini PX-6AX GEN3 CP-L5325-Omega** (`53 × 25 mm`, 239 curved-surface 3-axis taxels each) on a 5-port **PaXini High-Speed Communication Board**, auto-discovered by USB CDC VID (`0x28E9` GigaDevice / `0x0483` STM32) + `read_version()` handshake.

## Integration Entry Points (Use These — Do Not Re-Implement Drivers)

### 1. Install Into Another Workspace's Python Environment
```bash
pip install -e "<path-to-this-repo>/software[all]"
```
*(Editable install `-e` is recommended so `software/config/` and `software/description/` stay linked cleanly.)*

### 2. Python / LeRobot / Generic Arm Control
- **Controller**: `from paxini_gripper import GripperController`
- **Arm adapter**: `from paxini_gripper.adapters import GenericArmGripperAdapter`
  - Observation dict (`ee.get_observation()`): `joint_names`, `joint_positions` (`[slide_m, slide_m, left_rad, right_rad]`), `width_mm`, `width_norm`, `left_finger_rad`, `right_finger_rad`, `left_force_base_n`, `right_force_base_n`, `left_torque_base_nm`, `right_torque_base_nm`, `tcp_wrench_6d`, `left_cop_m`, `right_cop_m`, `left_normal_force_n`, `right_normal_force_n`, `left_taxels_n` `(239, 3)`, `right_taxels_n` `(239, 3)`.
  - Actions: `ee.send_action(width_norm=..., left_finger_rad=..., right_finger_rad=...)`, `ee.grasp(target_force_n=2.0)`, `ee.release()`.
- **Canonical example**: `software/examples/arm_integration_example.py`.
- **Programmatic asset paths**:
  ```python
  from paxini_gripper import DEFAULT_CONFIG_PATH, URDF_PATH, URDF_XACRO_PATH, MJCF_PATH, MJCF_SCENE_PATH
  ```

### 3. URDF / Xacro (ROS 2 / MoveIt / RViz)
- Macro file: `software/description/urdf/paxini_gripper_v2.urdf.xacro`
- Mount onto `reBot B601 RS` (`gripper_end`) or any arm flange:
  ```xml
  <xacro:include filename="<path>/software/description/urdf/paxini_gripper_v2.urdf.xacro"/>
  <xacro:paxini_gripper parent="gripper_end" prefix="">
    <origin xyz="0 0 0" rpy="0 0 0"/>
  </xacro:paxini_gripper>
  ```
- Optional ROS 2 node (`paxini-gripper ros2 --hz 50`): publishes `/joint_states` (`sensor_msgs/JointState`), `/gripper/tactile/left` & `/gripper/tactile/right` (`geometry_msgs/WrenchStamped`, full 6-DOF force + torque); subscribes to `/gripper/cmd_width_mm` and `/gripper/cmd_fingers_deg`.

### 4. MuJoCo MJCF & Digital Twin
- Attachable model: `software/description/mjcf/paxini_gripper_v2.xml` (5 real v2.0.0 STL meshes with separated visual `contype="0"` and primitive box collision geoms, mimic equality constraint on `right_slider_joint`, sites `gripper_tcp`, `left_tactile_site`, `right_tactile_site`).
- Standalone scene: `software/description/mjcf/scene.xml`.
- Live viewer + Control GUI: `paxini-gripper gui` (or `paxini-gripper twin`).

## Coordinate Frame & Force Invariants (Do Not Flip)
- **Base frame (`gripper_base_link`)**: Origin at center of bottom face of `2-M7-STATOR`. Viewed from flange forward toward fingertips with `reBot B601 RS` wrist camera on top: **`+Z` = forward**, **`+Y` = up**, **`+X` = Left claw (ID `2`)**, **`-X` = Right claw (ID `3`)**.
- **Joints**:
  - `left_slider_joint` (`+X`) & `right_slider_joint` (`-X`, 1:1 mimic): `[0.0, 0.051525] m` (`0.0` = closed, `0.051525` = `103.05 mm` open).
  - `left_finger_joint` & `right_finger_joint`: `[-pi/2, +pi/2] rad` around **`+X_base`** (`0` = straight along `+Z`; `+90°` tilts fingertips toward `-Y`). Both share `+X_base` so equal positive angles roll a held object in the same physical direction.
  - `gripper_tcp_link`: `(0, 0, 0.15295) m` (between both sensor pad centers on the STS3215 shaft axis).
- **Tactile sensor frames (PXSR-verified at `0°`)**:
  - `+Y_s = +Z_base` (toward tip); `+Z_s` faces **inward** out of each pad (`-X_base` on Left, `+X_base` on Right); `+X_s` by right-hand rule (`-Y_base` on Left, `+Y_base` on Right).
  - **Reaction-force convention (`pad → object`)**: `PaxiniHighSpeedSensor` converts PaXini's raw output (applied shear `+Fx/+Fy`, compression `+Fz`) to `(-Fx_raw, -Fy_raw, +Fz_raw)` across resultant + all 239 taxels so `F`, `τ = r × F` (computed via `software/config/cp_l5325_omega_taxels.npz`), TCP wrench, ROS `WrenchStamped`, and twin arrows obey one Newton's-3rd-Law convention.

## Hard Hardware Safety Rules (Never Violate)
1. **Single-turn encoder safety**: All 3 servos MUST stay strictly inside `[0, 4095]` (`0 < min < max < 4095`, operating mode `0`) without crossing `0/4095`. Never disable `require_non_wrapping_eeprom` or startup position verification.
2. **Never write to servo EEPROM from software**: EEPROM registers `9` & `11` are the read-only hardware hard-stop source of truth (`read_eeprom_limits_on_connect: true` syncs them into memory at connect time).
3. **Never command `speed=0` or `acc=0`**: On Feetech STS servos, `0` means maximum unrestricted speed/acceleration.
4. **Keep `force_guard=True` on closing moves (fail-safe on tactile fault)**: `grasp_until_contact()`, `close_jaws(safe=True)`, and `set_width()` enforce `max_safe_force_n` (`8.0 N`). If tactile frames go stale (`> 0.25 s`) or the sensor disconnects, closing immediately halts and either holds position (`on_tactile_fault: "hold"`, default) or disables torque (`"disable"`) — **do not rely on STS3250 torque/current for force-controlled grasping** (STS3250 `load_pct >= 40%` / `current_ma >= 900 mA` is strictly an emergency hard-jam cutoff). Opening wider is always allowed.
5. **Hardware tactile calibration**: Never call `hardware_calibrate_tactile()` while holding an object or touching the pads — both pads must be completely still with zero external load.

## Offline Testing & Verification
Always verify integration changes offline first using `mock=True` (no hardware needed):
```bash
pytest software/tests -v
python software/examples/arm_integration_example.py --mock
```
