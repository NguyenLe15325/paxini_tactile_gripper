# PaXini Tactile Gripper (v2.0.0)

A compact 3-DOF parallel tactile gripper giving any generic robot arm (natively compatible with the **reBot Arm B601 RS**) dual **6-DOF Force/Torque & 239-point distributed tactile sensing** plus independent `±160°` HW (`±158°` SW) in-hand finger rotation for dexterous object manipulation without moving the entire arm.

## Hardware Architecture

| Subsystem | Component | Notes |
|---|---|---|
| **Gripping Actuator** | 1× Feetech **STS3250** (12 V, ID `1`) | Drives two opposing racks via `m = 1.25, 20T` spur pinion (`25.0 mm` pitch dia) on a `200 mm` MGN12C linear rail (`0–103.05 mm` opening) |
| **Finger Rotation** | 2× Feetech **STS3215** (12 V, ID `2` Left / ID `3` Right) | `±160°` HW / `±158°` SW rotation per finger (`0°` = sensor pad straight/parallel) |
| **Servo Bus** | **FE-URT-1** USB-to-TTL board | `1,000,000` baud, 12 V power via internal DC022B jack, auto-detected via USB-UART VID (`CH340`/`CP210x`/`FTDI`) |
| **Tactile Sensors** | 2× **PaXini PX-6AX GEN3 CP-L5325-Omega** (`53 × 25 mm`, 239 taxels each) | Connected via **PaXini High-Speed Communication Board** (5-port USB CDC, auto-detected via GigaDevice/STM32 VID + handshake) |
| **Arm Flange** | `2-M7-STATOR` mount | Drop-in compatible with `reBot B601 RS` (`gripper_end`), generic URDF/Xacro & MJCF mount for any arm |

See [mechanical/v2/README.md](mechanical/v2/README.md) for CAD & v2.0.0 dimensions and [hardware/README.md](hardware/README.md) for safe Feetech EEPROM configuration files.

---

## Coordinate Frames & Force Conventions

### Gripper Base Frame (`gripper_base_link`)
Viewed **from the bottom of the `2-M7-STATOR` mounting flange looking forward toward the fingertips**, with the wrist camera mount on **top**:

- **`+Z`**: Forward (mounting flange → fingertips, approach axis)
- **`+Y`**: Up (wrist camera mount side on `reBot B601 RS`)
- **`+X`**: **Left claw** (`STS3215` **ID `2`**) — right-hand rule (`+X × +Y = +Z`)
- **`-X`**: **Right claw** (`STS3215` **ID `3`**)
- **Finger angle `0°`**: Sensor pads straight along `+Z`; **`+θ`** rotates both fingers around `+X` (tilting fingertips toward `-Y`; servo mounting polarity is normalized in [software/config/gripper_v2.yaml](software/config/gripper_v2.yaml)).
- **TCP (`gripper_tcp_link`)**: `(0, 0, 152.95 mm)` — centered between both sensor pad surfaces along the STS3215 rotation shaft axis.

### Tactile Sensor Frames & 6-DOF Wrench
Verified against PaXini PXSR at `0°` neutral:
- **Both sensors**: `+Y_sensor` aligns with `+Z_base` (toward fingertip); `+Z_sensor` faces **inward** out of each pad toward the opposite claw (`-X_base` on Left, `+X_base` on Right); `+X_sensor` follows the right-hand rule (`-Y_base` on Left, `+Y_base` on Right).
- **Consistent 3D Reaction Force (`pad → object`)**: PaXini raw readings (applied shear `+Fx/+Fy` + compression `+Fz`) are normalized to `(-Fx_raw, -Fy_raw, +Fz_raw)` across both resultant forces and all 239 distributed taxels so `F`, `τ = r × F`, TCP wrench, ROS `WrenchStamped`, and 3D arrows all obey one Newton's-3rd-Law convention (pressing into a pad pushes arrows outward into the gap; dragging toward `+Z` tilts the reaction arrow back toward `-Z`).
- **6-DOF Force/Torque & CoP**: Uses the extracted 239-point curved pad geometry & surface-normal rotations ([software/config/cp_l5325_omega_taxels.npz](software/config/cp_l5325_omega_taxels.npz)) to compute per-pad `(Fx, Fy, Fz [N], Tx, Ty, Tz [N·m])` around the STS3215 shaft center (`Tz` = in-hand twisting torque), live **3D Center of Pressure (`cop_m`)**, and combined **6-DOF gripper TCP wrench**.

---

## Safety Architecture

### 1. Critical Hardware Notice: Single-Turn Encoder Wrap-Around

> **WARNING — Read Before Powering On Servos:**
> Feetech STS3250 and STS3215 servos use a 12-bit **single-turn** absolute magnetic encoder (`0–4095` ticks = `0–360°`).
>
> 1. **Mechanical travel MUST lie strictly inside `[0, 4095]` without crossing the `0 / 4095` wrap boundary** (center neutral near tick `2048`):
>    - **STS3250 gripper (`103.05 mm` stroke on `m=1.25, 20T` pinion)**: `~236.2° ≈ 2687 ticks` → roughly `[704, 3391]` (`~62°` margin on each side from `0/4095`).
>    - **STS3215 fingers (`±160°`)**: `320° ≈ 3640 ticks` → roughly `[228, 3868]` (`~20°` margin on each side from `0/4095`).
> 2. **Why this matters**: If a servo rotates past `0` (including when pushed by hand while **powered off**), on the next power cycle the encoder always initializes its position in **loop 0** (`[0, 4095]`), losing any multi-turn count. Subsequent position commands can drive the servo straight through mechanical hard stops.
> 3. **Startup Verification & Live EEPROM Sync**: With `read_eeprom_limits_on_connect: true` in [software/config/gripper_v2.yaml](software/config/gripper_v2.yaml), `GripperController` reads live EEPROM registers `9` & `11` and present positions **before enabling torque**, refuses torque-on if limits wrap or any servo boots out-of-range, and enforces software soft margins (`soft_margin_ticks`) + non-zero `speed` and `acc`. *(YAML `min_tick`/`max_tick` are only fallbacks for `--mock` mode; `neutral_tick: null` auto-centers at `(eeprom_min + eeprom_max) / 2`.)*
> 4. **Unique Servo IDs**: Ensure all 3 servos on FE-URT-1 have distinct IDs (**ID `1`** = STS3250, **ID `2`** = Left STS3215, **ID `3`** = Right STS3215).

### 2. 3-Layer Tactile Fail-Safe Grasp Architecture

| Layer | Mechanism | Behavior |
|---|---|---|
| **1. Tactile force limit** | `target_force_n` clamped `<= max_safe_force_n` (`18.0 N`) | Stops & holds on contact in `grasp_until_contact()`, `close_jaws(safe=True)`, guarded `set_width()` closing moves, and the GUI Jaw Width slider (reopening is always allowed). |
| **2. Tactile fault fail-safe** | Detects disconnected / stale frames (`> 0.25 s`) or `NaN` | Immediately halts closing and either **holds current position** (`on_tactile_fault: "hold"`, default) or **disables torque** (`"disable"`) — never blindly squeezes using servo torque. |
| **3. Emergency jam + EEPROM guard** | STS3250 `load_pct >= 40%` / `current_ma >= 900 mA` + [hardware/README.md](hardware/README.md) (`*_safe.xdat`) | Emergency stop for off-pad mechanical jams plus hardware hard limits, `60%` torque cap, `50% / 1 s` overload timer, and thermal/voltage cutoffs. |

---

## Software Quickstart

### 1. Install into a virtual environment (Windows / Linux)

```bash
python -m venv software/.venv
# Windows PowerShell:
software\.venv\Scripts\Activate.ps1
# Linux / macOS:
# source software/.venv/bin/activate

pip install -e "software[all]"
```

Optional extras: `[twin]` (MuJoCo 3D viewer), `[paxini]` (`paxini-sdk`), `[dev]` (all + `pytest`).

### 2. Try offline (no hardware required)

```bash
# Control GUI + live 3D MuJoCo digital twin against a 45 mm virtual object
paxini-gripper gui --mock

# Animated 3D digital twin showcase
paxini-gripper twin --mock --demo

# Test tactile grasp-until-contact in mock mode
paxini-gripper grasp --mock --force 2.0 --mock-object-width 45
```

### 3. Hardware setup & daily operation

COM ports default to `auto` in [software/config/gripper_v2.yaml](software/config/gripper_v2.yaml) — no manual port configuration needed.

```bash
# 1. Read-only check: ping all 3 servos on FE-URT-1 and verify single-turn EEPROM limits
paxini-gripper inspect-eeprom

# 2. Plug-and-play 5-port board binding: auto-detect active ports & tap LEFT pad once
paxini-gripper bind-sensors

# 3. Hardware zero calibration (keep BOTH sensor pads completely untouched!)
paxini-gripper calibrate-sensors

# 4. Launch interactive Control GUI + live 3D MuJoCo Digital Twin
#    - Starts with torque OFF (move by hand safely); toggle Torque ON inside GUI to command
#    - Includes Jaw Width (force-guarded), L/R Fingers + Sync Roll, Grasp/Safe Close/Open/STOP,
#      Tare/HW Calibrate, live 239-point contact heatmap + CoP arrows, and 6-DOF + servo telemetry
paxini-gripper gui
```

### 4. CLI Command Reference

| Command | Purpose |
|---|---|
| `paxini-gripper gui` | Interactive Tkinter Control GUI + live MuJoCo 3D digital twin (`--mock`, `--no-twin`, `--no-tactile`, `--torque`) |
| `paxini-gripper twin` | Live MuJoCo 3D digital twin mirroring hardware (`torque OFF` by default; add `--gui`, `--torque`, or `--mock --demo`) |
| `paxini-gripper inspect-eeprom` | Read-only ping & EEPROM single-turn safety check for all 3 servos |
| `paxini-gripper bind-sensors` | Auto-detect 2 active channels on the 5-port PaXini board via single tap on LEFT pad |
| `paxini-gripper calibrate-sensors` | Send official PaXini hardware zero calibration (keep pads untouched) |
| `paxini-gripper torque on\|off` | Enable or release torque on all 3 servos |
| `paxini-gripper move --width W --left L --right R` | Command jaw width (`mm`, force-guarded when closing) and/or finger angles (`deg`) |
| `paxini-gripper grasp --force F` | Close smoothly until tactile contact reaches `F` N (fail-safe hold/disable on sensor disconnect) |
| `paxini-gripper stream --hz 20` | Print live joint positions + 6-DOF force (`N`) & torque (`mN·m`) stream (`torque OFF` by default) |
| `paxini-gripper ros2 --hz 50` | Launch optional ROS 2 bridge node (`/joint_states` + 6-DOF `WrenchStamped`) |

---

## Robot Arm Integration

### Generic Python / `reBot B601 RS` (LeRobot, custom controllers)

```python
from paxini_gripper import GripperController
from paxini_gripper.adapters import GenericArmGripperAdapter

with GripperController(mock=False) as ctrl:
    ee = GenericArmGripperAdapter(ctrl)
    obs = ee.get_observation()  # joint_positions, width_mm, 6-DOF pad & TCP wrenches, CoP, 239x3 taxels
    ee.send_action(width_norm=0.5, left_finger_rad=0.3, right_finger_rad=0.3)
    res = ee.grasp(target_force_n=2.0)  # fail-safe hold/disable if tactile disconnects or goes stale
```

### URDF / Xacro (ROS 2 / MoveIt / RViz)

Attach to `reBot B601 RS` (`gripper_end`) or any generic manipulator flange:

```xml
<xacro:include filename="software/description/urdf/paxini_gripper_v2.urdf.xacro"/>
<xacro:paxini_gripper parent="gripper_end" prefix="">
  <origin xyz="0 0 0" rpy="0 0 0"/>
</xacro:paxini_gripper>
```

The optional ROS 2 node (`paxini-gripper ros2`) publishes `/joint_states` (`sensor_msgs/JointState`) and full 6-DOF `/gripper/tactile/left` & `/gripper/tactile/right` (`geometry_msgs/WrenchStamped`, including both `force` and `torque`), and subscribes to `/gripper/cmd_width_mm` and `/gripper/cmd_fingers_deg`.

### MuJoCo MJCF

Include [software/description/mjcf/paxini_gripper_v2.xml](software/description/mjcf/paxini_gripper_v2.xml) directly into any arm scene, or launch [software/description/mjcf/scene.xml](software/description/mjcf/scene.xml) standalone.

---

## Repository Structure

```text
paxini_tactile_gripper/
├── mechanical/v2/            # SolidWorks CAD (v2.0.0), STEP models, dimension drawings
├── hardware/                 # Safe Feetech STS3215 / STS3250 EEPROM .xdat files & guide
└── software/
    ├── config/               # gripper_v2.yaml & cp_l5325_omega_taxels.npz (239-point curved pad geometry)
    ├── description/          # Exported v2.0.0 STL meshes, URDF/Xacro, and MuJoCo MJCF models
    ├── examples/             # arm_integration_example.py (canonical generic arm integration script)
    ├── src/paxini_gripper/
    │   ├── config.py         # Typed YAML loader + single-turn safety validation
    │   ├── kinematics.py     # Rack-and-pinion, ±160° finger & verified PXSR 3D frame transforms
    │   ├── tactile_geometry.py # 239-taxel curved-surface 6-DOF wrench & CoP computation
    │   ├── drivers/          # Native FE-URT-1 Feetech STS bus & PaXini High-Speed Board drivers
    │   ├── controller.py     # Unified GripperController with tactile fail-safe hold/disable
    │   ├── twin/             # Live MuJoCo 3D digital twin viewer & Tkinter Control GUI
    │   ├── adapters/         # Generic Python arm adapter & optional ROS 2 bridge node
    │   └── cli.py            # `paxini-gripper` CLI entry point
    └── tests/                # Unit, 6-DOF wrench, fail-safe & MuJoCo geometry tests
```
