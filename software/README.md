# paxini-tactile-gripper (Python Control & Digital Twin)

Minimal cross-platform Python control library, Tkinter Control GUI, CLI, URDF/Xacro, and MuJoCo 3D digital twin for the **PaXini Tactile Gripper v2.0.0**.

## Key Features
- **Zero-config USB auto-discovery**: Automatically detects FE-URT-1 (`CH340`/`CP210x`/`FTDI`) and the PaXini High-Speed Communication Board (`GD32`/`STM32` CDC + live version handshake).
- **Live EEPROM safety & sync**: Reads Feetech EEPROM min/max limits and present positions before enabling torque; blocks torque-on if any servo violates single-turn `[0, 4095]` bounds.
- **6-DOF tactile wrench & 239-point CoP**: Uses [config/cp_l5325_omega_taxels.npz](config/cp_l5325_omega_taxels.npz) to compute per-pad `(Fx, Fy, Fz, Tx, Ty, Tz)`, 3D Center of Pressure, and combined gripper TCP wrench in a consistent reaction-force frame.
- **Tactile fail-safe grasp protection**: Enforces `max_safe_force_n` (`8.0 N`) on grasps and jaw-width closing; if tactile frames go stale (`> 0.25 s`) or disconnect, immediately stops closing and holds position (`on_tactile_fault: "hold"`) or disables torque (`"disable"`), with STS3250 load/current strictly as an emergency hard-jam cutoff.
- **Live 3D digital twin & Control GUI**: MuJoCo passive viewer with real v2.0.0 STL meshes, 239-taxel contact heatmap, and CoP-anchored 3D force arrows paired with a Tkinter control panel (`paxini-gripper gui`).

## Development & Tests

```bash
pip install -e ".[dev]"
pytest tests -v
```

See the top-level [README.md](../README.md) for full coordinate conventions, safety warnings, CLI reference, and robot-arm / ROS 2 integration examples.
