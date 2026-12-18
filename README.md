# URML-Arm-Guard // UR5e 6-DOF Industrial Digital Twin

![URML-Arm-Guard 6-DOF Digital Twin](demo_clean.png)


A real-time **6-DOF collaborative robotic arm safety supervisor** built with Python, FastAPI, and Three.js—implementing **ISO/TS 15066 Speed & Separation Monitoring (SSM)**, **4-link 3D capsule distance checks**, **Yoshikawa manipulability singularity guarding**, and **fail-safe fault injection**.

## Key Engineering Features
* **True 6-DOF Articulated Cobot (`J1`–`J6`):** Live UR5e-proportioned manipulator mounted on an industrial workbench with anodized tube links, rotary joint drums, animated parallel gripper jaws, and a tool-flange status halo.
* **4-Link 3D Capsule Distance:** Computes exact point-to-segment distance from the human operator to `UPPER_ARM`, `FOREARM`, `WRIST`, and `TOOL_TCP`.
* **Dynamic ISO/TS 15066 Protective Separation ($S_p(t)$):** Red/yellow safety floor rings dynamically expand with operator walking speed (`v_h = 0.0` → `Sp = 0.372 m`, `v_h = 1.6 m/s` → `Sp = 0.964 m`).
* **Smooth Proportional Velocity Scaling (`URML_SSM_RAMP`):** Ramps joint speed scaling smoothly inside the warning zone and latches `0%` (`URML_ESTOP_HOLD`) on red-zone breach.
* **Yoshikawa Manipulability Guard (`SINGULARITY_GUARD`):** Monitors normalized manipulability to catch elbow and wrist singularities and clamps speed to `25%`.
* **Fault Injection (`SENSOR_DROPOUT_HOLD`):** Simulates LiDAR/camera stream loss and triggers an immediate fail-safe `0%` hold.

## Quick Start

```bash
python3 -m venv --system-site-packages venv
./venv/bin/pip install fastapi uvicorn
./venv/bin/python dashboard.py
# Open http://localhost:8003
```
