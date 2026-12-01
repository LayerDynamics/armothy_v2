# Armothy Real Firmware + Physics Simulator (`Control/sim`)

Runs the **exact C++17 firmware core** (`Control/esp32/include/armothy_core.hpp`) compiled natively with `clang++`/`g++`, coupled to a 2-DOF rigid-body physics plant (MuJoCo or built-in Lagrangian dynamics) behind a **real POSIX serial PTY** (`/dev/ttysXXX` on macOS, `/dev/pts/X` on Linux).

## How It Works
1. `Control/esp32/include/armothy_core.hpp` is compiled verbatim into both the ESP32 PlatformIO binary (`Control/esp32/src/main.cpp`) and `Control/sim/libarmothy_fw.dylib` (`Control/sim/armothy_sim_bridge.cpp`).
2. `run_sil.py` opens a real POSIX PTY and steps the C++ firmware + physics plant at 1 kHz:
   - Every C++ `STEP`/`DIR` pulse drives the simulated J1 (`6:1`) and J2 (`16:1`, gravity-loaded) actuators.
   - Physical joint angles generate real 96-slot Gray-code A/B optical encoder edges and mechanical home-switch signals fed directly back into the C++ firmware.
   - Dropping `EN_GRAVITY` causes J2 to physically fall under gravity; `FAULT_HOLD` keeps `EN_GRAVITY` energized so J2 holds its pose.

## Run Interactive Simulator

```bash
# Uses MuJoCo automatically if installed, otherwise built-in 2-DOF rigid-body physics
python3 Control/sim/run_sil.py

# With live 3D MuJoCo viewer (after `pip install mujoco pyserial`)
python3 Control/sim/run_sil.py --physics mujoco --viewer
```

Then connect the unmodified Pi 5 CLI or ROS 2 bridge to the printed `/dev/ttysXXX` path:

```bash
python3 Control/firmware/commission.py --port /dev/ttysXXX home ALL
python3 Control/firmware/commission.py --port /dev/ttysXXX sync-move 45 30
```

## Run Automated End-to-End Verification

```bash
python3 -m unittest discover -s Control/sim -p "test_*.py" -v
```
