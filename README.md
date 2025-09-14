# Skydio X2 — MuJoCo Flight Simulator

A physics-based drone simulator built on [MuJoCo](https://mujoco.org/), featuring the Skydio X2 quadrotor. Includes a modular PID flight controller, real-time keyboard flight controls, and a clean architecture ready for reinforcement learning integration.

![Python](https://img.shields.io/badge/python-3.10+-blue) ![MuJoCo](https://img.shields.io/badge/MuJoCo-3.x-green) ![License](https://img.shields.io/badge/license-MIT-lightgrey)

---

## Demo

<p align="center">
  <img src="assets/screenshot_1.png" width="32%" alt="Hover"/>
  <img src="assets/screenshot_2.png" width="32%" alt="Flight"/>
  <img src="assets/screenshot_3.png" width="32%" alt="Maneuver"/>
</p>

---

## Features

- **Realistic physics** — full 6-DOF rigid body simulation via MuJoCo with correct motor positions and yaw torque from the Skydio X2 actuator model
- **Modular PID flight controller** — separate, independently tunable loops for altitude, roll, pitch, and yaw with anti-windup and derivative filtering
- **Motor mixer** — X-configuration mixing derived from physical motor positions in the model
- **Clean state estimator** — single source of truth for drone state with quaternion-to-Euler conversion and body rate sensing
- **Keyboard flight** — intuitive manual flight controls with altitude hold
- **Obstacle course** — slalom poles, hurdles, window gap, tunnel, and finish pad in `scene.xml`

---

## Project Structure

```
skydio_x2/
│
├── main.py                         # Entry point — manual flight demo
├── scene.xml                       # Obstacle course world
├── x2.xml                          # Skydio X2 drone model
├── assets/                         # Mesh and texture files
│
├── controller/
│   ├── pid.py                      # Generic PID with anti-windup + derivative filter
│   ├── state.py                    # State estimator (quat → euler, DroneState dataclass)
│   ├── height.py                   # Altitude hold controller
│   ├── attitude.py                 # Roll / pitch / yaw attitude controller
│   ├── mixer.py                    # Motor mixing for X-quad layout
│   └── flight_controller.py        # Top-level controller combining all sub-controllers
│
├── input/
│   └── keyboard_handler.py         # Non-blocking pynput listener with command properties
│
└── simulation/
    └── sim.py                      # MuJoCo model + viewer + real-time loop
```

---

## Installation

```bash
pip install mujoco scipy pynput
```

---

## Usage

### Manual flight
```bash
python main.py
```

| Key | Action |
|---|---|
| `↑` / `↓` | Pitch forward / back |
| `←` / `→` | Roll left / right |
| `Numpad 4` / `6` | Yaw left / right |
| `Numpad 8` / `2` | Increase / decrease altitude target |
| `SPACE` | Emergency stop (resets all commands) |
| `ESC` | Exit simulation |

---

## Architecture

The controller is split into independent, reusable layers:

```
KeyboardHandler
      │
      ▼
FlightController          ← setpoints: altitude_target, roll, pitch, yaw_rate
   ├── HeightController   ← PID on Z pos/vel → thrust_base
   ├── AttitudeController ← PID on angle/rate → roll/pitch/yaw commands
   └── Mixer              ← distributes thrust + torques to 4 motors
           │
           ▼
      data.ctrl[0..3]     → MuJoCo physics
```

### PID (`controller/pid.py`)
Generic PID with:
- **Anti-windup** — integral clamped to configurable limits
- **Derivative override** — accepts measured body rates instead of finite-differencing error, eliminating derivative kick on setpoint changes
- **Low-pass derivative filter** — configurable alpha smooths noisy rate signals

### State estimator (`controller/state.py`)
Single conversion point for MuJoCo's `[w,x,y,z]` quaternion → SciPy `[x,y,z,w]` → ZYX Euler angles. Returns a typed `DroneState` dataclass used by all controllers. Supports optional gyroscope-based body rates.

### Motor mixer (`controller/mixer.py`)
Derived from physical motor positions in `x2.xml`:

```
        FRONT (+X)
   [2] FL    FR [3]
   [0] RR    RL [1]

   ctrl[0]  rear-right   CW    gear_yaw = -0.0201
   ctrl[1]  rear-left    CCW   gear_yaw = +0.0201
   ctrl[2]  front-left   CW    gear_yaw = -0.0201
   ctrl[3]  front-right  CCW   gear_yaw = +0.0201
```

---

## Tuning

All gains live at the top of their respective controller files and can be overridden at construction in `main.py`:

```python
fc = FlightController(sim.dt, hover_thrust_per_motor, motor_limits=(0.0, 13.0))
fc.height_ctrl   = HeightController(hover_thrust_per_motor, sim.dt, kp=..., ki=..., kd=...)
fc.attitude_ctrl = AttitudeController(sim.dt, kp_angle=..., kd_rate=...)
```

---

## Roadmap

- [ ] Reinforcement learning environment (`gymnasium` wrapper around `Simulation`)
- [ ] PPO / SAC policy training for autonomous flight
- [ ] First-person camera mode
- [ ] Lap timer and collision detection
- [ ] Wind disturbance modelling
- [ ] Waypoint-following / autopilot mode

---

## License

MIT
