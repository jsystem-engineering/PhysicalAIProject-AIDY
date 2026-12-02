# Physical AI Project – AIDY

A physical-AI system on Raspberry Pi: a **6-DOF robot arm** mounted on a **4-mechanum-wheel mobile car**, driven by vision (YOLO), LiDAR ranging, inverse kinematics, and an LLM that turns natural-language commands into pick-up actions.

## Overview

The system runs on two Raspberry Pis:

| Device | Role |
|--------|------|
| **LLM Pi** | Voice/LLM command handling, camera + YOLO detection, LiDAR distance, vehicle control (`llm_pi/`, `robot_pi/remote_demo/`) |
| **Robot Pi** (`192.168.0.60`) | Arm server (IK + servo control), car motor server, demo API (`robot_pi/`) |

Flow: *command → detect object (YOLO) → drive toward it (LiDAR) → solve IK → move arm → grip.*

```
 LLM Pi                                   Robot Pi
 ┌──────────────────────┐   HTTP :5002   ┌──────────────────────────┐
 │ mic / text command   │ ─────────────► │ robot_pi_api.py (demo)   │
 │ llm_bridge (parse)   │                │   └─► testik.py :5000    │
 │ YOLOv8 + camera      │   TCP  :5001   │       (IK, servo, grip)  │
 │ VL53L1X distance     │ ─────────────► │ car_server.py (motors)   │
 └──────────────────────┘                └──────────────────────────┘
```

### Network ports

| Port | Service | File |
|------|---------|------|
| 5000 | Arm server (Flask) | `robot_pi/testik.py` |
| 5001 | Car motor server (TCP, `CAR_PORT` env) | `robot_pi/car_server.py` |
| 5002 | Remote demo API (Flask) | `robot_pi/remote_demo/robot_pi_api.py` |

## Features

- 6-DOF arm control via PCA9685 servo driver, with speed ramping
- Measured-kinematics inverse/forward solver (`kinematics.py`) with reachability check and home fallback
- Gripper control by angle/force
- 4-wheel car motor control (GPIO PWM) with watchdog and LiDAR node
- YOLOv8 (`yolov8n.pt` / `yolov8s.pt`) object detection and pixel-error based alignment
- Node-RED integration and PyBullet simulation (URDF: `my_6dof_robot.urdf`)
- Web UIs: 3D arm viewer (`three-ui/`, Three.js + URDF loader) and simple control page (`robot-ui/`)
- Remote pickup demo with dry-run simulation and emergency stop

## Repository layout

```
llm_pi/                LLM Pi code: voice input (mic), LLM bridge, YOLO camera,
                       LiDAR, find_car / find_object, robot_server client
robot_pi/              Robot Pi code
  testik.py            Arm server (Flask, port 5000): IK, motion, gripper
  kinematics.py        Arm kinematics (FK/IK)
  ik_servo_controller.py  IK -> servo pipeline
  gripper_servo.py     Gripper control
  car_server.py        Car motor server
  car_node_lidar.py    Car + LiDAR node
  servo/               Servo drivers and test scripts
  remote_demo/         Remote pickup demo (LLM Pi client + Robot Pi API)
  three-ui/            3D web viewer (Vite + Three.js)
  robot-ui/            Simple web UI
  my_6dof_robot.urdf   Robot model
  config.py            PCA9685 address, servo count, PWM range, server port
```

## Hardware

- 2 × Raspberry Pi (Robot Pi, LLM Pi)
- 6 × servos on a PCA9685 (I²C `0x40`, PWM 500–2500 µs), one used as gripper
- 4-wheel car with H-bridge motor drivers
- VL53L1X time-of-flight distance sensor (I²C)
- Pi Camera (Picamera2) and USB wide camera

## Getting started

### Environment variables (LLM Pi)

The LLM scripts read the API key from the environment. Do **not** commit it; keep it in a local `.env` that is listed in `.gitignore`.

```bash
export SCHOOL_LLM_API_KEY=...   # school_llm_test.py
export KEY=...                  # find_car.py, llm_camera2.py
```

### Robot Pi
```bash
cd robot_pi
pip install -r requirements.txt
python3 testik.py                 # arm server, port 5000
cd remote_demo && ./setup_venv.sh robot
./run_robot_api.sh                # demo API, port 5002
```

### LLM Pi
```bash
cd robot_pi/remote_demo
./setup_venv.sh llm
./remote_demo_venv/bin/python test_hardware.py   # connection check, no motion
./run_demo.sh --dry-run                          # simulation first
./run_demo.sh                                    # real run
```

Hardware checks can be run one at a time from `robot_pi/remote_demo/`: `test_lidar.py`, `test_camera_yolo.py`, `test_motors.py` (`--calibrate` measures speed), `test_arm.py`.

Before a real run, calibrate `LIDAR_TO_FRONT_EDGE_MM`, `FORWARD_SPEED_MM_S` and the arm offsets (`ARM_*`) in `remote_demo/config.py` and `SENSOR_TO_AXIS_X_MM` / `_Y_MM` in `testik.py`, then set `ARM_CALIBRATED = True` (the real arm is refused until then). `ARM_SPEED_DEG_S` must match the value in `testik.py`. See [`robot_pi/remote_demo/README.md`](robot_pi/remote_demo/README.md) for the full test sequence.

### 3D UI
```bash
cd robot_pi/three-ui && npm install && npm run dev
```

## Safety

- `Ctrl-C` on the demo is an emergency stop.
- Always run `--dry-run` first and keep the arm area clear.
- The car server has a watchdog that stops the motors if commands stop arriving.
- Start `testik.py` before `run_robot_api.sh`.

## Status

Work in progress – calibration values and the LLM Pi setup are still being tuned.
