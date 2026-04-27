# Robotics — Mecanum Wheel Rover

Autonomous mecanum-wheel rover built on a **Raspberry Pi 5**. Supports omnidirectional movement, AI-based obstacle detection via 4 IMX500 cameras, ultrasonic proximity sensing, Flask REST API control, and automated path scheduling via cron.

---

## Hardware

| Component | Details |
|-----------|---------|
| **SBC** | Raspberry Pi 5 |
| **Motor Controller** | SparkMAX (PWM via pigpio) |
| **Drive** | 4-wheel mecanum (FL, FR, RL, RR — pins 13, 12, 18, 19) |
| **Cameras** | 4× IMX500 AI Camera (via Arducam 4-Camera Multiplexer HAT) |
| **Distance Sensor** | HC-SR04 Ultrasonic (TRIG GPIO14, ECHO GPIO15) |
| **IMU** | NavX (for heading/rotation feedback) |
| **Communication** | Flask REST API over local network |

---

## Software Architecture

```
robot_controller_spark_max_2.3.py   ← Core motor controller library
keydrive.py                          ← Interactive CLI for manual control
robot_manager.py                     ← HTTP command sender (see keydrive.py notes)
DistanceSensor_TCP.py                ← TCP-based ultrasonic distance sensor module
```

### Key Features

- **4-camera AI obstacle detection** — SSD MobileNetV2 FPN-Lite 320×320, threshold 0.55 confidence
- **Omnidirectional movement** — forward, backward, left, right, diagonal strafing
- **Rotation control** — precise angle-based rotation (-180° to +180°) using encoder feedback
- **PID controller** — smooth motor speed regulation
- **Flask REST API** — remote command endpoint (`/mc_demo`, `/move`, `/rotate`, etc.)
- **Cron-based path automation** — scheduled autonomous patrol routes
- **pigpio threading** — non-blocking PWM for all 4 drive motors

---

## Camera Configuration

```python
CAMERA_POSITIONS = {0: "front", 1: "right", 2: "rear", 3: "left"}
DETECTION_THRESHOLD    = 0.55   # minimum confidence for obstacle detection
CAMERA_OBSTACLE_AREA   = 0.04   # bbox > 4% of frame = obstacle present
CAMERA_ALIGN_TOLERANCE = 0.10   # ±10% center = target aligned
CAMERA_APPROACH_TARGET = 0.12   # bbox ~12% = arrived at checkpoint
```

---

## Manual Control (keydrive.py)

```
1 → Demo run (automated sequence)
8 → Move forward  (enter distance in cm, default 30.48)
2 → Move backward
4 → Move left
6 → Move right
7 → Rotate left   (enter angle, default -85.5°)
9 → Rotate right  (enter angle, default +85.5°)
5 → Open robot manager
0 → Exit
```

---

## Automated Path Scheduling (Cron)

Routes are defined as sequences of movement commands and scheduled using cron:

```bash
# Example: run patrol route every hour
0 * * * * python3 /home/pi/robot_controller_spark_max_2.3.py --route patrol

# Run demo at startup
@reboot python3 /home/pi/robot_controller_spark_max_2.3.py --mode server
```

---

## Setup

```bash
# Install dependencies
sudo apt install pigpiod
pip3 install flask pigpio RPi.GPIO picamera2 numpy pandas smbus

# Start pigpio daemon
sudo pigpiod

# Launch the REST API server
python3 robot_controller_spark_max_2.3.py

# Manual control
python3 keydrive.py
```

---

## Dependencies

```
pigpio       — hardware PWM motor control
flask        — REST API server
RPi.GPIO     — GPIO sensor control
picamera2    — IMX500 AI camera interface
numpy/pandas — sensor data processing
smbus        — I2C communication (NavX IMU)
```

---

## Project Gallery

| | |
|--|--|
| ![Rover heatmap coverage](heatmap.png) | Autonomous coverage map from patrol run |
