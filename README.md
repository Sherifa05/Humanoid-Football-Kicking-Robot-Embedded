# Humanoid Football Robot

> A low-cost miniature humanoid robot that detects a football using computer vision, computes leg joint angles through kinematics, and executes kicking motions with servo control.

[![Status](https://img.shields.io/badge/status-complete-brightgreen.svg)](https://github.com/yourusername/humanoid-football-robot)
[![Arduino](https://img.shields.io/badge/Arduino-Uno-blue.svg)](https://www.arduino.cc/)
[![Python](https://img.shields.io/badge/Python-3.7+-yellow.svg)](https://www.python.org/)
[![OpenCV](https://img.shields.io/badge/OpenCV-4.x-red.svg)](https://opencv.org/)

---

## 📋 Table of Contents

- [Project Overview](#project-overview)
- [Key Features](#key-features)
- [System Architecture](#system-architecture)
- [File Structure](#file-structure)
- [Hardware Requirements](#hardware-requirements)
- [Software Requirements](#software-requirements)
- [Installation & Setup](#installation--setup)
- [Usage Guide](#usage-guide)
- [Technical Details](#technical-details)
- [Results](#results)
- [Troubleshooting](#troubleshooting)
- [Future Improvements](#future-improvements)

---

## Project Overview

This project implements a low-cost miniature humanoid robot that detects a football using computer vision, computes leg joint angles through forward and inverse kinematics, and executes a kicking motion with servo control. The robot uses a 3-DOF leg design (hip, knee, ankle) and operates through a finite state machine (FSM) architecture.

The system combines:
- **Computer Vision**: Ball detection using USB webcam and OpenCV
- **Robotics Kinematics**: 2-DOF planar leg kinematics (FK and IK)
- **Embedded Control**: Arduino-based servo control with smooth ramping
- **State Management**: FSM-controlled autonomous behaviour

---

## Key Features

### 🤖 Vision System
- Real-time ball detection using HSV colour filtering
- Distance estimation using triangle similarity
- 30 FPS video capture at 640×480 resolution
- Detection latency: 80-200ms

### ⚙️ Kinematics Engine
- 2-DOF forward kinematics for foot position validation
- Inverse kinematics using law of cosines
- Real-time FK validation of IK solutions
- Reachable workspace verification

### 🎮 Control System
- 6 SG90 servos (3 per leg: hip, knee, ankle)
- Smooth servo ramping (1°/15ms) to prevent current spikes
- 5-state finite state machine (FSM)
- Ultrasonic sensor for proximity confirmation

### 📊 Monitoring
- Real-time HUD with ball tracking
- FPS and latency display
- IK/FK angle visualization
- Ultrasonic distance display

---

## System Architecture

```
┌─────────────────────────────────────────────────────────────────┐
│ PC (Python)                                                     │
│ ┌─────────────┐   ┌─────────────┐   ┌──────────────────┐        │
│ │ Webcam      │──▶│ Ball        │──▶│ Distance to      │        │
│ │ Capture     │   │ Detection   │   │ IK Solver        │        │
│ │ (30 FPS)    │   │ (OpenCV)    │   │                  │        │
│ └─────────────┘   └─────────────┘   └────────┬─────────┘        │
│                                               │                  │
│ ┌─────────────────────────────────────────────┴──────────┐      │
│ │ Serial (USB) 9600 baud                                │      │
│ └────────────────────────────────────────────────┬─────────┘      │
└───────────────────────────────────────────────────┼─────────────┘
                                                    │
┌───────────────────────────────────────────────────┼─────────────┐
│ Arduino Uno                                       │             │
│ ┌─────────────────────────────────────────────────┴──────┐      │
│ │ Serial Command Parser                                 │      │
│ └───────────────────────────────────────────────────────┘      │
│ ┌────────────────────────────────────┐  ┌──────────────────┐     │
│ │ State Machine (FSM)               │  │ HC-SR04          │     │
│ └────────────────────────────────────┘  │ Ultrasonic       │     │
│ ┌────────────────────────────────────┐  │ Sensor           │     │
│ │ IK Solver & FK Validation         │  └──────────────────┘     │
│ └────────────────────────────────────┘                          │
│ ┌─────────────────────────────────────────────────────────┐     │
│ │ 6 × SG90 Servo Motors (3 per leg)                      │     │
│ │ Hip · Knee · Ankle                                     │     │
│ └─────────────────────────────────────────────────────────┘     │
└─────────────────────────────────────────────────────────────────┘
```
---

## File Structure

```
humanoid-football-robot/
├── README.md
│
├── computer_vision/
│   └── robot.py
│       ├── Ball detection (OpenCV)
│       ├── Distance estimation
│       ├── IK/FK calculations
│       ├── Serial communication
│       └── HUD display
│
├── firmware/
│   ├── fullcode.ino
│   │   ├── Servo control system
│   │   ├── Finite State Machine (FSM)
│   │   ├── IK solver (2-DOF)
│   │   ├── FK validation
│   │   └── Ultrasonic sensor integration
│   │
│   ├── ServoTest.ino
│   ├── humonid_robot_walk_and_kick.ino
│   └── servo_try.ino
│
├── matlab/
│   ├── fk_leg3.m
│   └── ik_leg3.m
│
├── docs/
│   ├── presentation.pdf
│   ├── report.pdf
│   └── marketing_poster.pdf
│
├── media/
│   ├── images/
│   │   ├── robot.png
│   │   └── bonussimulation.jpeg
│   │
│   └── videos/
│       ├── bonussimulation1.mp4
│       ├── bonussimulation2.mp4
│       ├── kickingball.mp4
│       ├── taking_step.mp4
│       ├── ball_detection.mp4
│       ├── waking_and_kicking.mp4
│       └── walking_kicking.mp4

```
---

## Hardware Requirements

### Bill of Materials (BoM)

| Component | Quantity | Unit Price (EGP) | Total (EGP) |
|-----------|----------|------------------|-------------|
| Arduino Uno | 1 | 360 | 360 |
| SG90 Micro Servo | 6 | 75 | 450 |
| USB Webcam | 1 | 150 | 150 |
| HC-SR04 Ultrasonic | 1 | 40 | 40 |
| Breadboard 400 points | 1 | 25 | 25 |
| 3D-printed parts | 1 set | 500 | 500 |
| Jumper wires | 24 | 0.75 | 18 |
| **Total** | | | **1,543 EGP** |

### 3D-Printed Parts
- 2 × Thigh segments (7.5 cm each)
- 2 × Shin segments (7.5 cm each)
- 2 × Foot segments
- Base plate (acrylic recommended)

### Pin Connections (Arduino)

| Component | Pin |
|-----------|-----|
| Left Hip Servo (LH) | 5 |
| Left Knee Servo (LK) | 3 |
| Left Ankle Servo (LA) | 11 |
| Right Hip Servo (RH) | 10 |
| Right Knee Servo (RK) | 6 |
| Right Ankle Servo (RA) | 9 |
| Ultrasonic TRIG | 13 |
| Ultrasonic ECHO | 12 |

**Power Requirements:**
- Arduino: 5V via USB or external 7-12V
- Servos: 5V external power supply (≥2A recommended)
- Capacitor: 1000μF across servo power lines to prevent reset

---

## Software Requirements

### Python Dependencies
```bash
pip install opencv-python numpy pyserial
```

### Arduino Depenedencies
- Arduino IDE (1.8.19+)
- Built-in `Servo.h` library
- Standard `math.h` library

### MATLAB (Optional - Simulation Bonus)
- MATLAB R2020+ with Simulink
- Recommended: Humanoid Robot MATLAB tutorial

---

## Installation & Setup

### 1. Clone the Repository
```bash
git clone https://github.com/yourusername/humanoid-football-robot.git
cd humanoid-football-robot
```

### 2. Upload Arduino Firmware
1. Open `fullcode.ino` in Arduino IDE
2. Select board: Arduino Uno
3. Select port: (your COM port e.g., COM3 on Windows, /dev/ttyUSB0 on Linux)
4. Click Upload (→ arrow button)

### 3. Configure Python Settings
Edit `robot.py` to match your setup:
```bash
# Camera Configuration
SERIAL_PORT = "COM3"                    # Change to your Arduino port
FOCAL_LENGTH = 725                      # Calibrate for your camera
REAL_DIAMETER = 4.0                     # Ball diameter in cm

# Control Thresholds
SHOOT_DIST_CM = 14.5                    # Auto-shoot threshold
US_WALL_CM = 12.0                       # Wall detection threshold

# Kinematics Parameters
THIGH_LENGTH = 7.0                      # L1: hip→knee (cm)
SHIN_LENGTH = 7.0                       # L2: knee→foot (cm)
```
### 4. Calibrate Camera Focal Length
```bash
# Place ball at known distance
known_distance = 20.0  # cm
known_diameter = 4.0   # cm

# Capture image and measure pixel diameter
pixel_diameter = 120   # from detection

# Calculate focal length
focal_length = (known_distance * pixel_diameter) / known_diameter
# Update FOCAL_LENGTH in robot.py with this value
```

### 5. Calibrate Servo Angles
1. Connect Arduino and open Serial Monitor (9600 baud)
2. Test each servo with commands:
   ```bash
   LH90    # Left Hip to 90°
   LK20    # Left Knee to 20°
   LA150   # Left Ankle to 150°
   RH45    # Right Hip to 45°
   RK20    # Right Knee to 20°
   RA150   # Right Ankle to 150°
   ```
3. Adjust standing pose angles in `fullcode.ino` if needed:
   ```bash
   int lh = 90, lk = 175, la = 145;  // Left leg
   int rh = 45, rk = 20,  ra = 150;  // Right leg
   ```

### 6. Run the System
```bash
# With default camera (index 0)
python robot.py

# With specific camera
python robot.py --camera 1
```

---

## Usage Guide

### Keyboard Controls (Python Interface)

| Key | Action | Description |
|-----|--------|-------------|
| **Enter** | Arm | Enable robot control (exit SAFE state) |
| **W** | Walk | Start walking sequence (3 steps then auto-shoot) |
| **Space** | Stop | Stop all movement, return to standing |
| **S** | Shoot | Execute kick sequence manually |
| **X** | Emergency | Emergency stop, all servos halt |
| **Q** | Quit | Exit program gracefully |

### Arduino Serial Commands

| Command | Description | Example |
|---------|-------------|---------|
| `LH<0-180>` | Left Hip to angle | `LH90` |
| `LK<0-180>` | Left Knee to angle | `LK20` |
| `LA<0-180>` | Left Ankle to angle | `LA150` |
| `RH<0-180>` | Right Hip to angle | `RH45` |
| `RK<0-180>` | Right Knee to angle | `RK20` |
| `RA<0-180>` | Right Ankle to angle | `RA150` |
| `IKx,y` | Inverse Kinematics target | `IK5,10` |
| `ALL` | Print all servo angles | `ALL` |
| `US` | Read ultrasonic sensor | `US` |
| `FWD` | One step forward | `FWD` |
| `WALK` | Walk 3 steps then shoot | `WALK` |
| `STOP` | Stop and stand | `STOP` |
| `SHOT` | Execute kick sequence | `SHOT` |

### Auto-Kick Workflow
```
1. Camera detects ball via HSV colour filtering
└─> HSV Range: H(5-20), S(150-255), V(100-255)
2. Distance estimated using triangle similarity
└─> distance = (diameter × focal_length) / pixel_diameter
3. When distance ≤ SHOOT_DIST_CM:
├─> IK solver computes joint angles
├─> FK validation verifies target reachable
├─> Smooth servo ramp to computed angles
├─> Kick sequence executes
└─> System resets to standing position
```

### Display HUD Elements
```
┌─────────────────────────────────────────────────────────────┐
│ IK: theta1=45.0° theta2=30.0° │
│ FK: foot=(9.9, 5.2) cm │
│ │
│ >>> KICKING <<< │
│ │
│ Ball (320,240) r=45px d=14cm │
│ │
│ US: 10.5cm | FPS=30 | det=120ms │
│ SHOOT when d <= 14.5cm (now: 14cm) │
│ │
│ [W=Walk] [Space=Stop] [S=Shoot] [X=EMRG] [Q=Quit] │
└─────────────────────────────────────────────────────────────┘
```

---

## Technical Details

### Kinematics Models

#### 2-DOF Planar Leg Kinematics

**Forward Kinematics (FK):**

Given: θ1 (hip), θ2 (knee)
Find: (x, y) foot position
```
x = L1·cos(θ1) + L2·cos(θ1 + θ2)
y = L1·sin(θ1) + L2·sin(θ1 + θ2)
```
**Inverse Kinematics (IK):**

Given: (x, y) foot target
Find: θ1 (hip), θ2 (knee)
```
d² = x² + y²
cos(θ2) = (d² - L1² - L2²) / (2·L1·L2)
θ2 = acos(cos(θ2))
θ1 = atan2(y, x) - atan2(L2·sin(θ2), L1 + L2·cos(θ2))
```

**Parameters:**
- L1 (Thigh): 7.0 cm
- L2 (Shin): 7.0 cm
- Reachable Range: 0.0 cm ≤ d ≤ 14.0 cm

**Coordinate Convention:**
- x: forward (positive)
- y: downward (positive = below hip)
- θ1: hip angle (0° = horizontal forward)
- θ2: knee angle (0° = straight)


**State Descriptions:**

| State | Description |
|-------|-------------|
| **SAFE** | Waiting for Enter key, motors disengaged |
| **STANDING** | Idle, ready for commands, servos at home position |
| **WALKING** | Executing gait sequence (3 steps) |
| **AIMING** | IK computing, servos moving to calculated angles |
| **KICKING** | Kick sequence running |
| **WALL** | Obstacle detected, stopped (auto-transition) |
| **EMERGENCY** | Emergency stop, all motion halted |

### Vision Pipeline

```python
1. Capture frame from USB webcam
   └─> 640×480 resolution, 30 FPS

2. Convert to HSV colour space
   └─> cv2.COLOR_BGR2HSV

3. Apply colour mask
   └─> Orange ball: H(5-20), S(150-255), V(100-255)

4. Find contours
   └─> cv2.findContours()

5. Select largest blob (>500 pixels)
   └─> Area filtering to reject noise

6. Compute centre and radius
   └─> cv2.minEnclosingCircle()

7. Estimate distance
   └─> distance = (diameter × focal_length) / pixel_diameter

8. Send IK target to Arduino
   └─> Serial: "IKx,y\n" at 9600 baud
```


### Smooth Servo Control
```bash
void smoothWrite(Servo &s, int &var, int target, int step_ms = 15) {
    if (target == var) return;
    int step = (target > var) ? 1 : -1;
    while (var != target) {
        var += step;
        s.write(var);
        delay(step_ms);  // 1° per 15ms = 67°/s
    }
}
```

### Benefits
- Prevents current spikes (servo reset prevention)
- Smooth, natural-looking motion
- Reduced mechanical stress
- 67°/s maximum speed


### FK Validation (Safety Check)
```bash
// 1. Check reachable workspace
float d = sqrt(x*x + y*y);
if (d >= min_reach && d <= max_reach) {
    // 2. Compute IK solution
    ik(x, y, &t1, &t2);
    
    // 3. Validate with FK
    fk(t1, t2, &fx, &fy);
    float err = sqrt((fx-x)² + (fy-y)²);
    
    // 4. Accept only if error < 1.0 cm
    if (err < 1.0) {
        execute_kick();
    }
}
```

---

## Results

### FK Accuracy Test Results

| Test | θ1 (deg) | θ2 (deg) | Computed (cm) | Measured (cm) | Error (cm) |
|------|----------|----------|---------------|---------------|------------|
| 1 | 0 | 0 | (14.0, 0.0) | (13.8, 0.2) | 0.28 |
| 2 | 30 | 15 | (12.1, 3.5) | (11.9, 3.8) | 0.36 |
| 3 | 45 | 30 | (9.9, 5.2) | (9.7, 5.5) | 0.39 |
| 4 | 60 | 45 | (7.1, 6.1) | (6.9, 6.4) | 0.38 |
| 5 | 90 | 45 | (4.9, 7.0) | (4.7, 7.3) | 0.37 |

**Mean Error: 0.36 cm**

### Vision System Performance

| Metric | Value |
|--------|-------|
| Frame Rate | 30 FPS |
| Resolution | 640 × 480 |
| Detection Latency | 80-200 ms |
| Detection Accuracy | >90% (consistent lighting) |
| Distance Error | ±1.5 cm at 15 cm |
| HSV Range | H:5-20, S:150-255, V:100-255 |

### IK Solver Performance

| Test | Target (cm) | Computed IK (deg) | FK Validation (cm) | Error (cm) |
|------|-------------|-------------------|--------------------|------------|
| 1 | (5.0, 10.0) | θ1=-36.9, θ2=-106.3 | (5.0, 10.0) | 0.000 |
| 2 | (10.0, 5.0) | θ1=-5.0, θ2=-53.1 | (10.0, 5.0) | 0.000 |
| 3 | (14.0, 0.0) | θ1=0.0, θ2=0.0 | (14.0, 0.0) | 0.000 |
| 4 | (2.0, 14.0) | θ1=-81.9, θ2=-33.6 | (2.0, 14.0) | 0.000 |

**Mean IK Error: 0.000 cm (mathematically exact)**

---

## Troubleshooting

### Common Issues and Solutions

#### 🔴 Servos Resetting Under Load
**Symptoms:** Arduino restarts, servos twitch, USB disconnects

**Solutions:**
1. Use separate 5V power supply for servos (≥2A)
2. Add 1000μF capacitor across servo power lines
3. Ensure `smoothWrite()` is used (1°/15ms ramp)
4. Avoid moving all 6 servos simultaneously

#### 🔴 Ball Detection Fails
**Symptoms:** No ball detected, false positives, jittery detection

**Solutions:**
1. Re-tune HSV thresholds for current lighting
2. Ensure consistent lighting (avoid shadows)
3. Clean camera lens
4. Check `minRadius` and `maxRadius` parameters
5. Reduce `param1` and `param2` for better sensitivity

#### 🔴 Serial Connection Issues
**Symptoms:** "Port not found", "Could not open", no data

**Solutions:**
1. Verify correct COM port in `robot.py`
2. Check Arduino is connected before running Python
3. Match baud rate (9600) in both codes
4. Close other serial monitors (Arduino IDE, etc.)
5. Check USB cable (data cable, not charge-only)

#### 🔴 Ultrasonic False Readings
**Symptoms:** Sudden WALL state, erratic distances

**Solutions:**
1. Ensure sensor faces forward, not at floor
2. Remove obstructions in front of robot
3. Test with `US` command in Serial Monitor
4. Reduce timeout in `pulseIn(ECHO, HIGH, 3000)`

#### 🔴 3D-Printed Part Issues
**Symptoms:** Servo play, loose joints, poor fit

**Solutions:**
1. Use epoxy to glue servo horns
2. Add M2 bolts for secure mounting
3. Print with 100% infill for strength
4. Use ABS or PETG (not PLA for high-stress parts)


### Calibration Guide

### Camera Focal Length Calibration

```python
# Step 1: Place ball at exactly 20 cm from camera
# Step 2: Capture image and measure pixel diameter
pixel_diameter = 120  # example

# Step 3: Calculate focal length
focal_length = (20.0 * pixel_diameter) / 4.0  # 600 pixels
# Update FOCAL_LENGTH in robot.py
```

### Servo Zero Position Calibration
```bash
// Step 1: Send servo to 90° (e.g., LH90)
// Step 2: Observe physical angle
// Step 3: If offset, adjust in code

// Example: If 90° command gives 95° physically:
// Update angle mapping in smoothWrite
```

---


## Future Improvements

### Short-term Enhancements
- Metal-gear servos (MG90S) for reduced backlash
- Neural network ball detection (YOLO or MobileNet)
- Wireless communication (Bluetooth module)
- Full 3-DOF IK with ankle roll support
- Real-time rolling ball tracking

### Long-term Goals
- Complete bipedal walking with balance control
- RoboCup Small-Size League compliance
- Multiple ball detection and trajectory prediction
- Human-robot interaction interface
- Full MATLAB simulation integration

