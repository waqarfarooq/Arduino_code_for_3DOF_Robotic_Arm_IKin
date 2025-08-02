# 3DOF Robotic Arm - Inverse Kinematics

This project implements inverse kinematics (IK) control for a 3DOF robotic arm actuated by 3 DC motors with encoders. The arm uses a **4-bar parallelogram linkage** to transfer actuation from the shoulder to the wrist.

---

## 🦾 Features

- Inverse Kinematics computation from target (X, Y, Z) position.
- PID-based control using motor encoder feedback.
- 4-bar parallelogram wrist design.
- User input via Serial Monitor (Arduino).
- Adjustable PID gains for each joint.

---

## ⚙️ Hardware Specifications

| Component        | Description                        |
|------------------|------------------------------------|
| **MCU**          | Arduino Mega                       |
| **Motors**       | 3x DC motors with encoders         |
| **Motor Driver** | MD20A (1 DIR + 1 PWM per motor)    |
| **Encoders**     | Quadrature (CPR specified below)   |
| **Link Lengths** | BaseHeight = 180 mm<br>ForeArm = 160 mm<br>Wrist = 100 mm |

---

## 🎯 Encoder CPR (Counts Per Revolution)

| Joint | CPR  |
|-------|------|
| 1     | 7560 |
| 2     | 7560 |
| 3     | 1680 |

---

## 🧠 Inverse Kinematics

The IK solver receives (X, Y, Z) coordinates and computes:

- `θ1`: Base rotation using `atan2(y, x)`
- `θ2`: Shoulder angle via trigonometry
- `θ3`: Wrist angle using a derived 2-DOF IK with parallelogram closure

The result is converted to encoder counts using:

```cpp
target = (θ - θ_home) * (CPR / 360.0)
