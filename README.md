# 🤖 Differential Flow — Autonomous Closed-Loop Robot

[![Platform: Arduino](https://img.shields.io/badge/Platform-Arduino-00979D?style=for-the-badge&logo=arduino&logoColor=white)](https://www.arduino.cc/)
[![Language: C++](https://img.shields.io/badge/Language-C++-00599C?style=for-the-badge&logo=c%2B%2B&logoColor=white)](https://isocpp.org/)
[![Display: ST7735 TFT](https://img.shields.io/badge/Display-1.8%22%20ST7735%20TFT-blue?style=for-the-badge)]()
[![Sensor: MPU6050](https://img.shields.io/badge/IMU-MPU6050%206--Axis-orange?style=for-the-badge)]()

**Differential Flow** is an Arduino-based autonomous differential-drive robot firmware combining a **9-state finite state machine (FSM)**, **ultrasonic obstacle avoidance**, **MPU6050 gyroscope-guided turning**, **AS5600 magnetic rotary encoders**, and a **real-time 1.8" ST7735 TFT telemetry HUD**.

---

## 📸 Simulation & Live HUD Preview

### Circuit Schematic (Tinkered)
![Circuit Simulation](docs/images/circuit_overview.png)

### Live TFT Display & MPU6050 Telemetry
![TFT Live Telemetry](docs/images/tft_live_hud.png)

*(Replace the image paths above with your uploaded screenshot filenames in the repo.)*

---

## ✨ Key Features

* **9-State Finite State Machine:** Clean state transitions (`MOVING_FORWARD`, `MOVING_BACKWARDS`, `TURN_RIGHT`, `TURN_LEFT`, `STOPPED`, `SCANNING_RIGHT`, `SCANNING_LEFT`, `DECIDING`, `RESUMING`) with non-blocking `millis()` timers.
* **Gyro-Guided Angle Control:** Direct I2C driver for the **MPU6050** (`0x68`) with startup Z-axis bias calibration (500 samples) and real-time angular integration for targeted turns (`±2.0°` tolerance).
* **Ultrasonic Obstacle Avoidance:** Scans forward, right, and left clearances using an HC-SR04 sensor with configurable `minDistance` (`45 cm`) and `alertDistance` (`150 cm`) thresholds.
* **Flicker-Free TFT Telemetry HUD:** Custom dirty-checking row renderer on a **128×160 ST7735 TFT** display refreshing every `300 ms` with color-coded state banners, front/side distance readouts, live Gyro Z rate (`d/s`), integrated angle (`deg`), and loop delta time (`s`).
* **Encoder-Ready Architecture:** Dedicated analog inputs configured for dual **AS5600** magnetic rotary encoders.

---

## 🧰 Hardware Components

| Component | Description |
| :--- | :--- |
| **Microcontroller** | Arduino Uno (or compatible AVR board) |
| **IMU Sensor** | MPU6050 6-axis Accelerometer & Gyroscope (I2C, `0x68`) |
| **Distance Sensor** | HC-SR04 Ultrasonic Sensor |
| **Display** | 1.8" ST7735 SPI TFT Display (`128×160`) |
| **Encoders** | 2× AS5600 Magnetic Rotary Encoders |
| **Actuation** | Dual DC Motors with H-Bridge Motor Driver |

---

## 🔌 Pinout & Wiring Map

| Subsystem | Signal / Pin | Arduino Pin |
| :--- | :--- | :--- |
| **Left Motor** | `EN1` (PWM) | `D9` |
| | `IN1` | `D10` |
| | `IN2` | `D7` |
| **Right Motor** | `EN2` (PWM) | `D5` |
| | `IN3` | `D6` |
| | `IN4` | `A2` |
| **Ultrasonic Sensor** | `TRIG` | `D4` |
| | `ECHO` | `D8` |
| **ST7735 TFT Display** | `CS` | `D2` |
| | `DC` | `D3` |
| | `RST` | `D12` |
| **AS5600 Encoders** | `LEFT_ENC` | `A0` |
| | `RIGHT_ENC` | `A1` |
| **MPU6050 IMU** | `I2C` (`0x68`) | Hardware `SDA` / `SCL` (`A4` / `A5`) |

---

## 🔄 State Machine Overview

1. **`MOVING_FORWARD`** *(Green)* — Drives forward at PWM `240` until an obstacle is detected within `45 cm`.
2. **`STOPPED`** *(Red)* — Halts motors for `2000 ms` upon obstacle detection.
3. **`MOVING_BACKWARDS`** *(Orange)* — Reverses for `1000 ms` to clear space before scanning.
4. **`SCANNING_RIGHT` / `SCANNING_LEFT`** *(Yellow)* — Spins to sample `rightDist` and `leftDist` clearances.
5. **`DECIDING`** *(Magenta)* — Compares left and right distances to select the clearer direction (or stops if both are blocked).
6. **`TURN_RIGHT` / `TURN_LEFT`** *(Cyan)* — Executes the chosen turn toward the open path.
7. **`RESUMING`** *(White)* — Gently ramps forward before returning to `MOVING_FORWARD`.

---

## 📦 Libraries & Setup

Install the following libraries in the **Arduino IDE Library Manager**:
* `Adafruit GFX Library`
* `Adafruit ST7735 and ST7789 Library`
* Built-in `Wire.h` and `SPI.h`

### Flashing & Running
1. Clone the repository:
   ```bash
   git clone [https://github.com/Terminater254/Closed-loop-Motor-control-bot.git](https://github.com/Terminater254/Closed-loop-Motor-control-bot.git)
