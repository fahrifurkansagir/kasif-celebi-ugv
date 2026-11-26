# Hardware Architecture & Low-Level Interface

This document records the physical hardware layout, verified Arduino Mega Pro pin assignments, power budget, serial wire protocol, and mechanical test findings for the **Kaşif Çelebi** UGV. Every pin assignment and protocol field below is verified directly against [`firmware/arduino_mega_controller/arduino_mega_controller.ino`](../firmware/arduino_mega_controller/arduino_mega_controller.ino) and [`ros2_ws/src/arduino_bridge/arduino_bridge/serial_bridge.py`](../ros2_ws/src/arduino_bridge/arduino_bridge/serial_bridge.py).

## 1. Three-Tier Hardware Architecture & BOM

The platform separates high-bandwidth perception and SLAM from deterministic motor/sensor I/O across three physical decks.

| Tier | Component | Interface / Spec | Status in Code Snapshot |
| :--- | :--- | :--- | :--- |
| **Upper Brain** | NVIDIA Jetson Orin Nano (8 GB) | 6× Cortex-A78AE, 1024-core Ampere GPU, 8 GB LPDDR5, Ubuntu + ROS 2 Humble | Active (SLAM, EKF, bridge, vision host) |
| **Upper Brain** | SLAMTEC RPLIDAR A1M8 | 360° 2D laser triangulation, 0.15–12 m, ~8 kHz sampling, 5–10 Hz scan, USB-UART (`CP210x`, `/dev/rplidar`) | Active (`rplidar_ros` -> `/scan`) |
| **Upper Brain** | Luxonis OAK-1 Lite RGB Camera | 1080p RGB CMOS, Intel Movidius Myriad X VPU, USB 3.0 | Active (`img_proc`, 640×352 @ 10 FPS YOLOv8n `.blob`) |
| **Lower Brain** | Mini Arduino Mega Pro (`ATmega2560`) | 5 V logic, USB-serial (`115200` baud, `/dev/arduino`) | Active (`arduino_mega_controller.ino`) |
| **Lower Brain** | MPU6050 6-Axis IMU | I2C (`D20`/`D21`), 5 V breakout | Active (`Adafruit_MPU6050`, accel X/Y + gyro Z) |
| **Lower Brain** | DFRobot Gravity AO2 Electrochemical O₂ Sensor | I2C (`D20`/`D21`), `E_OXYGEN_ADDRESS_0`, 5 V | Active (`DFRobot_EOxygenSensor`, `/oxygen`) |
| **Lower Brain** | Ebyte E220-400T30D LoRa Transceiver | 433 MHz, 5 V supply / 3.3 V UART logic | Mounted on chassis; driver **not** in archived firmware |
| **Drive & Power** | 2× Faulhaber Geared DC Motors w/ Encoders | 12 V, 100 rpm rated, 8 cm wheel diameter | Active (front differential drive) |
| **Drive & Power** | TB6612FNG Dual H-Bridge Motor Driver | MOSFET H-bridge, 4.5–13.5 V motor rail (15 V max), 1.2 A cont. / 3.2 A peak per channel | Active (`PWMA/PWMB`, `AIN1/2`, `BIN1/2`, `STBY`) |
| **Drive & Power** | 4S1P 7000 mAh Li-Po Battery | 14.8 V nominal / 16.8 V max, 103.6 Wh, 581 g | Active primary pack |
| **Drive & Power** | LM2596 & MP1584EN Buck Converters | Regulated 12 V and 5 V distribution rails | Active |
| **Drive & Power** | INA219 Current / Voltage Sensor | I2C (`D20`/`D21`), 0–26 V, max 3.2 A | Wired on I2C bus; driver **not** in archived firmware |

## 2. Arduino Mega Pro Pinout

All active pins below match the `const int` declarations in `arduino_mega_controller.ino` (lines 8–12) and the hardware wiring table.

| Subsystem | Signal | Arduino Mega Pro Pin | Mode / Notes |
| :--- | :--- | :--- | :--- |
| **Motor 1 Encoder (Left, `E1`)** | Channel A (`enc1A`) | `D2` (`INT4`) | `INPUT_PULLUP`, `CHANGE` interrupt (`encoder1ISR`) |
| **Motor 1 Encoder (Left, `E1`)** | Channel B (`enc1B`) | `D3` | `INPUT_PULLUP`, quadrature direction sense |
| **Motor 2 Encoder (Right, `E2`)** | Channel A (`enc2A`) | `D18` (`INT3`) | `INPUT_PULLUP`, `CHANGE` interrupt (`encoder2ISR`) |
| **Motor 2 Encoder (Right, `E2`)** | Channel B (`enc2B`) | `D19` | `INPUT_PULLUP`, quadrature direction sense |
| **TB6612FNG Channel A** | `PWMA` | `D5` | `OUTPUT`, 8-bit PWM (`0–255`) |
| **TB6612FNG Channel A** | `AIN1` / `AIN2` | `D7` / `D8` | `OUTPUT`, direction control |
| **TB6612FNG Channel B** | `PWMB` | `D6` | `OUTPUT`, 8-bit PWM (`0–255`) |
| **TB6612FNG Channel B** | `BIN1` / `BIN2` | `D9` / `D10` | `OUTPUT`, direction control |
| **TB6612FNG Control** | `STBY` | `D11` | `OUTPUT`, driven `HIGH` in `setup()` |
| **Shared I2C Bus** | `SDA` / `SCL` | `D20` / `D21` | `Wire`: MPU6050 + Gravity AO2 O₂ (active); INA219 (wired, unpolled) |
| **Host Link** | USB Serial (`Serial`) | USB (`/dev/arduino`) | `115200` baud 8N1 to Jetson Orin Nano |
| **Ebyte E220 LoRa (Mounted)** | `TX` / `RX`, `M0` / `M1`, `AUX` | UART (`M0`/`M1` -> `GND`, 3.3 V logic) | Physically mounted; unused by archived firmware |

## 3. Power Distribution & Bench Power Budget

The 4S1P 7000 mAh Li-Po pack (`14.8 V` nominal, `16.8 V` max, `103.6 Wh`) feeds step-down buck stages (`LM2596` and `MP1584EN`) providing regulated **12 V** (Jetson Orin Nano + TB6612FNG motor power) and **5 V** (peripherals and logic). Prior to full integration, both 12 V and 5 V rails were checked with a multimeter for voltage regulation and short-circuit isolation.

| Component | Rail Voltage | Typical Current | Approx. Power |
| :--- | :---: | :---: | :---: |
| DC Motors (2×, under load) | 12 V | 2.0–4.0 A | ~24–48 W |
| NVIDIA Jetson Orin Nano | 12 V | 1.5 A | ~18 W |
| Luxonis OAK-1 Lite Camera | 5 V | 0.5 A | ~2.5 W |
| SLAMTEC RPLIDAR A1M8 | 5 V | 0.4 A | ~2.0 W |
| Ebyte E220 LoRa Module | 5 V | 0.12 A | ~0.6 W |
| Mini Arduino Mega Pro | 5 V | 0.08 A | ~0.4 W |
| TB6612FNG Logic | 5 V | 0.05 A | ~0.25 W |
| DFRobot AO2 O₂ Sensor | 5 V | 0.03 A | ~0.15 W |
| MPU6050 IMU | 5 V | 0.02 A | ~0.1 W |
| **Estimated System Total** | **4S Li-Po (14.8 V nom.)** | — | **~50–70 W (~60 W avg)** |

At an average ~60 W draw, the 103.6 Wh pack yields an estimated **~1.5–2 h** bench/indoor runtime depending on motor load, terrain friction, and compute load.

## 4. Serial Wire Protocol & Control Loop Specification

The Jetson (`serial_bridge.py`) and Arduino Mega Pro (`arduino_mega_controller.ino`) communicate over USB serial at **`115200` baud (8N1)** with `DTR` and `RTS` deasserted on open to avoid unintended resets.

### 4.1 Startup & Safety Watchdog

1. On boot, `setup()` initializes `Wire`, `mpu.begin()`, and `oxygen.begin()`. If either I2C device fails, the MCU prints `Hata:SensorlerBaslatilamadi` and halts in `while (1);`.
2. The MCU averages 100 `g.gyro.z` samples (5 ms spacing, ~0.5 s total) to compute `gyroZ_offset` and emits an initial zero frame: `O2:0,GX:0,GY:0,GZ:0,E1:0,E2:0`.
3. **1 s Safety Watchdog (`watchDogTimeout = 1000` ms):** Every incoming serial byte refreshes `lastCommandTime`. If more than 1000 ms elapses without a command byte (e.g., host crash or USB disconnect), `targetSpeedA` and `targetSpeedB` are forced to `0`, driving `PWMA = PWMB = 0`.

### 4.2 Telemetry Frame (Arduino -> Jetson, 10 Hz)

Every `controlInterval = 100 ms`, the firmware samples both encoder counters atomically (`noInterrupts()`/`interrupts()`), runs the velocity loop, reads MPU6050 and AO2 over I2C, and prints one newline-terminated CSV line:

```text
O2:<float>,GX:<float>,GY:<float>,GZ:<float>,E1:<long>,E2:<long>\n
```

| Field | Firmware Source | Units | Parsed in `serial_bridge.py` |
| :--- | :--- | :---: | :--- |
| `O2` | `oxygen.readOxygenConcentration()` | % vol | `/oxygen` (`Float32.data`) |
| `GX` | `a.acceleration.x` (**linear acceleration X**) | m/s² | `/imu/data` (`linear_acceleration.x`) |
| `GY` | `a.acceleration.y` (**linear acceleration Y**) | m/s² | `/imu/data` (`linear_acceleration.y`) |
| `GZ` | `g.gyro.z - gyroZ_offset` (bias-corrected yaw rate) | rad/s | `/imu/data` (`angular_velocity.z`) |
| `E1` | Cumulative signed `encoder1Count` (left) | ticks | `/odom` left wheel delta |
| `E2` | Cumulative signed `encoder2Count` (right) | ticks | `/odom` right wheel delta |

> **Protocol naming note:** `GX` and `GY` are historical key names in the wire protocol; they carry **MPU6050 linear acceleration X and Y**, not gyroscope X/Y. Only `GZ` carries gyroscope angular velocity. Both firmware and `serial_bridge.py` agree on this mapping.

### 4.3 Drive Commands (Jetson -> Arduino) & Velocity Loop

`serial_bridge.py` maps `/cmd_vel` `Twist` messages to single ASCII bytes (`linear.x` checked before `angular.z`):

| Byte | `/cmd_vel` Condition | `AIN1`/`AIN2` | `BIN1`/`BIN2` | Target Speed (`ticks / 100 ms`) | Motion |
| :---: | :--- | :---: | :---: | :---: | :--- |
| `W` | `linear.x > 0.0` | `H` / `L` | `L` / `H` | `maxSpeed` (`450`) | Forward |
| `X` | `linear.x < 0.0` | `L` / `H` | `H` / `L` | `maxSpeed` (`450`) | Reverse |
| `A` | `linear.x == 0`, `angular.z > 0.0` | `L` / `H` | `L` / `H` | `0.7 * maxSpeed` (`315`) | Turn left (CCW) |
| `D` | `linear.x == 0`, `angular.z < 0.0` | `H` / `L` | `H` / `L` | `0.7 * maxSpeed` (`315`) | Turn right (CW) |
| `S` | `linear.x == 0`, `angular.z == 0` (or default) | `L` / `L` | `L` / `L` | `0` | Stop |

At each 100 ms control tick, when either target speed is nonzero, PWM duty is updated incrementally as `currentPWM += (int)((targetSpeed - abs(dE)) * Kp)` with `Kp = 0.8`, clamped to `[0, 255]`, and written via `analogWrite()`. When both targets are zero, both PWM outputs drop immediately to `0`.

### 4.4 Odometry Kinematics & EKF Alignment Notes

In `serial_bridge.py`, wheel pose integration uses midpoint differential-drive kinematics with `wheel_radius = 0.04 m`, `wheel_base = 0.36 m`, `encoder_ticks_per_rev = 7000`, and `d_theta = (d_left - d_right) / wheel_base`. Two integration quirks exist in this snapshot:

- **Wheelbase parameter vs. URDF:** The URDF places front wheels at `y = ±0.10 m` (`0.20 m` track width), whereas `serial_bridge.py` uses `wheel_base = 0.36 m` as an empirical turn-scaling parameter.
- **Unpopulated `odom.twist`:** `serial_bridge.py` populates `/odom` pose (`x`, `y`, quaternion `qz`/`qw`) but leaves `odom.twist.twist` at zero, while `bringup/config/ekf.yaml` enables `odom0` `vx` and `vyaw` alongside `x`, `y`, and `yaw`.

## 5. Mechanical Integration & Test Findings

- **Chassis Geometry:** 3D-printed 3-tier frame (`chassis` box `0.25 × 0.16 × 0.08 m` and `up_chassis` `0.15 × 0.13 × 0.06 m` in `description/urdf/chassis.xacro`; Nav2 footprint configured as `0.30 × 0.26 m`, `robot_radius: 0.18 m`) with 8 cm diameter wheels.
- **Wheel Rim Load Limit:** Static and dynamic payload testing on the 3D-printed wheel rims showed reliable operation up to **3.5 kg**; exceeding 3.5 kg introduced fracture risk at the rim-to-hub mounting points, so component placement was constrained within this envelope.
- **Turn Friction & Caster Conversion:** Early tests with 40 RPM motors and two rear passive wheels exhibited excessive lateral scrubbing during in-place rotation. Replacing the dual rear passive wheels with a **single caster wheel** and increasing motor speed resolved the binding issue on both smooth indoor marble/tile and rough outdoor cobblestone surfaces.
- **Impact Protection:** Flexible TPU/TPO front and side bumper guards were mounted along the lower perimeter to absorb low-speed collision shocks and reduce vibration transmitted to the electronics stack.
