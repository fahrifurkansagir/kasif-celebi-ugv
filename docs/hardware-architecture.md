# Hardware Architecture & Low-Level Interface

This document records the physical hardware architecture, complete 14-item BOM, verified Arduino Mega Pro pinout, rail-level power budget, serial wire protocol, and mechanical/dimensional measurements for the **Kaşif Çelebi** UGV. Every active pin assignment and protocol field below is verified directly against [`firmware/arduino_mega_controller/arduino_mega_controller.ino`](../firmware/arduino_mega_controller/arduino_mega_controller.ino) and [`ros2_ws/src/arduino_bridge/arduino_bridge/serial_bridge.py`](../ros2_ws/src/arduino_bridge/arduino_bridge/serial_bridge.py). For component tradeoffs, kinematics/control math, and EKF/SLAM tuning rationale, see [`design-and-testing.md`](design-and-testing.md).

## 1. Three-Tier Hardware Architecture & Complete BOM

The platform separates high-bandwidth perception and SLAM from deterministic motor/sensor I/O across three stacked decks: the lower deck anchors the `581 g` battery pack and drive motors to keep the center of gravity low; the middle deck houses the Jetson Orin Nano (actively cooled enclosure), Arduino Mega Pro, and buck regulators; and the top deck elevates the RPLIDAR A1M8 and front-mounted OAK-1 Lite for unobstructed fields of view and physical EMI isolation from motor power leads.

| # | Tier | Component | Qty | Interface / Key Spec | Status in Code Snapshot |
| :---: | :--- | :--- | :---: | :--- | :--- |
| 1 | **Upper Brain** | NVIDIA Jetson Orin Nano (8 GB) | 1 | 6× Cortex-A78AE (1.5 GHz), 1024-core Ampere GPU (32 Tensor cores, 20–40 TOPS), 8 GB LPDDR5, Ubuntu + ROS 2 Humble | Active (SLAM, EKF, bridge, vision host) |
| 2 | **Upper Brain** | Luxonis OAK-1 Lite RGB Camera | 1 | 1080p RGB CMOS, Intel Movidius Myriad X VPU, USB 3.0 | Active (`img_proc`, 640×352 @ 10 FPS YOLOv8n `.blob`) |
| 3 | **Upper Brain** | SLAMTEC RPLIDAR A1M8 | 1 | 360° 2D laser triangulation, 0.15–12 m, ~8 kHz sampling, 5–10 Hz scan, USB-UART (`CP210x`, `/dev/rplidar`) | Active (`rplidar_ros` -> `/scan`) |
| 4 | **Lower Brain** | Mini Arduino Mega Pro (`ATmega2560`) | 1 | 16 MHz, 5 V logic, 54 DIO / 15 PWM, 256 KB Flash / 8 KB SRAM / 4 KB EEPROM, USB-serial (`115200` baud, `/dev/arduino`) | Active (`arduino_mega_controller.ino`) |
| 5 | **Lower Brain** | MPU6050 6-Axis IMU | 1 | I2C (`D20`/`D21`), 5 V breakout | Active (`Adafruit_MPU6050`, accel X/Y + gyro Z) |
| 6 | **Lower Brain** | DFRobot Gravity AO2 Electrochemical O₂ Sensor | 1 | `0–100%` vol, `<5 s` response, `±2%`, I2C (`D20`/`D21`, `E_OXYGEN_ADDRESS_0`), 5 V | Active (`DFRobot_EOxygenSensor`, `/oxygen`) |
| 7 | **Lower Brain** | Ebyte E220-400T30D LoRa Transceiver | 1 | 433 MHz, 5 V supply / 3.3 V UART logic | Mounted on chassis; driver **not** in archived firmware |
| 8 | **Drive & Power** | Faulhaber Geared DC Motors w/ Quadrature Encoders | 2 | 12 V, 100 rpm rated, 8 cm wheel diameter | Active (front differential drive) |
| 9 | **Drive & Power** | TB6612FNG Dual MOSFET H-Bridge | 1 | 4.5–13.5 V motor rail (15 V max), 1.2 A cont. / 3.2 A peak per channel, up to 100 kHz PWM | Active (`PWMA/PWMB`, `AIN1/2`, `BIN1/2`, `STBY`) |
| 10 | **Drive & Power** | 4S1P 7000 mAh Li-Po Battery Pack | 1 | 14.8 V nominal / 16.8 V max, 103.6 Wh, 581 g | Active primary pack |
| 11 | **Drive & Power** | DC-DC Step-Down Buck Converters (`LM2596` + `MP1584EN`) | 2 | Regulated 12 V (primary high-current) and 5 V (logic/comms) rails | Active |
| 12 | **Drive & Power** | INA219 Current / Voltage Sensor | 1 | I2C (`D20`/`D21`), 0–26 V, max 3.2 A | Wired on I2C bus; driver **not** in archived firmware |
| 13 | **Mechanical** | 3D-Printed 3-Tier Chassis, Wheel Rims, TPU/TPO Bumpers & Fasteners | 1 set | 3-tier frame, 8 cm rims, rear swivel caster conversion, perimeter bumpers | Active |
| 14 | **Drive & Power** | Wiring Harness, XT60 Power Connector & Prototyping Breadboard | 1 set | Main 4S XT60 distribution and lower-deck I2C/signal interconnect | Active |

> **BOM discrepancy note:** An early wiring table in the project report also listed an `MQ-4` methane sensor, which was neither physically installed on the robot nor referenced in firmware.

## 2. Arduino Mega Pro Pinout

All active pins below match the `const int` declarations in `arduino_mega_controller.ino` (lines 8–12).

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

## 3. Power Distribution, Rail Budget & Electrical Safety

The primary pack is a **4S1P 7000 mAh Li-Po** (`14.8 V` nominal, `16.8 V` fully charged, **`103.6 Wh`** nominal energy, `581 g`), chosen for high discharge current capability to prevent voltage brownouts during DC motor startup inrush. Switching step-down buck regulators were selected over linear regulators to avoid heavy heat dissipation dropping `16.8 V` to `12 V` and `5 V`:

- **`LM2596` buck stage:** Regulates higher-current primary power lines.
- **`MP1584EN` buck stage:** Compact high-frequency regulator feeding lower-power logic and communication loads, helping isolate sensitive electronics from motor startup transients.

### 3.1 Rail-Level Load Breakdown (`P = V × I`)

| Rail | Component | Typical Current | Approx. Power |
| :---: | :--- | :---: | :---: |
| **12 V** | Faulhaber DC Motors (2×, under load) | `2.0–4.0 A` | `24.0–48.0 W` |
| **12 V** | NVIDIA Jetson Orin Nano (8 GB) | `1.50 A` | `18.0 W` |
| **12 V** | **12 V Rail Subtotal** | **`3.50–5.50 A`** | **`42.0–66.0 W`** |
| **5 V** | Luxonis OAK-1 Lite RGB Camera | `0.50 A` | `2.50 W` |
| **5 V** | SLAMTEC RPLIDAR A1M8 | `0.40 A` | `2.00 W` |
| **5 V** | Ebyte E220-400T30D LoRa Module | `0.12 A` | `0.60 W` |
| **5 V** | Mini Arduino Mega Pro (`ATmega2560`) | `0.08 A` | `0.40 W` |
| **5 V** | TB6612FNG Logic Rail | `0.05 A` | `0.25 W` |
| **5 V** | DFRobot Gravity AO2 O₂ Sensor | `0.03 A` | `0.15 W` |
| **5 V** | MPU6050 6-Axis IMU | `0.02 A` | `0.10 W` |
| **5 V** | **5 V Rail Subtotal** | **`1.20 A`** | **`6.00 W`** |
| **Pack** | **Combined System Load (4S Li-Po, 14.8 V nom.)** | — | **`~48–72 W` (`~50–70 W` est., `~60 W` avg)** |

### 3.2 Discharge Math, Bench Verification & Safety Limitations

- **Runtime Estimate:** Against a `~60 W` average system load, the `103.6 Wh` nominal pack provides:
  - Theoretical 100% capacity: `103.6 Wh / 60 W ≈ 1.73 h`
  - Practical 80% Depth of Discharge (`82.9 Wh` usable): **`~1.4 h`** (intermittent motor duty during stop-and-scan indoor exploration yields the `~1.5–2.0 h` bench estimate).
- **Pre-Integration Bench Checks:** Both `12 V` and `5 V` regulated rails were verified with a bench multimeter for output voltage stability and short-circuit isolation prior to connecting compute and sensor loads.
- **Unimplemented Electrical Protections:** No inline main fuse, active BMS low-voltage cutoff, or physical hardware emergency-stop (E-stop) switch is installed on this build. Motion-stop protection currently relies solely on the `1000 ms` firmware serial watchdog; inline fusing, BMS cutoff, and hardware E-stop are deferred to a future hardware revision.

## 4. Serial Wire Protocol & Control Loop Specification

The Jetson (`serial_bridge.py`) and Arduino Mega Pro (`arduino_mega_controller.ino`) communicate over USB serial at **`115200` baud (8N1)** with `DTR` and `RTS` deasserted on open to prevent unintended auto-resets.

### 4.1 Startup & Safety Watchdog

1. On boot, `setup()` initializes `Wire`, `mpu.begin()`, and `oxygen.begin()`. If either I2C device fails, the MCU prints `Hata:SensorlerBaslatilamadi` and halts in `while (1);`.
2. The MCU averages 100 `g.gyro.z` samples (`5 ms` spacing, `0.5 s` total) to compute `gyroZ_offset` and emits an initial zero frame: `O2:0,GX:0,GY:0,GZ:0,E1:0,E2:0`.
3. **1 s Safety Watchdog (`watchDogTimeout = 1000` ms):** Every received serial byte refreshes `lastCommandTime`. If more than `1000 ms` elapses without a command byte (e.g., host crash or USB disconnect), `targetSpeedA` and `targetSpeedB` are forced to `0`, driving `PWMA = PWMB = 0`.

### 4.2 Telemetry Frame (Arduino -> Jetson, 10 Hz)

Every `controlInterval = 100 ms`, the firmware snapshots both encoder counters atomically (`noInterrupts()`/`interrupts()`), executes the speed loop, polls MPU6050 and AO2 over I2C, and transmits one newline-terminated CSV line:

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

> **Protocol naming note:** `GX` and `GY` are historical wire-protocol keys carrying **MPU6050 linear acceleration X and Y**, not gyroscope X/Y. Only `GZ` carries gyroscope yaw angular velocity. Firmware and `serial_bridge.py` agree on this mapping.

### 4.3 Drive Commands (Jetson -> Arduino) & Velocity Loop

`serial_bridge.py` maps `/cmd_vel` `Twist` messages to single ASCII bytes (`linear.x` evaluated before `angular.z`):

| Byte | `/cmd_vel` Condition | `AIN1`/`AIN2` | `BIN1`/`BIN2` | Target Speed (`ticks / 100 ms`) | Motion |
| :---: | :--- | :---: | :---: | :---: | :--- |
| `W` | `linear.x > 0.0` | `H` / `L` | `L` / `H` | `maxSpeed` (`450`) | Forward |
| `X` | `linear.x < 0.0` | `L` / `H` | `H` / `L` | `maxSpeed` (`450`) | Reverse |
| `A` | `linear.x == 0`, `angular.z > 0.0` | `L` / `H` | `L` / `H` | `0.7 * maxSpeed` (`315`) | Turn left (CCW) |
| `D` | `linear.x == 0`, `angular.z < 0.0` | `H` / `L` | `H` / `L` | `0.7 * maxSpeed` (`315`) | Turn right (CW) |
| `S` | `linear.x == 0`, `angular.z == 0` (or default) | `L` / `L` | `L` / `L` | `0` | Stop |

Every `100 ms`, when either target speed is nonzero, PWM duty updates incrementally via `currentPWM += (int)((targetSpeed - abs(dE)) * Kp)` (`Kp = 0.8`), clamped to `[0, 255]`, and drops immediately to `0` on stop. See [`design-and-testing.md`](design-and-testing.md#2-kinematics--low-level-control-architecture) for full kinematic equations, velocity-form integral loop analysis, and odometry/EKF parameter discrepancies.

## 5. Mechanical Architecture, Dimensions & Physical Tests

### 5.1 URDF & Nav2 Footprint Dimensional Reference

| Element | Dimension / Placement | Source |
| :--- | :--- | :--- |
| Lower `chassis` box | `0.25 × 0.16 × 0.08 m` (`chassis_joint` at `x = +0.07 m`, box visual at `(-0.125, 0, 0.04)`) | [`chassis.xacro`](../ros2_ws/src/description/urdf/chassis.xacro) |
| Upper `up_chassis` box | `0.15 × 0.13 × 0.06 m` (`up_chassis_joint` at `(-0.135, 0, +0.11)` on `chassis`) | [`chassis.xacro`](../ros2_ws/src/description/urdf/chassis.xacro) |
| Drive wheels | `8 cm` diameter (`radius = 0.04 m`, `width = 0.04 m`), front axle at `y = ±0.10 m` (`0.20 m` URDF track) | [`wheel.xacro`](../ros2_ws/src/description/urdf/wheel.xacro) |
| Sensor frame mounts | `laser_frame` `(0, 0, +0.0625)` on `up_chassis`; `camera_frame` `(-0.015, 0, +0.1065)` & `imu_link` `(-0.07, 0, +0.01)` on `chassis` | URDF sensor xacros |
| Nav2 footprint / radius | `30 × 26 cm` (`x = ±0.15 m`, `y = ±0.13 m`), `robot_radius: 0.18 m` | [`nav2_params.yaml`](../ros2_ws/src/bringup/config/nav2_params.yaml) |
| Logged battery mass | `581 g` (4S1P 7000 mAh Li-Po) | Power specification |
| Physical total chassis mass | **Not logged** in technical report (operating envelope bounded by `3.5 kg` wheel-rim limit; print infill % also unrecorded) | Engineering audit |

### 5.2 Physical Mobility & Load Test Findings

| Outdoor Cobblestone Surface Trial | Indoor Marble Surface Trial |
| :---: | :---: |
| ![Outdoor cobblestone terrain test of Kaşif Çelebi](images/test-outdoor-cobblestone.jpg) | ![Indoor marble maneuverability test of Kaşif Çelebi](images/test-indoor-marble.jpg) |
| Early 4-wheel prototype on rough outdoor cobblestone evaluating frame clearance, TPU/TPO perimeter bumpers, and turning drag | Angled overhead view on smooth indoor marble showing 3-tier electronics packaging, front OAK-1 Lite mount, side AO2 sensor, and bumper wrap |

- **Wheel Rim Load Limit (`3.5 kg`):** Progressive dead-weight load testing of the 3D-printed wheel rims before electronics installation confirmed reliable operation up to **3.5 kg**; exceeding `3.5 kg` risked fracturing the rim-to-hub mounting joints, constraining component mass placement and motivating future carbon-fiber or aluminum-alloy rims.
- **Drivetrain & Rear Caster Conversion:** Early trials with 40 RPM motors and two fixed rear passive wheels (modeled at `x = -0.13 m` in `wheel.xacro`) suffered severe lateral scrubbing during zero-radius turns. Upgrading to **100 RPM** Faulhaber geared motors and replacing the dual rear passive wheels with a **single rear swivel caster** eliminated turn binding across both rough outdoor cobblestone and smooth indoor marble.
- **Impact & Vibration Damping:** Textured flexible **TPU/TPO** front and side perimeter bumpers absorbed low-speed wall collisions and reduced shock transmission to the stacked electronics decks.
