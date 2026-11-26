# Engineering Design, Control Architecture & Field Testing

This document distills the component selection tradeoffs, kinematic and low-level control design, EKF and 2D SLAM parameter rationale, and bench/field test observations for **Kaşif Çelebi**. Every implemented parameter below is verified directly against [`arduino_mega_controller.ino`](../firmware/arduino_mega_controller/arduino_mega_controller.ino), [`serial_bridge.py`](../ros2_ws/src/arduino_bridge/arduino_bridge/serial_bridge.py), [`mapping.launch.py`](../ros2_ws/src/bringup/launch/mapping.launch.py), [`ekf.yaml`](../ros2_ws/src/bringup/config/ekf.yaml), [`mapper_params_online_async.yaml`](../ros2_ws/src/bringup/config/mapper_params_online_async.yaml), and [`ImageProccLabels.py`](../ros2_ws/src/img_proc/img_proc/ImageProccLabels.py). For the complete 14-item BOM, pinout, rail-level power budget, and serial wire protocol, see [`hardware-architecture.md`](hardware-architecture.md).

## 1. Component Selection & Engineering Tradeoffs

Hardware selection prioritized deterministic low-level timing, illumination-independent 2D mapping in unlit passages, low Jetson thermal load during concurrent vision/SLAM, and mass discipline below the 3D-printed chassis limits.

| Subsystem | Selected Component | Alternatives Rejected | Engineering Rationale & Known Tradeoffs |
| :--- | :--- | :--- | :--- |
| **Upper Compute** | NVIDIA Jetson Orin Nano (8 GB) | Raspberry Pi; x86 laptop | 6× Cortex-A78AE (1.5 GHz), 1024 CUDA / 32 Tensor cores (20–40 TOPS), 8 GB LPDDR5 (~100 GB/s) inside a 7–15 W envelope. Raspberry Pi lacked GPU/CUDA headroom; laptops exceeded size and mass budgets. |
| **2D Range Sensing** | SLAMTEC RPLIDAR A1M8 | Industrial 2D/3D LiDAR; ultrasonic arrays; RGB-D / stereo depth | Illumination-independent 360° laser triangulation (0.15–12 m) suited to dark tunnels at low cost. Industrial LiDAR exceeded budget; ultrasonic suffered wide beam cones and noise; optical depth failed in darkness and loaded CPU. *Tradeoffs:* dust/humidity laser scattering and mechanical bearing wear. |
| **Edge Vision** | Luxonis OAK-1 Lite (Myriad X VPU) | Passive USB webcam; stereo rig; industrial vision camera | Runs YOLOv8n `.blob` inference on the Myriad X VPU over USB 3.0 so Jetson CPU stays free for SLAM without thermal throttling. Passive USB cameras saturated Jetson CPU and dropped frames; stereo/industrial units added compute or cost. |
| **Lower Controller** | Mini Arduino Mega Pro (`ATmega2560`) | Arduino Uno; direct Jetson GPIO | Deterministic microsecond encoder ISR timing free from Linux OS scheduling jitter, plus 54 DIO, multiple hardware UARTs, and I2C/SPI. Arduino Uno lacked sufficient interrupt/IO pins and UART headroom. |
| **Inertial Sensing** | MPU6050 6-Axis IMU | Wheel encoders only; visual odometry | Encoders alone drift severely under wheel slip/skid; visual odometry degrades in dark or featureless passages and loads Jetson compute. IMU supplies light- and slip-independent short-term yaw rate and linear acceleration, bounded via EKF + LiDAR scan matching. |
| **O₂ Sensing** | DFRobot Gravity AO2 (I2C) | Semiconductor gas sensors; optical O₂ sensors | Electrochemical cell with `<5 s` response, `±2%` accuracy, and digital I2C interface immune to motor PWM EMI. Semiconductor sensors lacked quantitative stability; optical units exceeded cost/complexity. *Tradeoff:* electrochemical cell aging requires periodic recalibration. |
| **Motor Driver** | TB6612FNG (MOSFET H-bridge) | L298N (BJT H-bridge) | Minimal conduction voltage drop and heat dissipation vs. bulky BJT L298N boards, with two independent channels supporting zero-radius differential turns (`1.2 A` cont. / `3.2 A` peak per channel). |
| **Sub-GHz Telemetry** | Ebyte E220-400T30D (433 MHz LoRa) | Wi-Fi / Bluetooth; GSM / LTE; 2.4 GHz ZigBee | Sub-GHz penetration supports low-bandwidth critical telemetry in subterranean structures where 2.4/5 GHz Wi-Fi attenuates rapidly and cellular has no coverage. High-bandwidth LiDAR and video intentionally remain on WLAN DDS; E220 firmware integration is pending. |

## 2. Kinematics & Low-Level Control Architecture

### 2.1 Differential-Drive Forward Kinematics & Midpoint Integration

For wheel linear velocities `v_R` (right), `v_L` (left), and track width `L`, planar chassis velocity follows differential-drive forward kinematics:

```text
[ v ]   [ 1/2    1/2 ] [ v_R ]
[ ω ] = [ 1/L   -1/L ] [ v_L ]
```

Over discrete step `Δt` with wheel displacements `d_left`, `d_right`, center travel `Δs = (d_left + d_right) / 2`, and heading increment `Δθ`, `serial_bridge.py` (`compute_odometry_step`) uses **midpoint state-space integration** rather than first-order Euler integration:

```text
[ x_{t+1} ]   [ x_t ]   [ cos(θ_t + Δθ/2)   0 ] [ Δs ]
[ y_{t+1} ] = [ y_t ] + [ sin(θ_t + Δθ/2)   0 ] [ Δθ ]
[ θ_{t+1} ]   [ θ_t ]   [       0           1 ]

qz = sin(θ_{t+1} / 2),   qw = cos(θ_{t+1} / 2)
```

Evaluating heading at the interval midpoint `θ_t + Δθ/2` eliminates the rapid pose drift observed with standard Euler integration (`cos(θ_t)`, `sin(θ_t)`) during tight corridor turns and in-place rotations before converting yaw to a planar ROS 2 quaternion.

### 2.2 Encoder Resolution & Calibration Divergence Across Iterations

Linear travel per quadrature tick is `m/tick = (2πr) / N`. Three calibration parameter sets appear across project artifacts and are documented transparently rather than silently unified:

| Artifact | Wheel Radius `r` | Wheelbase `L` | Ticks / Rev `N` | Resolution (`m/tick`) | Heading Sign (`Δθ`) | Odom Topic |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| Early report & Appendix C | `0.04 m` | `0.18 m` | `6500` | `0.03867 mm` | `(d_right - d_left) / L` | `wheel/odom` |
| Robot URDF (`wheel.xacro`) | `0.04 m` | `0.20 m` (`y = ±0.10 m`) | — | — | — | — |
| Archived `serial_bridge.py` | `0.04 m` | `0.36 m` (empirical turn scale) | `7000` | `0.03590 mm` | `(d_left - d_right) / L` | `/odom` |

### 2.3 Hardware ISRs, Velocity-Form Control Loop & Safety Watchdog

#### Hardware `CHANGE` Interrupts & Atomic Reads
Early polling loops missed quadrature ticks at operating motor RPM. Channel A lines (`enc1A` on `D2`/`INT4` and `enc2A` on `D18`/`INT3`) were bound to hardware `CHANGE` interrupts (`encoder1ISR`, `encoder2ISR`), reading Channel B (`D3`, `D19`) for direction. Every `100 ms` (`10 Hz`), `loop()` snapshots both 32-bit counters inside a `noInterrupts()`/`interrupts()` critical section to prevent torn reads on the 8-bit AVR core.

#### Discrete Velocity-Form Integral Speed Control
Open-loop PWM caused curved trajectories under asymmetric floor friction and Li-Po pack voltage sag. Closed-loop control tracks `maxSpeed = 450 ticks / 100 ms` for forward/reverse (`W`/`X`) and `0.7 × maxSpeed = 315 ticks / 100 ms` for in-place turns (`A`/`D`) with gain `Kp = 0.8`:

```cpp
long currentSpeedA = abs(e1 - lastE1);
long currentSpeedB = abs(e2 - lastE2);
if (targetSpeedA > 0 || targetSpeedB > 0) {
  currentPWMA += (int)((targetSpeedA - currentSpeedA) * Kp);
  currentPWMB += (int)((targetSpeedB - currentSpeedB) * Kp);
} else {
  currentPWMA = 0; currentPWMB = 0;
}
currentPWMA = constrain(currentPWMA, 0, 255);
currentPWMB = constrain(currentPWMB, 0, 255);
```

> **Control-theory note:** Although the project report refers to this as a proportional controller, accumulating `Kp · error` into `currentPWM` implements a **discrete velocity-form integral controller** (`u[k] = u[k-1] + K_i · e[k]`). This formulation removes steady-state speed offset on flat surfaces while clamping cleanly to `[0, 255]` and hard-zeroing on stop.

#### Watchdog, Startup Gyro Calibration & Serial Throttling
- **1 s Safety Watchdog (`watchDogTimeout = 1000` ms):** Added after bench failures where Jetson hangs or USB disconnects caused runaway collisions. Any received serial byte refreshes `lastCommandTime`; exceeding `1000 ms` zeroes both target speeds and PWM outputs.
- **Startup `gyro.z` Bias Calibration:** `setup()` averages `100` MPU6050 `g.gyro.z` readings spaced `5 ms` apart (`0.5 s` total) to compute `gyroZ_offset` before releasing telemetry.
- **10 Hz Telemetry Throttling & Single-Byte Commands:** Unthrottled serial output overflowed the Jetson UART receive buffer; throttling telemetry to one CSV frame per `100 ms` (`O2,GX,GY,GZ,E1,E2`) stabilized ingestion, while mapping `/cmd_vel` to single ASCII bytes (`W/X/A/D/S`) kept ATmega2560 parsing overhead near zero.

## 3. State Estimation (EKF) & 2D SLAM Tuning

### 3.1 Staged Launch Sequencing & `robot_localization` EKF (`ekf.yaml`)

[`mapping.launch.py`](../ros2_ws/src/bringup/launch/mapping.launch.py) staggers startup using `TimerAction` so upstream sensors and transforms stabilize before estimation and scan matching initialize:

- **`t = 0 s`:** `robot_state_publisher`, `joint_state_publisher`, `rplidar_ros`, `arduino_bridge/serial_bridge`, and `img_proc/image_proc_label`.
- **`t = +5.0 s` (`ekf_filter_node`):** Starts after the Arduino completes its `0.5 s` gyro bias average and initial `/odom` + `/imu/data` streams settle. Runs at **`30 Hz`** (`sensor_timeout: 0.1 s`, `two_d_mode: true`, `world_frame: odom`).
- **`t = +8.0 s` (`slam_toolbox`):** Starts once `ekf_filter_node` is broadcasting a stable `odom -> base_link` transform.

| EKF Input | Topic | Fused State Variables (`ekf.yaml`) | Options & Covariance Notes |
| :--- | :--- | :--- | :--- |
| `odom0` | `/odom` | `x`, `y`, `yaw`, `vx`, `vyaw` | `odom0_relative: true`; pose populated in `serial_bridge.py`, while **`odom.twist.twist` remains zero** (known integration quirk) |
| `imu0` | `/imu/data` | `vyaw`, `ax` | `imu0_relative: true`, `imu0_remove_gravitational_acceleration: true`; manual diagonal `0.01 · I₃` covariances set in `serial_bridge.py` |

### 3.2 `slam_toolbox` Tuning Rationale (`mapper_params_online_async.yaml`)

| Parameter | Value in YAML | Engineering Rationale |
| :--- | :--- | :--- |
| `mode` | `online_async` (`mapping`) | Processes latest scans asynchronously rather than building unbounded queue lag under Jetson CPU spikes |
| `solver_plugin` | `CeresSolver` (`SPARSE_NORMAL_CHOLESKY`, `SCHUR_JACOBI`, `LEVENBERG_MARQUARDT`) | Non-linear least-squares pose-graph solver selected to bound Jetson CPU load while resisting turn-slip distortion |
| `map_update_interval` | `1.0 s` (`transform_publish_period: 0.05 s`) | Throttles occupancy-grid broadcast over WLAN DDS to save network bandwidth and limit thermal load |
| `minimum_travel_distance` / `heading` | `0.03 m` / `0.03 rad` *(report prose: `0.02`)* | Suppresses redundant pose-graph node insertion and RAM growth while the robot is stationary |
| `resolution` / `max_laser_range` | `0.05 m` / `6.0 m` (`scan_buffer_size: 10`) | 5 cm occupancy grid; capping range at `6.0 m` (below A1M8's 12 m limit) rejects noisy long-range indoor multipath |
| `correlation_search_space_dimension` | `0.5 m` (`resolution: 0.01 m`, `smear: 0.1`) | Fine scan-matching window (`distance_variance_penalty: 0.5`, `angle_variance_penalty: 1.0`, `minimum_time_interval: 0.2 s`) |
| `do_loop_closing` | `false` | Disabled in this snapshot to keep short-corridor mapping deterministic, trading off global drift correction on long loops |

## 4. Bench & Field Test Observations

| Full-Stack Live RViz2 Integration | Outdoor Cobblestone Surface Trial | Indoor Marble Surface Trial |
| :---: | :---: | :---: |
| ![Live RViz2 2D SLAM map, laser scan, URDF, and OAK-1 Lite feed](images/rviz2-fullstack-live.jpg) | ![Outdoor cobblestone mobility test](images/test-outdoor-cobblestone.jpg) | ![Indoor marble maneuverability test](images/test-indoor-marble.jpg) |
| Live `0.05 m` `/map` grid, red `/scan` alignment, URDF model, and OAK-1 Lite `person 88%` panel inside RViz2 | Early 4-wheel outdoor cobblestone trial evaluating ground clearance, TPU/TPO bumper damping, and turning drag | Indoor marble trial verifying 3-tier clearance, sensor mounting, cabling, and post-conversion turning control |

### 4.1 Indoor Cardboard-Box Corridor SLAM Run
Under keyboard teleoperation (`teleop_twist_keyboard`) over WLAN ROS 2 DDS, `rplidar_composition` (FW `1.29`, HW `7`, 12 m sensitivity mode), `ekf_filter_node`, and `slam_toolbox` mapped cardboard-box corridor walls and right-angle corners cleanly at `0.05 m` resolution while streaming live annotated camera frames to RViz2 and `rqt_image_view`.

### 4.2 OAK-1 Lite On-VPU Inference Throughput
Running standard 80-class COCO `yolov8n_coco_640x352.blob` (`conf = 0.5`, `iou = 0.5`) on the Myriad X VPU sustained **`~9.9 FPS`** (`9.86–9.92 FPS` against the configured `10 FPS` camera cap) standalone in `rqt_image_view`. Under concurrent RViz2 visualization and live 2D SLAM streaming over WLAN DDS, observed display throughput dropped to **`~2–3 FPS`** (`2.02–3.00 FPS` captured in live RViz2 screenshots).

### 4.3 3D-Printed Wheel Rim Load Ceiling (`3.5 kg`)
Progressive dead-weight stacking tests performed prior to electronics integration verified safe structural operation up to **`3.5 kg`** total load; exceeding `3.5 kg` introduced fracture risk at the 3D-printed rim-to-hub mounting joints. This constrained mass placement and motivated recommending carbon-fiber or aluminum-alloy wheel hubs/rims in future builds.

### 4.4 Surface Mobility, Motor Upgrade & Rear Caster Conversion
Trials on rough outdoor cobblestone (`test-outdoor-cobblestone.jpg`) and polished indoor marble (`test-indoor-marble.jpg`) showed that early 40 RPM motors paired with dual fixed rear passive wheels scrubbed laterally and stalled during zero-radius turns. Upgrading to **100 RPM** Faulhaber geared motors and replacing the dual rear passive wheels with a **single rear swivel caster** eliminated turning bind on both surfaces.

### 4.5 Perimeter Impact Damping
Textured flexible **TPU/TPO** front and side perimeter bumpers absorbed low-speed wall contact and attenuated chassis vibration reaching the stacked electronics decks.

## 5. Verified Code Snapshot vs. Planned Architecture

To keep repository scope transparent, the matrix below separates subsystems verified in this code snapshot from design concepts documented in the technical report or physically mounted without active firmware drivers.

| Subsystem | Verified in This Code Snapshot | Planned / Mounted-Only (Not in Code Snapshot) |
| :--- | :--- | :--- |
| **2D SLAM & Localization** | Live teleoperated `slam_toolbox` (`0.05 m` grid) + 30 Hz `robot_localization` EKF fusing `/odom` and `/imu/data` | Loop closure enabled for long multi-room loops; populated `odom.twist` linear/angular velocities |
| **Autonomous Navigation** | Reference [`nav2_params.yaml`](../ros2_ws/src/bringup/config/nav2_params.yaml) (`30 × 26 cm` footprint, `0.22 m/s` max speed) | Nav2 launch bringup, 3-state exploration FSM (`IDLE`/`WAITING_FRONTIER`/`MOVING`), frontier exploration manager |
| **Edge Object Detection** | OAK-1 Lite VPU running 80-class COCO `yolov8n_coco_640x352.blob`, publishing `RELIABLE` annotated `CompressedImage` | Custom 3-class underground model (`person` / `critical obstacle` / `exit`), `/detected_objects` topic, `BEST_EFFORT` QoS, `≥85%` emergency stop interrupt |
| **Low-Level Control & Sensing** | Quadrature encoder `CHANGE` ISRs, 10 Hz velocity-form speed loop, 1 s watchdog, MPU6050 IMU, Gravity AO2 O₂ over I2C | Continuous serial velocity scaling (replacing discrete `W/X/A/D/S` bytes); automated O₂ threshold abort |
| **Power Telemetry & Comms** | Bench-verified `12 V`/`5 V` `LM2596`/`MP1584EN` rails; INA219 wired on I2C; E220-400T30D LoRa mounted on chassis | INA219 firmware driver & `<30%` SoC dynamic energy-saving mode; E220 433 MHz LoRa UART telemetry driver |
| **Electrical Safety** | `1000 ms` firmware serial command watchdog | Inline main fuse, active BMS low-voltage cutoff, physical hardware E-stop switch |
