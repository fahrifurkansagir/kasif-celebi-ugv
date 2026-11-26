# Kaşif Çelebi — Underground Mapping & Exploration UGV

Kaşif Çelebi is a three-tier differential-drive unmanned ground vehicle built for GPS-denied indoor mapping, localization, and edge visual detection. It pairs an NVIDIA Jetson Orin Nano running ROS 2 Humble (`slam_toolbox`, `robot_localization` EKF, and Luxonis DepthAI) with a Mini Arduino Mega Pro handling quadrature encoder feedback, IMU/oxygen sensing, and H-bridge motor control over USB serial.

| Physical Prototype | Live RViz2 2D LiDAR SLAM | OAK-1 Lite VPU Detection |
| :---: | :---: | :---: |
| ![Kaşif Çelebi 3-tier UGV chassis](docs/images/robot-chassis.jpg) | ![RViz2 2D occupancy grid map from slam_toolbox](docs/images/rviz2-slam-demo.jpg) | ![OAK-1 Lite YOLOv8n detection via rqt_image_view](docs/images/oak1-vpu-detection.jpg) |
| 3-tier chassis with RPLIDAR A1M8, Jetson Orin Nano, OAK-1 Lite, AO2 O₂ sensor, and TPU bumpers | Online async 2D occupancy grid (`/map`, 0.05 m resolution), `/scan`, and URDF model in RViz2 | On-device Myriad X VPU YOLOv8n inference (`~9.9 FPS` standalone) on `/oak/rgb/image_processed/compressed` |

## System Architecture

```mermaid
flowchart LR
    subgraph Upper["Upper Brain — Jetson Orin Nano (ROS 2 Humble)"]
        LIDAR["RPLIDAR A1M8 (USB)"] -->|"/scan"| SLAM["slam_toolbox (online_async)"]
        OAK["OAK-1 Lite VPU (USB 3.0)"] -->|"YOLOv8n .blob"| IMG["img_proc"]
        IMG -->|"/oak/rgb/image_processed/compressed"| RVIZ["Operator / RViz2 (WLAN DDS)"]
        BRIDGE["arduino_bridge (serial_bridge)"] -->|"/odom, /imu/data"| EKF["robot_localization (ekf_node, 30 Hz)"]
        BRIDGE -->|"/oxygen"| RVIZ
        EKF -->|"TF: odom -> base_link"| SLAM
        SLAM -->|"/map, TF: map -> odom"| RVIZ
        TELEOP["teleop_twist_keyboard"] -->|"/cmd_vel"| BRIDGE
    end

    subgraph Lower["Lower Brain — Mini Arduino Mega Pro (ATmega2560)"]
        MCU["10 Hz Control Loop & 1 s Watchdog"]
        MPU["MPU6050 IMU (I2C D20/D21)"] --> MCU
        O2["DFRobot AO2 O2 Sensor (I2C D20/D21)"] --> MCU
        ENC["2x Faulhaber Encoders (D2/D3, D18/D19)"] --> MCU
        MCU -->|"PWM + Dir (D5-D11)"| DRV["TB6612FNG Dual H-Bridge"]
        DRV --> MOT["2x 12 V Geared DC Motors"]
    end

    BRIDGE <-->|"USB Serial 115200 baud (W/A/S/D/X | O2,GX,GY,GZ,E1,E2)"| MCU
```

## Hardware & Software Overview

- **Compute & Perception:** NVIDIA Jetson Orin Nano (8 GB) running Ubuntu and ROS 2 Humble; SLAMTEC RPLIDAR A1M8 (360° 2D laser scanner, 0.15–12 m); Luxonis OAK-1 Lite RGB camera running YOLOv8n on its Intel Movidius Myriad X VPU to keep Jetson CPU load low during SLAM.
- **Low-Level Control & Sensing:** Mini Arduino Mega Pro (`ATmega2560`) connected over `/dev/arduino` at `115200` baud; MPU6050 6-axis IMU and DFRobot Gravity AO2 electrochemical oxygen sensor on I2C; TB6612FNG dual H-bridge driving two 12 V Faulhaber geared DC motors with quadrature encoders and a 1 s serial command watchdog.
- **Power:** 4S1P 7000 mAh Li-Po pack (14.8 V nominal, 103.6 Wh) feeding 12 V and 5 V buck rails (LM2596 / MP1584EN); estimated 50–70 W load (~60 W average, ~1.5–2 h runtime).
- **Hardware Reference:** Complete BOM, verified Arduino Mega Pro pinout, power budget, serial wire protocol, and mechanical test findings are documented in [`docs/hardware-architecture.md`](docs/hardware-architecture.md).

## Repository Layout & ROS 2 Interface

| Path | Role |
| :--- | :--- |
| [`firmware/arduino_mega_controller/`](firmware/arduino_mega_controller/) | Arduino Mega Pro C++ firmware (`arduino_mega_controller.ino`): encoder ISRs, 10 Hz speed loop, 1 s watchdog, MPU6050 + AO2 telemetry |
| [`ros2_ws/src/arduino_bridge/`](ros2_ws/src/arduino_bridge/) | `serial_bridge` node translating `/cmd_vel` to UART drive bytes and publishing `/odom`, `/imu/data`, and `/oxygen` |
| [`ros2_ws/src/bringup/`](ros2_ws/src/bringup/) | `mapping.launch.py`, `sensors.launch.py`, and configuration YAMLs (`ekf.yaml`, `mapper_params_online_async.yaml`, `nav2_params.yaml`) |
| [`ros2_ws/src/description/`](ros2_ws/src/description/) | Modular Xacro/URDF robot description (`kasif_celebi.urdf.xacro` and link/sensor includes) |
| [`ros2_ws/src/img_proc/`](ros2_ws/src/img_proc/) | DepthAI OAK-1 Lite nodes (`image_proc` for person-only overlay; `image_proc_label` for 10 filtered COCO classes) |
| [`scripts/99-kasif-celebi.rules`](scripts/99-kasif-celebi.rules) | Commented Linux udev rules template creating persistent `/dev/arduino` and `/dev/rplidar` symlinks |
| [`tests/`](tests/) | Host-runnable unit tests for serial parsing, drive-command mapping, differential-drive odometry, and workspace integrity |
| [`docs/hardware-architecture.md`](docs/hardware-architecture.md) | 3-tier hardware BOM, pinout, power distribution, serial wire protocol, and mechanical notes |

| Topic / TF | Type / Frames | Producer | Notes |
| :--- | :--- | :--- | :--- |
| `/scan` | `sensor_msgs/LaserScan` | `rplidar_ros` | 360° 2D scan (`laser_frame`) |
| `/cmd_vel` | `geometry_msgs/Twist` | Teleop / operator | Subscribed by `serial_bridge`; mapped to `W/A/S/D/X` |
| `/odom` | `nav_msgs/Odometry` | `arduino_bridge` | Midpoint encoder odometry (`odom` -> `base_link`, 10 Hz) |
| `/imu/data` | `sensor_msgs/Imu` | `arduino_bridge` | MPU6050 accel X/Y + bias-zeroed gyro Z (`imu_link`, 10 Hz) |
| `/oxygen` | `std_msgs/Float32` | `arduino_bridge` | Ambient O₂ concentration (%) from Gravity AO2 (10 Hz) |
| `/oak/rgb/image_processed/compressed` | `sensor_msgs/CompressedImage` | `img_proc` | Annotated 640×352 JPEG (quality 60, `RELIABLE`, `KEEP_LAST(1)`) |
| `/map` | `nav_msgs/OccupancyGrid` | `slam_toolbox` | 0.05 m occupancy grid, 6.0 m max range, CeresSolver |
| TF tree | `map -> odom -> base_link` | `slam_toolbox`, `ekf_node`, `robot_state_publisher` | Static sensor transforms (`laser_frame`, `imu_link`, `camera_frame`) from URDF |

## Build & Run

Target runtime environment is **Ubuntu + ROS 2 Humble** on an NVIDIA Jetson Orin Nano (verified on hardware; not CI-built in a ROS container here).

### 1. Target Prerequisites (Jetson Orin Nano / ROS 2 Humble)

Install external ROS 2 and Python dependencies (not vendored in this repository):

```bash
sudo apt install ros-humble-robot-localization ros-humble-slam-toolbox \
  ros-humble-robot-state-publisher ros-humble-joint-state-publisher \
  ros-humble-xacro ros-humble-teleop-twist-keyboard python3-serial
pip install depthai opencv-python numpy
```

Also clone [`rplidar_ros`](https://github.com/Slamtec/rplidar_ros) (`ros2` branch) into `ros2_ws/src/` (or install from apt), flash `firmware/arduino_mega_controller/arduino_mega_controller.ino` to the Arduino Mega Pro (requires `Adafruit_MPU6050`, `Adafruit_Sensor`, and `DFRobot_EOxygenSensor`), and place a compiled DepthAI YOLOv8n COCO `.blob` at `~/kasif_celebi_ws/models/yolov8n_coco_640x352.blob` (or override the `model_path` ROS 2 parameter).

Install the udev rules so `/dev/arduino` and `/dev/rplidar` stay consistent across reboots (check your USB-UART VID/PIDs per the comments in [`scripts/99-kasif-celebi.rules`](scripts/99-kasif-celebi.rules)):

```bash
sudo cp scripts/99-kasif-celebi.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules && sudo udevadm trigger
```

### 2. Build & Launch Mapping Stack

```bash
cd ros2_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash

# Full mapping stack (URDF, RPLIDAR, Arduino bridge, OAK-1 Lite, EKF @ +5 s, SLAM @ +8 s)
ros2 launch bringup mapping.launch.py
```

For manual driving over the same ROS domain:

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

To run sensors and EKF without `slam_toolbox`, use `ros2 launch bringup sensors.launch.py` (uses `image_proc` and `/dev/ttyUSB1` by default).

### 3. Host Off-Target Unit Tests

Pure-Python telemetry parsing, command mapping, differential-drive kinematics, and workspace/config integrity checks run on any Python 3 host without ROS 2 installed:

```bash
pytest tests/ -v
# or without pytest:
python -m unittest discover -s tests -v
```

## Observed Performance & Known Limitations

- **Vision Model & Measured Frame Rate:** The archived `img_proc` nodes run a standard 80-class COCO `yolov8n_coco_640x352.blob` (`conf=0.5`, `iou=0.5`) rather than a custom domain-trained model, and publish annotated JPEG frames only (no structured detection-array topic). On hardware, standalone VPU inference measured **~9.9 FPS** (`9.86–9.91 FPS` at the 10 FPS camera cap), dropping to **~2–3 FPS** under concurrent RViz2 + SLAM streaming over WLAN DDS.
- **Unimplemented Snapshot Scope:** `bringup/config/nav2_params.yaml` is included for reference, while autonomous frontier exploration launch/state-machine nodes are not implemented in this snapshot; indoor 2D SLAM runs were executed under keyboard teleoperation. An Ebyte E220-400T30D LoRa transceiver and an INA219 current/voltage monitor are physically wired on the platform, but their drivers are not integrated into `arduino_mega_controller.ino`.
- **Serial Protocol & Odometry Quirks:**
  - In `arduino_mega_controller.ino`, MPU6050 linear acceleration X/Y is emitted under the keys `GX`/`GY` while bias-corrected gyro yaw rate Z is emitted under `GZ`; `serial_bridge.py` parses them back into `linear_acceleration.x/y` and `angular_velocity.z`.
  - `/cmd_vel` commands are discretized to five fixed-setpoint bytes (`W`, `X`, `A`, `D`, `S`); velocity magnitudes are not scaled continuously.
  - `serial_bridge.py` publishes `/odom` pose (`wheel_radius = 0.04 m`, `wheel_base = 0.36 m`, `7000` ticks/rev) while leaving `odom.twist` at zero, whereas `ekf.yaml` enables `odom0` `vx` and `vyaw` alongside `x`, `y`, and `yaw`.
  - `mapper_params_online_async.yaml` runs with `do_loop_closing: false` and `max_laser_range: 6.0 m`.
- **Mechanical Findings:** Load testing of the 3D-printed wheel rims showed safe operation up to **3.5 kg** total load with fracture risk above that threshold. Early 40 RPM motors struggled with in-place turns due to rear passive wheel drag, prompting higher-RPM motors and conversion of the dual rear passive wheels to a single caster wheel.

## Context & Team

Originally developed as an Electrical & Electronics Engineering undergraduate capstone project at Zonguldak Bülent Ecevit University (2025–2026), advised by Assoc. Prof. Dr. Aytaç Altan.

**Authors:** Fahri Furkan Sağır ([@fahrifurkansagir](https://github.com/fahrifurkansagir)), Enes Taha Bayram, Başar Kaya, and Selahattin Bilal Şirin.

Licensed under the **Apache License 2.0** ([`LICENSE`](LICENSE)). Redistributions and derivative works must retain the attribution file [`NOTICE`](NOTICE) per Apache-2.0 Section 4(d).
