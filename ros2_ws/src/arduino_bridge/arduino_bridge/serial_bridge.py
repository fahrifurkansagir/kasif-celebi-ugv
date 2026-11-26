#!/usr/bin/env python3

import math
from typing import Dict, Optional, Tuple

try:
    import serial
except ImportError:  # pragma: no cover - runtime dependency on target host
    serial = None

try:
    import rclpy
    from rclpy.node import Node
    from std_msgs.msg import Float32
    from sensor_msgs.msg import Imu
    from nav_msgs.msg import Odometry
    from geometry_msgs.msg import Twist
except ImportError:  # pragma: no cover - allows unit testing pure helpers without ROS 2
    rclpy = None
    Node = object
    Float32 = None
    Imu = None
    Odometry = None
    Twist = None


DEFAULT_WHEEL_RADIUS = 0.04
DEFAULT_WHEEL_BASE = 0.36
DEFAULT_ENCODER_TICKS_PER_REV = 7000


def twist_to_command(linear_x: float, angular_z: float) -> str:
    """Map continuous Twist velocity fields to discrete Arduino drive commands."""
    if linear_x > 0.0:
        return 'W'
    if linear_x < 0.0:
        return 'X'
    if angular_z > 0.0:
        return 'A'
    if angular_z < 0.0:
        return 'D'
    return 'S'


def parse_telemetry_line(line: str) -> Optional[Dict[str, float]]:
    """Parse one 10 Hz Arduino CSV key:value telemetry frame (O2,GX,GY,GZ,E1,E2)."""
    if not line or 'O2:' not in line:
        return None

    try:
        values: Dict[str, float] = {}
        parts = line.split(',')
        for part in parts:
            if ':' in part:
                key, val = part.split(':', 1)
                values[key.strip()] = float(val.strip())
        return values if values else None
    except ValueError:
        return None


def compute_odometry_step(
    x: float,
    y: float,
    theta: float,
    d_left_ticks: int,
    d_right_ticks: int,
    wheel_radius: float = DEFAULT_WHEEL_RADIUS,
    wheel_base: float = DEFAULT_WHEEL_BASE,
    encoder_ticks_per_rev: int = DEFAULT_ENCODER_TICKS_PER_REV,
) -> Tuple[float, float, float, float, float]:
    """Integrate one differential-drive midpoint odometry step and yaw quaternion."""
    meters_per_tick = (2.0 * math.pi * wheel_radius) / encoder_ticks_per_rev
    d_left = d_left_ticks * meters_per_tick
    d_right = d_right_ticks * meters_per_tick

    d_center = (d_left + d_right) / 2.0
    d_theta = (d_left - d_right) / wheel_base

    new_x = x + d_center * math.cos(theta + d_theta / 2.0)
    new_y = y + d_center * math.sin(theta + d_theta / 2.0)
    new_theta = theta + d_theta

    qz = math.sin(new_theta / 2.0)
    qw = math.cos(new_theta / 2.0)

    return new_x, new_y, new_theta, qz, qw


class SerialBridgeNode(Node):

    def __init__(self):
        super().__init__('serial_bridge_node')

        # ---------------- SERIAL ----------------
        self.declare_parameter('port', '/dev/arduino')
        self.declare_parameter('baudrate', 115200)

        self.port = str(self.get_parameter('port').value)
        self.baudrate = int(self.get_parameter('baudrate').value)

        try:
            self.ser = serial.Serial(
                self.port,
                self.baudrate,
                timeout=1.0
            )

            self.ser.setDTR(False)
            self.ser.setRTS(False)
            self.ser.flush()

            self.get_logger().info(
                f'Seri port {self.port} ({self.baudrate} baud) başarıyla açıldı.'
            )

        except Exception as e:
            self.get_logger().error(
                f'Seri port açılamadı ({self.port}): {e}'
            )
            return

        # ---------------- SUBSCRIBER ----------------
        self.cmd_sub = self.create_subscription(
            Twist,
            '/cmd_vel',
            self.cmd_vel_callback,
            10
        )

        # ---------------- PUBLISHERS ----------------
        self.imu_pub = self.create_publisher(
            Imu,
            '/imu/data',
            10
        )

        self.odom_pub = self.create_publisher(
            Odometry,
            '/odom',
            10
        )

        self.oxygen_pub = self.create_publisher(
            Float32,
            '/oxygen',
            10
        )

        # ---------------- ROBOT STATE ----------------
        self.wheel_radius = DEFAULT_WHEEL_RADIUS
        self.wheel_base = DEFAULT_WHEEL_BASE
        self.encoder_ticks_per_rev = DEFAULT_ENCODER_TICKS_PER_REV

        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0

        self.prev_left = None
        self.prev_right = None

        self.last_time = self.get_clock().now()

        # ---------------- TIMER ----------------
        self.create_timer(0.02, self.read_serial)

    # ==========================================================
    # CMD_VEL CALLBACK
    # ==========================================================

    def cmd_vel_callback(self, msg):
        command = twist_to_command(msg.linear.x, msg.angular.z)

        try:
            self.ser.write(command.encode('utf-8'))

        except Exception as e:
            self.get_logger().error(
                f'Komut gönderme hatası: {e}'
            )

    # ==========================================================
    # SERIAL READ
    # ==========================================================

    def read_serial(self):

        if not self.ser.is_open:
            return

        try:

            if self.ser.in_waiting > 0:

                line = self.ser.readline() \
                    .decode('utf-8', errors='ignore') \
                    .strip()

                data = self.parse_line(line)

                if data is None:
                    return

                now = self.get_clock().now()

                dt = (
                    now - self.last_time
                ).nanoseconds * 1e-9

                if dt <= 0.0:
                    return

                self.publish_imu(now, data)
                self.publish_oxygen(data)
                self.update_odometry(now, dt, data)

                self.last_time = now

        except Exception as e:
            self.get_logger().error(
                f'Okuma Hatası: {e}'
            )

    # ==========================================================
    # PARSE SERIAL
    # ==========================================================

    def parse_line(self, line):
        return parse_telemetry_line(line)

    # ==========================================================
    # IMU PUBLISH
    # ==========================================================

    def publish_imu(self, stamp, data):

        imu_msg = Imu()

        imu_msg.header.stamp = stamp.to_msg()
        imu_msg.header.frame_id = 'imu_link'

        # Note: Arduino firmware transmits MPU6050 linear acceleration X/Y under
        # keys GX/GY and gyro angular velocity Z under key GZ.
        imu_msg.linear_acceleration.x = float(
            data.get('GX', 0.0)
        )

        imu_msg.linear_acceleration.y = float(
            data.get('GY', 0.0)
        )

        imu_msg.linear_acceleration.z = 0.0

        imu_msg.angular_velocity.x = 0.0
        imu_msg.angular_velocity.y = 0.0

        imu_msg.angular_velocity.z = float(
            data.get('GZ', 0.0)
        )

        imu_msg.orientation.x = 0.0
        imu_msg.orientation.y = 0.0
        imu_msg.orientation.z = 0.0
        imu_msg.orientation.w = 1.0

        imu_msg.orientation_covariance = [
            0.01, 0.0, 0.0,
            0.0, 0.01, 0.0,
            0.0, 0.0, 0.01
        ]

        imu_msg.angular_velocity_covariance = [
            0.01, 0.0, 0.0,
            0.0, 0.01, 0.0,
            0.0, 0.0, 0.01
        ]

        imu_msg.linear_acceleration_covariance = [
            0.01, 0.0, 0.0,
            0.0, 0.01, 0.0,
            0.0, 0.0, 0.01
        ]

        self.imu_pub.publish(imu_msg)

    # ==========================================================
    # OXYGEN PUBLISH
    # ==========================================================

    def publish_oxygen(self, data):

        msg = Float32()

        msg.data = float(
            data.get('O2', 0.0)
        )

        self.oxygen_pub.publish(msg)

    # ==========================================================
    # ODOMETRY
    # ==========================================================

    def update_odometry(self, stamp, dt, data):

        left_enc = int(data.get('E1', 0))
        right_enc = int(data.get('E2', 0))

        if self.prev_left is None:

            self.prev_left = left_enc
            self.prev_right = right_enc

            return

        d_left_ticks = left_enc - self.prev_left
        d_right_ticks = right_enc - self.prev_right

        self.prev_left = left_enc
        self.prev_right = right_enc

        self.x, self.y, self.theta, qz, qw = compute_odometry_step(
            self.x,
            self.y,
            self.theta,
            d_left_ticks,
            d_right_ticks,
            wheel_radius=self.wheel_radius,
            wheel_base=self.wheel_base,
            encoder_ticks_per_rev=self.encoder_ticks_per_rev,
        )

        odom = Odometry()

        odom.header.stamp = stamp.to_msg()
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'

        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y

        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw

        self.odom_pub.publish(odom)


def main(args=None):
    if rclpy is None or serial is None:
        raise RuntimeError(
            'rclpy and pyserial are required to run the serial_bridge ROS 2 node.'
        )

    rclpy.init(args=args)

    node = SerialBridgeNode()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:

        if hasattr(node, 'ser'):
            node.ser.close()

        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
