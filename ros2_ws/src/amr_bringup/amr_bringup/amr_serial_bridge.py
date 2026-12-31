#!/usr/bin/env python3
import math
import struct
import time
import serial

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, TransformStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from std_srvs.srv import Trigger
from tf2_ros import TransformBroadcaster

TELEMETRY_FMT = '<Iii10fB'   # ts_ms, enc_l, enc_r, 10 floats (quat, gyro, accel), imu_valid
TELEMETRY_SIZE = 56          # 2 header + 53 payload + 1 crc8
CMD_FMT = '<2sffB'            # header, vel_l, vel_r, flags
CMD_SIZE = 12                # 11 payload + 1 crc8


def crc8(data: bytes) -> int:
    crc = 0x00
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = ((crc << 1) ^ 0x31) & 0xFF if (crc & 0x80) else (crc << 1) & 0xFF
    return crc


class AmrSerialBridge(Node):
    def __init__(self):
        super().__init__('amr_serial_bridge')

        # Hardware & Kinematic Parameters
        self.declare_parameter('serial_port', '/dev/esp32_amr')
        self.declare_parameter('baud_rate', 460800)
        self.declare_parameter('wheel_diameter', 0.100)  # 100 mm
        self.declare_parameter('ticks_per_rev', 540)     # 540 quadrature ticks/rev
        self.declare_parameter('track_width', 0.420)     # 380 mm
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('imu_frame', 'imu_link')
        self.declare_parameter('publish_tf', False)      # False when EKF publishes odom -> base_link

        self.port_name = self.get_parameter('serial_port').value
        self.baud_rate = int(self.get_parameter('baud_rate').value)
        wheel_dia = float(self.get_parameter('wheel_diameter').value)
        ticks_rev = float(self.get_parameter('ticks_per_rev').value)
        self.track_width = float(self.get_parameter('track_width').value)
        self.odom_frame = self.get_parameter('odom_frame').value
        self.base_frame = self.get_parameter('base_frame').value
        self.imu_frame = self.get_parameter('imu_frame').value
        self.publish_tf = bool(self.get_parameter('publish_tf').value)

        self.meters_per_tick = (math.pi * wheel_dia) / ticks_rev

        # Serial State
        self.ser = None
        self.rx_buffer = bytearray()
        self.last_reconnect_attempt = 0.0
        self.connect_serial()

        # Odometry State
        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0
        self.prev_enc_l = None
        self.prev_enc_r = None
        self.prev_esp_ms = None
        self.pending_reset_pulses = 0

        # Command State
        self.target_v = 0.0
        self.target_w = 0.0
        self.last_cmd_vel_time = time.monotonic()

        # ROS 2 Interfaces
        self.odom_pub = self.create_publisher(Odometry, '/odom', 20)
        self.imu_pub = self.create_publisher(Imu, '/imu/data', 20)
        self.tf_broadcaster = TransformBroadcaster(self)

        self.cmd_sub = self.create_subscription(Twist, '/cmd_vel', self.cmd_vel_callback, 10)
        self.reset_srv = self.create_service(Trigger, '/reset_odom', self.reset_odom_callback)

        # Timers: 100 Hz serial RX poll, 25 Hz command TX heartbeat
        self.create_timer(0.01, self.poll_serial_rx)
        self.create_timer(0.04, self.send_command_tx)

        self.get_logger().info(
            f'AMR Serial Bridge ready | Port: {self.port_name} @ {self.baud_rate} | '
            f'Wheel: {wheel_dia*1000:.0f}mm, Ticks: {ticks_rev:.0f}, Track: {self.track_width*1000:.0f}mm, '
            f'Publish TF: {self.publish_tf}'
        )

    def connect_serial(self):
        now = time.monotonic()
        if now - self.last_reconnect_attempt < 1.0:
            return
        self.last_reconnect_attempt = now

        try:
            ser = serial.Serial(
                self.port_name,
                self.baud_rate,
                timeout=0.005,
                dsrdtr=False,
                rtscts=False
            )
            # Clear DTR/RTS so Linux does not hold the ESP32 auto-reset circuit low
            ser.dtr = False
            ser.rts = False
            time.sleep(0.05)
            ser.reset_input_buffer()

            self.ser = ser
            self.rx_buffer.clear()
            self.prev_enc_l = None
            self.prev_enc_r = None
            self.prev_esp_ms = None
            self.get_logger().info(f'Connected to ESP32 on {self.port_name} @ {self.baud_rate} baud')
        except serial.SerialException as e:
            self.ser = None
            self.get_logger().warn(f'Waiting for ESP32 on {self.port_name}: {e}', throttle_duration_sec=5.0)

    def cmd_vel_callback(self, msg: Twist):
        self.target_v = float(msg.linear.x)
        self.target_w = float(msg.angular.z)
        self.last_cmd_vel_time = time.monotonic()

    def reset_odom_callback(self, request, response):
        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0
        self.prev_enc_l = None
        self.prev_enc_r = None
        self.pending_reset_pulses = 3
        response.success = True
        response.message = 'Odometry and ESP32 encoders/yaw reset.'
        self.get_logger().info(response.message)
        return response

    def send_command_tx(self):
        if self.ser is None:
            self.connect_serial()
            return

        # Zero velocity if /cmd_vel has been silent for > 0.5 s
        if time.monotonic() - self.last_cmd_vel_time > 0.5:
            v = 0.0
            w = 0.0
        else:
            v = self.target_v
            w = self.target_w

        vel_l = v - (w * self.track_width * 0.5)
        vel_r = v + (w * self.track_width * 0.5)

        flags = 0x00
        if self.pending_reset_pulses > 0:
            flags |= 0x02
            self.pending_reset_pulses -= 1

        payload = struct.pack(CMD_FMT, b'\xAA\x55', vel_l, vel_r, flags)
        packet = payload + bytes([crc8(payload)])

        try:
            self.ser.write(packet)
        except serial.SerialException as e:
            self.get_logger().error(f'Serial write error: {e}')
            self.ser.close()
            self.ser = None

    def poll_serial_rx(self):
        if self.ser is None:
            return

        try:
            waiting = self.ser.in_waiting
            if waiting > 0:
                self.rx_buffer.extend(self.ser.read(waiting))
        except serial.SerialException as e:
            self.get_logger().error(f'Serial read error: {e}')
            self.ser.close()
            self.ser = None
            return

        while len(self.rx_buffer) >= TELEMETRY_SIZE:
            if self.rx_buffer[0] != 0xAA or self.rx_buffer[1] != 0x55:
                self.rx_buffer.pop(0)
                continue

            frame = bytes(self.rx_buffer[:TELEMETRY_SIZE])
            if crc8(frame[:-1]) != frame[-1]:
                self.rx_buffer.pop(0)
                continue

            del self.rx_buffer[:TELEMETRY_SIZE]
            self.process_telemetry_frame(frame)

    def process_telemetry_frame(self, frame: bytes):
        (ts_ms, enc_l, enc_r,
         qi, qj, qk, qr,
         gx, gy, gz,
         ax, ay, az,
         imu_valid) = struct.unpack(TELEMETRY_FMT, frame[2:-1])

        now_ros = self.get_clock().now().to_msg()

        # First packet initializes baseline encoder counts
        if self.prev_enc_l is None or self.prev_esp_ms is None:
            self.prev_enc_l = enc_l
            self.prev_enc_r = enc_r
            self.prev_esp_ms = ts_ms
            return

        # Handle uint32_t millisecond wrap-around cleanly
        dt_ms = (ts_ms - self.prev_esp_ms) & 0xFFFFFFFF
        if dt_ms == 0 or dt_ms > 2000:
            self.prev_enc_l = enc_l
            self.prev_enc_r = enc_r
            self.prev_esp_ms = ts_ms
            return

        dt = dt_ms * 0.001
        d_left = (enc_l - self.prev_enc_l) * self.meters_per_tick
        d_right = (enc_r - self.prev_enc_r) * self.meters_per_tick

        self.prev_enc_l = enc_l
        self.prev_enc_r = enc_r
        self.prev_esp_ms = ts_ms

        # Differential drive midpoint integration
        d_center = 0.5 * (d_right + d_left)
        d_theta = (d_right - d_left) / self.track_width

        mid_theta = self.theta + 0.5 * d_theta
        self.x += d_center * math.cos(mid_theta)
        self.y += d_center * math.sin(mid_theta)
        self.theta = math.atan2(math.sin(self.theta + d_theta), math.cos(self.theta + d_theta))

        vx = d_center / dt
        vth = d_theta / dt

        qz = math.sin(self.theta * 0.5)
        qw = math.cos(self.theta * 0.5)

        # Publish /odom
        odom = Odometry()
        odom.header.stamp = now_ros
        odom.header.frame_id = self.odom_frame
        odom.child_frame_id = self.base_frame

        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.position.z = 0.0
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw

        odom.pose.covariance[0] = 0.01   # x
        odom.pose.covariance[7] = 0.01   # y
        odom.pose.covariance[35] = 0.03  # yaw

        odom.twist.twist.linear.x = vx
        odom.twist.twist.angular.z = vth
        odom.twist.covariance[0] = 0.01
        odom.twist.covariance[35] = 0.03
        self.odom_pub.publish(odom)

        # Optional direct TF (disabled by default when EKF is active)
        if self.publish_tf:
            tf_msg = TransformStamped()
            tf_msg.header.stamp = now_ros
            tf_msg.header.frame_id = self.odom_frame
            tf_msg.child_frame_id = self.base_frame
            tf_msg.transform.translation.x = self.x
            tf_msg.transform.translation.y = self.y
            tf_msg.transform.translation.z = 0.0
            tf_msg.transform.rotation.z = qz
            tf_msg.transform.rotation.w = qw
            self.tf_broadcaster.sendTransform(tf_msg)

        # Publish /imu/data only when BNO085 stream is valid
        if imu_valid == 1:
            imu_msg = Imu()
            imu_msg.header.stamp = now_ros
            imu_msg.header.frame_id = self.imu_frame
            imu_msg.orientation.x = qi
            imu_msg.orientation.y = qj
            imu_msg.orientation.z = qk
            imu_msg.orientation.w = qr
            imu_msg.orientation_covariance[0] = 0.005
            imu_msg.orientation_covariance[4] = 0.005
            imu_msg.orientation_covariance[8] = 0.005

            imu_msg.angular_velocity.x = gx
            imu_msg.angular_velocity.y = gy
            imu_msg.angular_velocity.z = gz
            imu_msg.angular_velocity_covariance[0] = 0.002
            imu_msg.angular_velocity_covariance[4] = 0.002
            imu_msg.angular_velocity_covariance[8] = 0.002

            imu_msg.linear_acceleration.x = ax
            imu_msg.linear_acceleration.y = ay
            imu_msg.linear_acceleration.z = az
            imu_msg.linear_acceleration_covariance[0] = 0.05
            imu_msg.linear_acceleration_covariance[4] = 0.05
            imu_msg.linear_acceleration_covariance[8] = 0.05
            self.imu_pub.publish(imu_msg)


def main(args=None):
    rclpy.init(args=args)
    node = AmrSerialBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node.ser and node.ser.is_open:
            payload = struct.pack(CMD_FMT, b'\xAA\x55', 0.0, 0.0, 0x01)
            node.ser.write(payload + bytes([crc8(payload)]))
            node.ser.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
