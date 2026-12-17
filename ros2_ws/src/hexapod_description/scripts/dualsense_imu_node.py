#!/usr/bin/env python3
"""Publish DualSense controller IMU readings from hidraw as sensor_msgs/Imu."""

import math
import os
import select
import struct

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu


REPORT_ID_USB_INPUT = 0x01
GYRO_SCALE_RAD_PER_SEC = math.pi / (180.0 * 1024.0)
ACCEL_SCALE_M_PER_SEC2 = 9.80665 / 8192.0


class DualSenseImuNode(Node):
    def __init__(self):
        super().__init__("dualsense_imu")
        self.declare_parameter("hidraw_device", "/dev/hidraw0")
        self.declare_parameter("frame_id", "dualsense_imu")
        self.declare_parameter("poll_hz", 250.0)
        self.declare_parameter("debug_raw", True)

        self.hidraw_device = str(self.get_parameter("hidraw_device").value)
        self.frame_id = str(self.get_parameter("frame_id").value)
        self.debug_raw = self.parameter_bool(self.get_parameter("debug_raw").value)
        poll_hz = float(self.get_parameter("poll_hz").value)
        period = 1.0 / poll_hz if poll_hz > 0.0 else 0.004

        self.publisher = self.create_publisher(Imu, "controller/imu", 10)
        self.fd = os.open(self.hidraw_device, os.O_RDONLY | os.O_NONBLOCK)
        self.timer = self.create_timer(period, self.poll)
        self.report_count = 0
        self.last_debug_time = self.get_clock().now()
        self.get_logger().info(
            f"Publishing DualSense IMU from {self.hidraw_device} on /controller/imu"
        )

    def destroy_node(self):
        if getattr(self, "fd", None) is not None:
            os.close(self.fd)
            self.fd = None
        super().destroy_node()

    def parameter_bool(self, value):
        if isinstance(value, bool):
            return value
        if isinstance(value, str):
            return value.strip().lower() in ("1", "true", "yes", "on")
        return bool(value)

    def poll(self):
        while True:
            readable, _, _ = select.select([self.fd], [], [], 0.0)
            if not readable:
                return
            try:
                report = os.read(self.fd, 64)
            except BlockingIOError:
                return
            if len(report) < 28 or report[0] != REPORT_ID_USB_INPUT:
                continue
            self.publish_report(report)

    def publish_report(self, report):
        # DualSense USB input report 0x01: signed little-endian gyro then accel.
        gyro_x, gyro_y, gyro_z = struct.unpack_from("<hhh", report, 16)
        accel_x, accel_y, accel_z = struct.unpack_from("<hhh", report, 22)

        msg = Imu()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id
        msg.orientation_covariance[0] = -1.0
        msg.angular_velocity.x = gyro_x * GYRO_SCALE_RAD_PER_SEC
        msg.angular_velocity.y = gyro_y * GYRO_SCALE_RAD_PER_SEC
        msg.angular_velocity.z = gyro_z * GYRO_SCALE_RAD_PER_SEC
        msg.linear_acceleration.x = accel_x * ACCEL_SCALE_M_PER_SEC2
        msg.linear_acceleration.y = accel_y * ACCEL_SCALE_M_PER_SEC2
        msg.linear_acceleration.z = accel_z * ACCEL_SCALE_M_PER_SEC2
        self.publisher.publish(msg)

        self.report_count += 1
        if not self.debug_raw:
            return

        now = self.get_clock().now()
        elapsed = (now - self.last_debug_time).nanoseconds / 1e9
        if elapsed < 1.0:
            return
        self.last_debug_time = now
        self.get_logger().info(
            "IMU raw "
            f"gyro=({gyro_x:+d},{gyro_y:+d},{gyro_z:+d}) "
            f"accel=({accel_x:+d},{accel_y:+d},{accel_z:+d}) "
            f"reports={self.report_count}"
        )


def main():
    rclpy.init()
    node = DualSenseImuNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
