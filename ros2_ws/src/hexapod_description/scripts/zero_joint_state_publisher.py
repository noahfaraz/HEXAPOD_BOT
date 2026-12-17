#!/usr/bin/env python3
"""Publish a neutral joint state so RViz/Gazebo can resolve all robot links."""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState


class ZeroJointStatePublisher(Node):
    def __init__(self):
        super().__init__("zero_joint_state_publisher")
        self.publisher = self.create_publisher(JointState, "joint_states", 10)
        self.joint_names = []
        for leg in range(1, 7):
            self.joint_names.extend(
                [
                    f"coxa_joint_{leg}",
                    f"femur_joint_{leg}",
                    f"tibia_joint_{leg}",
                ]
            )
        self.timer = self.create_timer(0.05, self.publish_state)

    def publish_state(self):
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = self.joint_names
        msg.position = [0.0] * len(self.joint_names)
        self.publisher.publish(msg)


def main():
    rclpy.init()
    node = ZeroJointStatePublisher()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
