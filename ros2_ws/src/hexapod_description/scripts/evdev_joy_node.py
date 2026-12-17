#!/usr/bin/env python3
"""Publish sensor_msgs/Joy from a Linux evdev event device.

This is a WSL-friendly fallback for controllers that expose /dev/input/event*
but not /dev/input/js*. It targets the common DualSense evdev mapping.
"""

import errno
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Joy

try:
    from evdev import InputDevice, ecodes, list_devices
except ImportError:  # pragma: no cover - handled at runtime on the robot laptop
    InputDevice = None
    ecodes = None
    list_devices = None


AXIS_CODES = [
    "ABS_X",
    "ABS_Y",
    "ABS_RX",
    "ABS_RY",
    "ABS_Z",
    "ABS_RZ",
    "ABS_HAT0X",
    "ABS_HAT0Y",
]

BUTTON_CODES = [
    "BTN_SOUTH",  # Cross
    "BTN_EAST",  # Circle
    "BTN_NORTH",  # Triangle
    "BTN_WEST",  # Square
    "BTN_TL",  # L1
    "BTN_TR",  # R1
    "BTN_TL2",
    "BTN_TR2",
    "BTN_SELECT",
    "BTN_START",
    "BTN_MODE",
    "BTN_DPAD_LEFT",
    "BTN_DPAD_RIGHT",
    "BTN_DPAD_UP",
    "BTN_DPAD_DOWN",
]


def code_value(name):
    return getattr(ecodes, name, None)


class EvdevJoyNode(Node):
    def __init__(self):
        super().__init__("evdev_joy_node")
        self.declare_parameter("event_device", "/dev/input/event0")
        self.declare_parameter("deadzone", 0.05)
        self.declare_parameter("autorepeat_rate", 20.0)
        self.declare_parameter("device_name_contains", "DualSense")

        self.event_device = str(self.get_parameter("event_device").value)
        self.deadzone = max(0.0, min(0.95, float(self.get_parameter("deadzone").value)))
        repeat_rate = float(self.get_parameter("autorepeat_rate").value)
        self.repeat_period = 1.0 / repeat_rate if repeat_rate > 0.0 else 0.05
        self.device_name_contains = str(self.get_parameter("device_name_contains").value)

        if InputDevice is None:
            raise RuntimeError("python3-evdev is required. Install with: sudo apt install python3-evdev")

        self.device = self.open_device()
        self.device.grab()
        self.publisher = self.create_publisher(Joy, "joy", 10)
        self.axis_codes = [code_value(name) for name in AXIS_CODES]
        self.button_codes = [code_value(name) for name in BUTTON_CODES]
        self.axis_info = {}
        self.axes = [0.0] * len(self.axis_codes)
        self.buttons = [0] * len(self.button_codes)
        self.last_publish = 0.0

        capabilities = self.device.capabilities(absinfo=True)
        for code, absinfo in capabilities.get(ecodes.EV_ABS, []):
            self.axis_info[code] = absinfo
            if code in self.axis_codes:
                index = self.axis_codes.index(code)
                self.axes[index] = self.normalize_axis(code, self.device.absinfo(code).value)

        self.get_logger().info(
            f"Publishing /joy from {self.device.path}: {self.device.name}"
        )
        self.timer = self.create_timer(0.002, self.poll)

    def open_device(self):
        if self.event_device:
            return InputDevice(self.event_device)

        needle = self.device_name_contains.lower()
        for path in list_devices():
            device = InputDevice(path)
            if needle in device.name.lower():
                return device
        raise RuntimeError("No matching evdev controller found.")

    def normalize_axis(self, code, value):
        info = self.axis_info.get(code)
        if info is None:
            return 0.0

        if code in (code_value("ABS_HAT0X"), code_value("ABS_HAT0Y")):
            normalized = float(value)
        else:
            center = (info.max + info.min) / 2.0
            span = max(1.0, (info.max - info.min) / 2.0)
            normalized = (float(value) - center) / span

        normalized = max(-1.0, min(1.0, normalized))
        if abs(normalized) <= self.deadzone:
            return 0.0
        return normalized

    def poll(self):
        try:
            events = self.device.read()
        except BlockingIOError:
            events = []
        except OSError as exc:
            if exc.errno in (errno.EAGAIN, errno.EWOULDBLOCK):
                events = []
            else:
                raise

        for event in events:
            if event.type == ecodes.EV_ABS and event.code in self.axis_codes:
                self.axes[self.axis_codes.index(event.code)] = self.normalize_axis(
                    event.code, event.value
                )
            elif event.type == ecodes.EV_KEY and event.code in self.button_codes:
                self.buttons[self.button_codes.index(event.code)] = 1 if event.value else 0

        now = time.monotonic()
        if now - self.last_publish >= self.repeat_period:
            self.publish_joy()
            self.last_publish = now

    def publish_joy(self):
        msg = Joy()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.axes = list(self.axes)
        msg.buttons = list(self.buttons)
        self.publisher.publish(msg)

    def destroy_node(self):
        try:
            self.device.ungrab()
        except OSError:
            pass
        super().destroy_node()


def main():
    rclpy.init()
    node = EvdevJoyNode()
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
