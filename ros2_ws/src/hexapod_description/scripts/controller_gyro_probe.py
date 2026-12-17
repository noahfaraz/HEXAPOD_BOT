#!/usr/bin/env python3
"""Probe Linux controller devices for possible gyro/IMU access."""

import glob
import os
import select
import struct
import time


EVENT_STRUCT = struct.Struct("llHHI")
EV_ABS = 0x03
EV_KEY = 0x01

ABS_NAMES = {
    0x00: "ABS_X",
    0x01: "ABS_Y",
    0x02: "ABS_Z",
    0x03: "ABS_RX",
    0x04: "ABS_RY",
    0x05: "ABS_RZ",
    0x06: "ABS_THROTTLE",
    0x07: "ABS_RUDDER",
    0x08: "ABS_WHEEL",
    0x09: "ABS_GAS",
    0x0A: "ABS_BRAKE",
    0x10: "ABS_HAT0X",
    0x11: "ABS_HAT0Y",
    0x28: "ABS_MISC",
}

MOTION_HINTS = {"ABS_Z", "ABS_RX", "ABS_RY", "ABS_RZ", "ABS_MISC"}


def input_devices():
    path = "/proc/bus/input/devices"
    if not os.path.exists(path):
        return []

    devices = []
    current = []
    with open(path, "r", encoding="utf-8", errors="replace") as handle:
        for line in handle:
            if line.strip():
                current.append(line.rstrip())
            elif current:
                devices.append(current)
                current = []
    if current:
        devices.append(current)
    return devices


def print_devices():
    devices = input_devices()
    if not devices:
        print("No Linux input device metadata found.")
        return

    print("Linux input devices:")
    for index, device in enumerate(devices, start=1):
        name = "unknown"
        handlers = ""
        for line in device:
            if line.startswith("N: Name="):
                name = line.split("=", 1)[1].strip().strip('"')
            if line.startswith("H: Handlers="):
                handlers = line.split("=", 1)[1].strip()
        print(f"  {index}. {name} [{handlers}]")


def list_nodes():
    nodes = []
    for pattern in ("/dev/input/js*", "/dev/input/event*", "/dev/hidraw*"):
        nodes.extend(sorted(glob.glob(pattern)))
    print("Device nodes:")
    if not nodes:
        print("  none")
    for node in nodes:
        print(f"  {node}")
    return nodes


def read_event_device(path, seconds):
    seen_abs = {}
    try:
        fd = os.open(path, os.O_RDONLY | os.O_NONBLOCK)
    except PermissionError:
        print(f"{path}: permission denied. Try: sudo {__file__}")
        return
    except OSError as exc:
        print(f"{path}: cannot open ({exc})")
        return

    print(f"\nWatching {path} for {seconds:.1f}s. Tilt/move the controller now...")
    deadline = time.monotonic() + seconds
    try:
        while time.monotonic() < deadline:
            readable, _, _ = select.select([fd], [], [], 0.1)
            if not readable:
                continue
            try:
                data = os.read(fd, EVENT_STRUCT.size * 64)
            except BlockingIOError:
                continue
            for offset in range(0, len(data) - EVENT_STRUCT.size + 1, EVENT_STRUCT.size):
                _, _, event_type, code, value = EVENT_STRUCT.unpack_from(data, offset)
                if event_type == EV_ABS:
                    name = ABS_NAMES.get(code, f"ABS_{code}")
                    seen_abs[name] = value
                elif event_type == EV_KEY and value:
                    print(f"  key/button code {code} pressed")
    finally:
        os.close(fd)

    if not seen_abs:
        print(f"{path}: no absolute axis events observed.")
        return

    names = ", ".join(f"{name}={value}" for name, value in sorted(seen_abs.items()))
    hints = sorted(name for name in seen_abs if name in MOTION_HINTS)
    print(f"{path}: observed absolute axes: {names}")
    if hints:
        print(f"{path}: possible motion/gyro-related axes: {', '.join(hints)}")


def main():
    print_devices()
    nodes = list_nodes()

    event_nodes = [node for node in nodes if "/event" in node]
    hidraw_nodes = [node for node in nodes if "/hidraw" in node]
    if hidraw_nodes:
        print("\nhidraw nodes are present. Some PlayStation gyro data may require HID decoding.")

    if not event_nodes:
        print("\nNo /dev/input/event* nodes are visible, so ROS cannot read controller IMU through evdev yet.")
        print("Attach the controller to WSL with usbipd, then rerun this probe.")
        return

    for node in event_nodes:
        read_event_device(node, 4.0)


if __name__ == "__main__":
    main()
