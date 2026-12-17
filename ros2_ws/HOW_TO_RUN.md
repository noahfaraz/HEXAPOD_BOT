# Hexapod ROS 2 How To Run

This workspace contains `hexapod_description`, a ROS 2 Jazzy package for viewing the STL-backed URDF.

## Example Hardware Command

Use this shape for controller input, IMU tilt, and hardware UDP output:

```bash
cd ros2_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch hexapod_description display.launch.py start_joy:=true start_imu:=true imu_tilt_enabled:=true send_hardware:=true esp_host:=192.0.2.10
```

`192.0.2.10` is a documentation-only sample IP. Replace it with the master ESP IP printed in the Arduino Serial Monitor.

## Build

```bash
cd ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build
source install/setup.bash
```

## RViz Sim

```bash
cd ros2_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch hexapod_description display.launch.py
```

With controller input:

```bash
cd ros2_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch hexapod_description display.launch.py start_joy:=true debug_joy:=true
```

Controls:

- Right stick up/down: walk forward/backward
- Right stick left/right: strafe
- Left stick left/right: rotate
- Cross: stop/home and exit sit, calibration, tilt, or hi-wave
- Triangle: IMU tilt mode toggle when `imu_tilt_enabled:=true`; otherwise wave gait
- Square: play the hi-wave animation
- Options/Start: tripod gait
- D-pad up/down: raise/lower body stance height; default is `+10 mm`
- D-pad left: sit/stand toggle
- D-pad right: calibrated all-servos-90 mode
- Circle: ripple gait
- R1: tetrapod gait
- L1: slow mode

The default gait is wave gait (`gait=1`) because it keeps five legs planted and is the safest first hardware walking test.

If D-pad up and down are reversed on your controller:

```bash
ros2 launch hexapod_description display.launch.py start_joy:=true dpad_y_inverted:=true
```

If D-pad left/right and up/down are swapped:

```bash
ros2 launch hexapod_description display.launch.py start_joy:=true dpad_axes_swapped:=true
```

If Square does not trigger the hi-wave, get the button number from `jstest` and launch with `hi_wave_button:=<N>`.

To also move the body frame in RViz while walking:

```bash
ros2 launch hexapod_description display.launch.py start_joy:=true publish_base_tf:=true
```

When `publish_base_tf:=true`, set RViz Global Options `Fixed Frame` to `odom`.

## Gazebo Sim

Open in Gazebo Sim when `ros_gz_sim` is installed:

```bash
cd ros2_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch hexapod_description gazebo.launch.py
```

With controller input:

```bash
ros2 launch hexapod_description gazebo.launch.py start_joy:=true joy_dev:=/dev/input/js0
```

## Controller In WSL Over USB

On Windows PowerShell as Administrator, find the controller bus ID:

```powershell
usbipd list
```

Share the controller once, replacing `<BUSID>` with the bus ID from `usbipd list`:

```powershell
usbipd bind --busid <BUSID>
```

Keep a WSL terminal open, then attach the controller from a normal Windows PowerShell:

```powershell
usbipd attach --wsl --busid <BUSID>
```

Back in WSL, check that Linux sees it:

```bash
lsusb
ls /dev/input/js*
ls /dev/input/event*
ls /dev/hidraw*
sudo apt install ros-jazzy-joy joystick
jstest /dev/input/js0
```

Press buttons and sticks in `jstest`; use the matching `/dev/input/jsN` path in `joy_dev:=...`.

## Controller Gyro Check

`joy_node` only publishes controller sticks/buttons. To confirm whether WSL exposes your controller gyro, install the input tools:

```bash
sudo apt install evtest joystick python3-evdev
```

After attaching the controller to WSL with `usbipd`, run:

```bash
cd ros2_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 run hexapod_description controller_gyro_probe.py
```

Tilt/move the controller while the probe watches `/dev/input/event*`. If it reports changing motion-like axes, we can publish them as a ROS `/controller/imu` topic. If no `event*` or `hidraw*` nodes appear, WSL is not exposing the gyro yet.

For DualSense over `/dev/hidraw0`, run the experimental IMU publisher:

```bash
ros2 run hexapod_description dualsense_imu_node.py --ros-args -p hidraw_device:=/dev/hidraw0
```

In another terminal:

```bash
ros2 topic echo /controller/imu
```

To start the ROS-only body tilt test from the controller IMU:

```bash
ros2 launch hexapod_description display.launch.py start_joy:=true start_imu:=true imu_tilt_enabled:=true
```

Hold the controller level while launching; the first valid IMU sample becomes neutral. Tilt mode starts inactive. Press Triangle once to enter tilt mode and Triangle again to exit. While active, walking and other motion controls are suppressed, and exiting levels the body back to the straight wakeup/home pose. The default tilt setup is conservative: 10 degree max ROS body tilt, 3 degree deadband, 22 mm max ROS per-leg stance offset, 0.45 second IMU timeout-to-level, and a 2 second movement/control lockout after each toggle. Set RViz Global Options `Fixed Frame` to `odom` to see the body mesh lean.

For hardware tilt, flash the updated master ESP firmware, then launch with UDP output:

```bash
ros2 launch hexapod_description display.launch.py start_joy:=true start_imu:=true imu_tilt_enabled:=true send_hardware:=true esp_host:=<MASTER_ESP_IP>
```

Example command using the sample ESP fallback AP IP:

```bash
ros2 launch hexapod_description display.launch.py start_joy:=true start_imu:=true imu_tilt_enabled:=true send_hardware:=true esp_host:=192.0.2.10
```

If WSL exposes the controller as `/dev/input/event0` instead of `/dev/input/js0`, use the evdev joystick fallback:

```bash
ros2 launch hexapod_description display.launch.py start_joy:=true joy_driver:=evdev joy_dev:=/dev/input/event0 start_imu:=true imu_tilt_enabled:=true send_hardware:=true esp_host:=192.0.2.10
```

Replace the sample `esp_host` value with the ESP IP reported by the firmware.

The master ESP accepts:

- `HXP1,<seq>,<forward>,<strafe>,<yaw>,<gait>,<slow>` for movement, gait, stop, and slow mode
- `HXS1,<seq>,<body_height_mm>` for D-pad stance height, clamped to `-10..+50 mm`
- `HXT1,<seq>,<active>,<roll_tenths_deg>,<pitch_tenths_deg>` for Triangle controller tilt mode
- `HXW1,<seq>,<active>` for Square hardware hi-wave
- `HST1,<seq>,<active>` for D-pad-left sit/stand
- `HCAL1,<seq>,<mode>` for D-pad-right calibrated all-servos-90 mode; `mode=90` enters, `mode=0` homes/exits

For offline WiFi, set `WIFI_STA_SSID` and `WIFI_STA_PASSWORD` in `esp_code/Hexapod_MASTER/Hexapod_MASTER.ino` to your laptop hotspot. If that hotspot is unavailable, the ESP can fall back to its own AP; connect to the AP reported by the ESP firmware and launch with the IP printed in the Arduino Serial Monitor.

The master clamps hardware tilt to `+/-8 deg` and `+/-18 mm` per-leg Z offset, blocks walking during tilt, wave, sit, and calibration modes, and homes on command timeout for moving commands. The slave firmware does not need a change because the master still sends normal servo-angle packets over UART.

When finished, detach it from Windows PowerShell:

```powershell
usbipd detach --busid <BUSID>
```

The package keeps the original archive STLs in `meshes/source/`. The URDF points at `meshes/`, which contains the visual-ready copies used by RViz/Gazebo.
