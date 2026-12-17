# Hexapod Description

ROS 2 description package for the STEP-derived hexapod URDF.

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
colcon build --packages-select hexapod_description
source install/setup.bash
```

## RViz

```bash
ros2 launch hexapod_description display.launch.py
```

The default model is `hexapod_final_lite.urdf`. Use the high-detail meshes only when you need close inspection:

```bash
ros2 launch hexapod_description display.launch.py model:=hexapod_final.urdf
```

## PlayStation Controller

Install the ROS joystick driver if needed:

```bash
sudo apt install ros-jazzy-joy
```

Check which joystick device Linux sees:

```bash
ls /dev/input/js*
```

Launch RViz with controller input:

```bash
ros2 launch hexapod_description display.launch.py start_joy:=true joy_dev:=/dev/input/js0
```

Controls:

- Right stick up/down: forward/backward
- Right stick left/right: strafe left/right
- Left stick left/right: rotate in place
- Cross: stop/home and exit sit, calibration, tilt, or hi-wave
- Triangle: IMU tilt mode toggle when `imu_tilt_enabled:=true`; otherwise wave gait
- Square: play the hi-wave animation
- Options/Start: tripod gait
- D-pad up/down: raise/lower body stance height; default is `+10 mm`
- D-pad left: sit/stand toggle
- D-pad right: calibrated all-servos-90 mode
- Circle: ripple gait
- R1: tetrapod gait
- L1: slow mode toggle

Default gait is wave gait because it keeps five legs planted and is the safest first hardware walking test.

If D-pad up and down are reversed on your controller, launch with:

```bash
ros2 launch hexapod_description display.launch.py start_joy:=true dpad_y_inverted:=true
```

If D-pad left/right and up/down are swapped, launch with:

```bash
ros2 launch hexapod_description display.launch.py start_joy:=true dpad_axes_swapped:=true
```

If Square does not trigger the hi-wave, get the button number from `jstest` and launch with `hi_wave_button:=<N>`.

If the robot walks or rotates when the sticks are untouched, increase the joystick filters:

```bash
ros2 launch hexapod_description display.launch.py start_joy:=true joy_deadzone:=0.18 deadband:=0.25
```

Defaults are `joy_deadzone:=0.15` in the ROS joystick driver and `deadband:=0.20` in the gait node. The gait node also auto-centers the movement axes from the first joystick packet, which handles controllers whose unused trigger axes idle at `+1` or `-1`.

The terminal prints the current movement once per second by default, including forward/strafe/yaw command values, active movement axes, gait, slow mode, and active button indexes. To turn it off:

```bash
ros2 launch hexapod_description display.launch.py start_joy:=true debug_joy:=false
```

The log prints `raw`, `centered`, and final `cmd` values for forward/strafe/yaw, the active axis indexes, and active button indexes. Forward/back automatically tries common vertical axes from `right_y_axis_candidates:=4,1,5`. If the wrong control is mapped to movement, remap it at launch, for example:

```bash
ros2 launch hexapod_description display.launch.py start_joy:=true right_y_axis:=5 right_x_axis:=2 left_x_axis:=0 debug_joy:=true
```

Use `right_y_axis:=-1` to temporarily disable forward/back, or lock to a single candidate with both `right_y_axis:=5 right_y_axis_candidates:=5`.

If a direction is reversed, flip only that command sign:

```bash
ros2 launch hexapod_description display.launch.py start_joy:=true forward_sign:=-1.0 strafe_sign:=1.0 yaw_sign:=1.0
```

The body stance height defaults to `+10 mm` and is clamped to `-10..+50 mm` to keep the MG996R stance pose away from servo endpoint angles. Walking is paused briefly while D-pad up/down stance changes are active.

By default RViz animates the legs in place. To also publish an `odom -> base_link` transform for body motion:

```bash
ros2 launch hexapod_description display.launch.py start_joy:=true publish_base_tf:=true
```

When `publish_base_tf:=true`, set RViz Global Options `Fixed Frame` to `odom`.

This is a kinematic gait visualizer/publisher. It moves the URDF joints from `/joint_states`; it is not a contact-dynamic walking controller.

## Real Robot WiFi Output

The joystick gait node can also send matching high-level movement commands to the master ESP32 over WiFi UDP while RViz keeps animating the model. The ESP master still runs the real gait/IK/servo code and still sends legs 4-6 to the slave ESP over the current wired UART link.

Before flashing `esp_code/Hexapod_MASTER/Hexapod_MASTER.ino`, set the laptop-hotspot credentials:

```cpp
const char WIFI_STA_SSID[] = "YOUR_LAPTOP_HOTSPOT_SSID";
const char WIFI_STA_PASSWORD[] = "YOUR_LAPTOP_HOTSPOT_PASSWORD";
```

This does not require internet; the laptop and ESP only need to be on the same local WiFi. Open the master ESP serial monitor at `115200` baud after boot. It prints the master IP address and listens on UDP port `4210`.

If the laptop hotspot is unavailable, the master can fall back to its own WiFi AP. Example serial monitor values would look like:

- SSID: `ExampleHexapodAP`
- Password: `example-password`
- ESP IP: `192.0.2.10`

Connect the laptop to the AP reported by the ESP, then use the IP printed in the Arduino Serial Monitor. For example: `esp_host:=192.0.2.10`.

Launch RViz, joystick control, and hardware output:

```bash
ros2 launch hexapod_description display.launch.py start_joy:=true send_hardware:=true esp_host:=<MASTER_ESP_IP>
```

Optional hardware launch args:

- `esp_port:=4210`
- `hardware_rate_hz:=20.0`

ROS sends packets shaped like:

```text
HXP1,<seq>,<forward>,<strafe>,<yaw>,<gait>,<slow>
```

- `forward`, `strafe`, `yaw`: `-127..127`
- `gait`: `0=tripod`, `1=wave`, `2=ripple`, `3=tetrapod`
- `slow`: `0=fast`, `1=slow`

D-pad stance height sends:

```text
HXS1,<seq>,<body_height_mm>
```

- `body_height_mm`: clamped to `-10..+50`; walking is stopped while stance changes.

D-pad-left sit sends:

```text
HST1,<seq>,<active>
```

- `active`: `1=sit`, `0=stand/home`
- Sit stops walking, disables tilt/wave, widens the feet, lowers the body, and ignores movement until exited.

D-pad-right calibrated all-90 sends:

```text
HCAL1,<seq>,<mode>
```

- `mode=90`: enter calibrated all-servos-90 mode using the firmware calibration offsets.
- `mode=0`: exit calibration and return home.

Square hi-wave sends:

```text
HXW1,<seq>,<active>
```

- `active`: `1=hardware hi-wave`, `0=stop/home`
- The master disables walking during the hardware wave, returns home if wave packets stop, and has an internal max-duration timeout.

When controller IMU tilt mode is enabled, ROS also sends tilt packets:

```text
HXT1,<seq>,<active>,<roll_tenths_deg>,<pitch_tenths_deg>
```

- `active`: `1=tilt mode`, `0=level/home`
- `roll_tenths_deg`, `pitch_tenths_deg`: conservative body tilt from ROS. The master ESP clamps real hardware tilt again to `+/-8.0 deg` and `+/-18 mm` max per-leg tilt Z offset.

Flash the updated master ESP firmware before testing hardware tilt. The slave firmware does not need a protocol change because the master still sends ordinary servo-angle packets to the slave.

Safety test order: first run with the robot lifted, confirm the ESP serial monitor shows either station WiFi or fallback AP, then test stop, D-pad right calibrated 90, D-pad left sit/stand, D-pad stance, Triangle tilt, Square hi-wave, slow mode, and wave-gait walking before trying tripod/ripple/tetrapod. If a direction is reversed on the real robot, adjust the ROS-side sign mapping before full-power walking.

## WSL Note

RViz can run fine in WSL, but controllers are often the awkward part. If `ls /dev/input/js*` shows nothing, WSL cannot see the PlayStation controller yet.

From Windows PowerShell as Administrator:

```powershell
usbipd list
usbipd bind --busid <BUSID>
```

Keep a WSL terminal open, then attach the controller from a normal Windows PowerShell:

```powershell
usbipd attach --wsl --busid <BUSID>
```

Back in WSL:

```bash
lsusb
ls /dev/input/js*
sudo apt install ros-jazzy-joy joystick
jstest /dev/input/js0
```

Use the matching device in `joy_dev:=...`. When finished, detach it:

```powershell
usbipd detach --busid <BUSID>
```

## Controller Gyro Check

The current joystick control path uses ROS `joy_node`, which publishes sticks and buttons on `/joy`; it does not publish controller gyro/IMU data by itself.

Install the Linux input tools:

```bash
sudo apt install evtest joystick python3-evdev
```

Attach the controller to WSL with `usbipd`, then check for input nodes:

```bash
ls /dev/input/js*
ls /dev/input/event*
ls /dev/hidraw*
```

Run the local probe and tilt/move the controller while it watches event devices:

```bash
cd ros2_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 run hexapod_description controller_gyro_probe.py
```

If the probe sees changing `event*` axes such as `ABS_RX`, `ABS_RY`, `ABS_RZ`, or `ABS_MISC`, we can add a ROS node that publishes `/controller/imu` as `sensor_msgs/Imu`. If only `/dev/input/js*` appears, WSL is only exposing sticks/buttons. If `/dev/hidraw*` appears but no useful event axes appear, the controller gyro may still be reachable, but it will need controller-specific HID decoding rather than plain `joy_node`.

For DualSense over `/dev/hidraw0`, run the experimental IMU publisher:

```bash
ros2 run hexapod_description dualsense_imu_node.py --ros-args -p hidraw_device:=/dev/hidraw0
```

In another terminal:

```bash
ros2 topic echo /controller/imu
```

Move/tilt the controller. If `angular_velocity` and `linear_acceleration` change, the controller gyro/accelerometer path is working in ROS.

## Controller IMU Body Tilt

Start RViz, joystick control, the DualSense IMU reader, and arm conservative body tilt:

```bash
ros2 launch hexapod_description display.launch.py start_joy:=true start_imu:=true imu_tilt_enabled:=true
```

Hold the controller in the level pose you want as neutral while launching. The gait node auto-calibrates the first valid IMU sample as neutral. Tilt mode starts inactive; press Triangle once to enter tilt mode and press Triangle again to exit. While tilt mode is active, walking, gait changes, hi-wave, and stance changes are suppressed so the robot only tilts. Exiting tilt mode levels the body back to the straight wakeup/home pose.

For the body mesh itself to visibly lean in RViz, set RViz Global Options `Fixed Frame` to `odom`. When IMU tilt is enabled, the gait node publishes `odom -> base_link` with the conservative roll/pitch tilt.

Failsafes are on by default:

- `imu_tilt_max_deg:=10.0`: maximum roll/pitch body tilt in ROS/RViz
- `imu_tilt_deadband_deg:=3.0`: ignores small controller drift around neutral
- `imu_tilt_max_z_mm:=22.0`: maximum per-leg stance Z offset from tilt in ROS/RViz
- `imu_tilt_axes_swapped:=false`: set true if controller front/back tilt drives robot left/right tilt
- `imu_tilt_timeout_sec:=0.45`: levels the body if IMU updates stop
- `imu_tilt_button:=3`: Triangle toggles tilt mode
- `imu_tilt_lockout_sec:=2.0`: ignores movement and other controls briefly after entering/exiting tilt mode

For hardware tilt, also enable UDP output:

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

In hardware tilt mode, ROS keeps sending movement stop packets and sends `HXT1` tilt packets. The master ESP ignores movement packets while tilt mode is active, levels the body if tilt packets stop, and returns home when `HXT1` active becomes `0`.

If the tilt direction is reversed:

```bash
ros2 launch hexapod_description display.launch.py start_joy:=true start_imu:=true imu_tilt_enabled:=true imu_tilt_roll_sign:=-1.0
ros2 launch hexapod_description display.launch.py start_joy:=true start_imu:=true imu_tilt_enabled:=true imu_tilt_pitch_sign:=-1.0
```

Use `imu_debug_raw:=true` if you also want the DualSense IMU node to print raw gyro/accel reports while testing.
