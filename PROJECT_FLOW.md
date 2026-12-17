# Hexapod Project Flow

This project has two connected halves:

- A ROS 2 workspace in `ros2_ws/` for RViz/Gazebo visualization, controller input, IMU tilt, gait generation, and optional hardware UDP output.
- ESP32 firmware in `esp_code/` for the real robot. The master ESP receives high-level ROS commands over local WiFi, runs the real gait/IK logic, drives legs 1-3, and sends servo angles to the slave ESP for legs 4-6.

## Example Hardware Launch Command

Use this shape for controller input, IMU tilt, and hardware UDP output:

```bash
cd ros2_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch hexapod_description display.launch.py start_joy:=true start_imu:=true imu_tilt_enabled:=true send_hardware:=true esp_host:=192.0.2.10
```

`192.0.2.10` is a documentation-only sample IP. Replace it with the master ESP IP printed in the Arduino Serial Monitor.

## Big Picture Data Flow

```text
PlayStation controller
  -> ROS joystick node publishes /joy
  -> DualSense IMU node publishes /controller/imu
  -> hexapod_joy_gait.py
       -> publishes /joint_states for RViz/Gazebo
       -> optionally publishes odom -> base_link TF
       -> optionally sends UDP packets to master ESP32
  -> Master ESP32 on UDP 4210
       -> parses high-level robot commands
       -> runs hardware gait, stance, tilt, sit, wave, calibration logic
       -> drives legs 1, 2, 3 directly with servo PWM
       -> sends framed UART servo-angle packets to slave ESP32
  -> Slave ESP32
       -> receives servo angles over UART on GPIO18
       -> drives legs 4, 5, 6 with servo PWM
```

ROS and RViz keep working even when `send_hardware:=false`. In that mode, the gait node only animates the URDF and does not send UDP packets to the real robot.

## Main ROS Launch Files

### `display.launch.py`

Path:

```text
ros2_ws/src/hexapod_description/launch/display.launch.py
```

This is the normal RViz launch file. It starts:

- `robot_state_publisher`
- either `zero_joint_state_publisher.py` or `hexapod_joy_gait.py`
- either ROS `joy_node` or the local `evdev_joy_node.py`
- optionally `dualsense_imu_node.py`
- optionally `rviz2`

Important launch arguments:

- `start_joy:=true`: use controller input and start the gait node.
- `joy_driver:=joy`: use `/dev/input/js*` through ROS `joy_node`.
- `joy_driver:=evdev`: use `/dev/input/event*` through the local evdev fallback.
- `joy_dev:=/dev/input/js0` or `joy_dev:=/dev/input/event0`: controller device.
- `start_imu:=true`: start DualSense hidraw IMU reader.
- `imu_tilt_enabled:=true`: let the gait node use `/controller/imu` for body tilt.
- `send_hardware:=true`: send UDP commands to the master ESP.
- `esp_host:=<MASTER_ESP_IP>`: master ESP IP address.
- `body_height_mm:=10.0`: default stance height.
- `publish_base_tf:=true`: also publish `odom -> base_link` motion/tilt TF for RViz.

### `gazebo.launch.py`

Path:

```text
ros2_ws/src/hexapod_description/launch/gazebo.launch.py
```

This is the Gazebo Sim version. It uses the same controller and gait parameters as `display.launch.py`, plus Gazebo-specific nodes for starting the simulator and spawning the robot.

## ROS Nodes And Scripts

### `robot_state_publisher`

Input:

- `robot_description`
- `/joint_states`

Output:

- TF frames for the URDF robot links.

This node turns joint angles into a full robot TF tree so RViz can show the robot moving.

### `zero_joint_state_publisher.py`

Path:

```text
ros2_ws/src/hexapod_description/scripts/zero_joint_state_publisher.py
```

Used when `start_joy:=false`. It publishes neutral `/joint_states` so the robot appears in RViz without requiring a controller.

### `joy_node`

Package:

```text
joy
```

Used when `joy_driver:=joy`. It reads `/dev/input/js*` and publishes:

```text
/joy
```

Message type:

```text
sensor_msgs/Joy
```

### `evdev_joy_node.py`

Path:

```text
ros2_ws/src/hexapod_description/scripts/evdev_joy_node.py
```

Used when WSL exposes the controller as `/dev/input/event*` instead of `/dev/input/js*`. It converts evdev input events into the same `/joy` topic used by `hexapod_joy_gait.py`.

### `dualsense_imu_node.py`

Path:

```text
ros2_ws/src/hexapod_description/scripts/dualsense_imu_node.py
```

Used when `start_imu:=true`. It reads the DualSense controller from a hidraw device such as:

```text
/dev/hidraw0
```

It publishes:

```text
/controller/imu
```

Message type:

```text
sensor_msgs/Imu
```

The gait node uses this IMU topic only when `imu_tilt_enabled:=true`. The first valid IMU sample becomes the neutral level pose, so hold the controller level while launching.

### `controller_gyro_probe.py`

Path:

```text
ros2_ws/src/hexapod_description/scripts/controller_gyro_probe.py
```

This is a diagnostic helper. It scans Linux input devices to see whether WSL exposes controller motion/gyro axes. It is not part of the normal robot launch flow.

### `hexapod_joy_gait.py`

Path:

```text
ros2_ws/src/hexapod_description/scripts/hexapod_joy_gait.py
```

This is the main ROS control node.

Inputs:

- `/joy` from `joy_node` or `evdev_joy_node.py`
- `/controller/imu` from `dualsense_imu_node.py`

Outputs:

- `/joint_states` for RViz/Gazebo
- optional `odom -> base_link` TF
- optional UDP packets to the master ESP32

Responsibilities:

- Maps controller sticks/buttons into robot movement modes.
- Runs a ROS-side kinematic gait animation for RViz/Gazebo.
- Applies stance height changes.
- Applies controller IMU body tilt in sim.
- Sends high-level command packets to the master ESP when `send_hardware:=true`.
- Blocks walking during special modes such as IMU tilt, sit, hi-wave, calibration, and stance changes.

Current controller behavior documented in the README:

- Right stick up/down: forward/backward
- Right stick left/right: strafe left/right
- Left stick left/right: rotate
- Cross: stop/home and exits sit, calibration, tilt, or hi-wave
- Triangle: IMU tilt mode toggle when `imu_tilt_enabled:=true`; otherwise wave gait
- Square: hi-wave animation
- Options/Start: tripod gait
- Circle: ripple gait
- R1: tetrapod gait
- L1: slow mode
- D-pad up/down: stance height
- D-pad left: sit/stand toggle
- D-pad right: calibrated all-servos-90 mode

## ROS Topics

### `/joy`

Published by:

- `joy_node`
- or `evdev_joy_node.py`

Consumed by:

- `hexapod_joy_gait.py`

Carries controller sticks, buttons, and D-pad inputs.

### `/controller/imu`

Published by:

- `dualsense_imu_node.py`

Consumed by:

- `hexapod_joy_gait.py`

Carries DualSense gyro/accelerometer data. The gait node converts this into body roll/pitch when tilt mode is enabled.

### `/joint_states`

Published by:

- `zero_joint_state_publisher.py` when joystick control is off
- `hexapod_joy_gait.py` when joystick control is on

Consumed by:

- `robot_state_publisher`
- RViz/Gazebo visualization

Carries coxa, femur, and tibia joint angles for all six legs.

### TF

Published by:

- `robot_state_publisher`
- optionally `hexapod_joy_gait.py` for `odom -> base_link`

Used by RViz to show the robot body and links in the right places.

## UDP Hardware Protocol

When `send_hardware:=true`, `hexapod_joy_gait.py` sends ASCII UDP packets to the master ESP on port `4210`.

Current packet types:

```text
HXP1,<seq>,<forward>,<strafe>,<yaw>,<gait>,<slow>
HXS1,<seq>,<body_height_mm>
HXT1,<seq>,<active>,<roll_tenths_deg>,<pitch_tenths_deg>
HXW1,<seq>,<active>
HST1,<seq>,<active>
HCAL1,<seq>,<mode>
```

Packet meanings:

- `HXP1`: walking, rotation, gait, slow mode, stop/home.
- `HXS1`: stance height.
- `HXT1`: IMU tilt mode.
- `HXW1`: hi-wave animation.
- `HST1`: sit/stand mode.
- `HCAL1`: calibrated all-servos-90 mode.

Gait IDs:

```text
0 = tripod
1 = wave
2 = ripple
3 = tetrapod
```

Default gait is wave because it keeps five legs planted and is the safest first walking gait for hardware.

## WiFi Modes

The master ESP supports two local-only WiFi paths. No internet connection is required.

### Laptop hotspot mode

The ESP tries to join the laptop hotspot using the credentials at the top of:

```text
esp_code/Hexapod_MASTER/Hexapod_MASTER.ino
```

The master prints its IP in the Arduino Serial Monitor. Use that IP as:

```text
esp_host:=<MASTER_ESP_IP>
```

### ESP fallback AP mode

If the laptop hotspot is unavailable, the master ESP can create its own WiFi AP. Example serial monitor values would look like:

```text
SSID: ExampleHexapodAP
Password: example-password
ESP IP: 192.0.2.10
UDP port: 4210
```

Connect the laptop to the AP reported by the ESP, then launch ROS with that reported IP. For example:

```text
esp_host:=192.0.2.10
```

## ESP Firmware Flow

### Master ESP

Path:

```text
esp_code/Hexapod_MASTER/Hexapod_MASTER.ino
```

The master ESP:

- Listens for ROS UDP packets on port `4210`.
- Keeps USB serial keyboard/test controls available.
- Parses and validates packet tags, field counts, numeric ranges, and bounds.
- Owns all high-level hardware modes: walk, tilt, stance, wave, sit, calibration, stop/home.
- Runs the real hardware gait equations and IK.
- Directly writes servo PWM for legs 1, 2, and 3.
- Builds framed UART packets for legs 4, 5, and 6.
- Sends those packets to the slave ESP over GPIO18.

Important safety behavior:

- Tilt mode blocks walking.
- Hi-wave blocks walking.
- Sit blocks walking and disables tilt/wave.
- Calibration blocks walking and sets all servos to calibrated 90.
- Stance changes stop walking, apply the new height, then return to stable home.
- UDP timeouts stop/home moving modes.
- The master clamps hardware tilt before moving servos.
- Servo targets are constrained before writes.

### Slave ESP

Path:

```text
esp_code/Hexapod_SLAVE/Hexapod_SLAVE.ino
```

The slave ESP:

- Reads framed UART packets from the master on GPIO18.
- Validates packet headers, length, sequence, and checksum.
- Drives servo PWM for legs 4, 5, and 6.
- Does not run gait logic itself.

This is intentional: the master computes all six legs, then sends only the required right-side servo angles to the slave.

## Master And Slave Leg Split

The code layout is:

```text
        FRONT

   Leg 1        Leg 6
   Leg 2        Leg 5
   Leg 3        Leg 4

        BACK
```

Master ESP:

```text
Legs 1, 2, 3
```

Slave ESP:

```text
Legs 4, 5, 6
```

So the slave side front-to-back is:

```text
Leg 6, Leg 5, Leg 4
```

## Current Servo Pin Map

Master ESP:

| Leg | Coxa | Femur | Tibia |
|---|---:|---:|---:|
| Leg 1 | GPIO 13 | GPIO 12 | GPIO 14 |
| Leg 2 | GPIO 27 | GPIO 26 | GPIO 25 |
| Leg 3 | GPIO 33 | GPIO 32 | GPIO 15 |

Slave ESP:

| Leg | Coxa | Femur | Tibia |
|---|---:|---:|---:|
| Leg 4 | GPIO 13 | GPIO 12 | GPIO 14 |
| Leg 5 | GPIO 27 | GPIO 26 | GPIO 25 |
| Leg 6 | GPIO 33 | GPIO 32 | GPIO 15 |

UART between ESPs:

```text
Master GPIO18 -> Slave GPIO18
Master GND -> Slave GND / servo power GND
```

> [!CAUTION]
> GPIO35 is not used for servo PWM anymore. On normal ESP32 boards it is input-only, so a servo plugged into GPIO35 will not receive a PWM control signal.

## Hardware Control Priority

The intended priority order is:

1. Calibration mode
2. Sit mode
3. IMU tilt mode
4. Hi-wave mode
5. Stance update hold
6. Walking/gait movement

Cross is the panic/stop/home control from ROS. It sends off/home intent for special modes and stops movement.

## Normal Test Order

Use this order with the robot lifted first:

1. Confirm master ESP boots and prints WiFi mode/IP.
2. Confirm slave ESP receives UART packets from master.
3. Launch the known working ROS command.
4. Press Cross and confirm stop/home.
5. Test D-pad right calibrated all-servos-90.
6. Press Cross to home.
7. Test D-pad left sit/stand.
8. Test D-pad up/down stance height.
9. Test Triangle IMU tilt mode.
10. Test Square hi-wave.
11. Test wave-gait walking.
12. Only after wave gait looks safe, test tripod/ripple/tetrapod.

## Useful Diagnostic Scripts

### Find ESP IP

```bash
cd ros2_ws
python3 tools/find_esp_ip.py
```

This scans likely local networks for ESP-looking hosts.

### Safe UDP packet test

```bash
cd ros2_ws
python3 tools/test_esp_udp.py 192.0.2.10 --mode master-safe
```

This sends safe off/home packets to the master ESP. Replace `192.0.2.10` with the IP printed by the master ESP.

## Build And Verification

ROS syntax check:

```bash
python3 -m py_compile \
  ros2_ws/src/hexapod_description/scripts/hexapod_joy_gait.py \
  ros2_ws/src/hexapod_description/scripts/dualsense_imu_node.py \
  ros2_ws/src/hexapod_description/scripts/evdev_joy_node.py \
  ros2_ws/src/hexapod_description/launch/display.launch.py \
  ros2_ws/src/hexapod_description/launch/gazebo.launch.py
```

ROS build:

```bash
cd ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select hexapod_description
source install/setup.bash
```

Launch-argument check:

```bash
ROS_LOG_DIR=/tmp/roslogs ros2 launch hexapod_description display.launch.py --show-args
```

ESP verification:

- Compile the master and slave sketches in Arduino IDE or `arduino-cli`.
- Flash master with `esp_code/Hexapod_MASTER/Hexapod_MASTER.ino`.
- Flash slave with `esp_code/Hexapod_SLAVE/Hexapod_SLAVE.ino`.
- Use Arduino Serial Monitor at `115200` baud.
- Do not put the robot on the ground until lifted tests pass.
