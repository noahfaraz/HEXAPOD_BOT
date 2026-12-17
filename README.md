# CRAWL:  Continuous Reinforcement Learning for Autonomous Walking Locomotion

A project for the FAST NUCES AI Course @2026
#
CRAWL combines a ROS 2 hexapod visualization/control stack, ESP32 hardware firmware, and adapted mechanical assets for autonomous walking locomotion research. The ROS side supports RViz/Gazebo model playback, joystick gait control, controller IMU body tilt, and optional UDP output to the physical robot. The embedded side runs the master/slave ESP32 firmware that drives the servos on the real hexapod.

![CRAWL hexapod robot](images/hexapod.jpg)

## Demo Video

https://github.com/user-attachments/assets/7354d70b-429b-42dd-ab3a-d4a54ccf0563

## Repository Layout

- `ros2_ws/`: ROS 2 workspace for RViz, Gazebo, joystick control, IMU tilt, and optional UDP hardware output.
- `esp_code/`: ESP32 master/slave firmware for the physical hexapod.
- `licenses/`: license text for the original shared design assets.
- `PROJECT_FLOW.md`: architecture notes covering ROS nodes, topics, UDP packets, firmware responsibilities, and hardware flow.
- `Hexapod_Step.STEP`: CAD source assembly.
- `hexapod_final.urdf` and `hexapod_final_lite.urdf`: root-level URDF copies.

## Parts

- 18x MG996R 180 degree servos
- 3D printed hexapod body
- 2x 300A variable step-down buck converters
- 12V 19A power supply
- 2x ESP32 boards

## ROS 2 Quick Start

From the repository root:

```bash
cd ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build
source install/setup.bash
ros2 launch hexapod_description display.launch.py
```

Launch RViz with joystick control:

```bash
ros2 launch hexapod_description display.launch.py start_joy:=true joy_dev:=/dev/input/js0
```

Launch with controller IMU tilt and UDP output to the ESP32 master:

```bash
ros2 launch hexapod_description display.launch.py start_joy:=true start_imu:=true imu_tilt_enabled:=true send_hardware:=true esp_host:=192.0.2.10
```

`192.0.2.10` is a documentation example. Replace it with the master ESP IP printed in the Arduino Serial Monitor.

Gazebo Sim launch, when `ros_gz_sim` is installed:

```bash
ros2 launch hexapod_description gazebo.launch.py
```

For controller mappings, WSL USB notes, hardware packet details, and troubleshooting, see `ros2_ws/HOW_TO_RUN.md`, `ros2_ws/src/hexapod_description/README.md`, and `PROJECT_FLOW.md`.

## ESP32 Firmware

The physical robot uses two ESP32 sketches:

- Master firmware: `esp_code/Hexapod_MASTER/Hexapod_MASTER.ino`
- Slave firmware: `esp_code/Hexapod_SLAVE/Hexapod_SLAVE.ino`

Flash the master firmware to the ESP32 that receives ROS UDP commands, runs the hardware gait/IK logic, and directly controls legs 1-3. Flash the slave firmware to the ESP32 that receives framed UART servo-angle packets from the master and controls legs 4-6.

Before hardware testing, set the WiFi station credentials in the master sketch if you want it to join a laptop hotspot. If the hotspot is unavailable, the master firmware can fall back to its own access point; use the SSID/password/IP printed by the master ESP serial monitor.

## Reinforcement Learning Code

The reinforcement learning code for CRAWL is maintained in a separate repository:

- RL repository: [ayna-khan/Hexapod-rl-based-locomotion](https://github.com/ayna-khan/Hexapod-rl-based-locomotion)

> [!CAUTION]
> The reinforcement learning stack was not tested on the final physical hardware due to time constraints and safety/reliability concerns. Treat RL outputs as research code until they are validated with conservative simulation tests, lifted-hardware checks, and appropriate physical failsafes.

This repository focuses on the robot description, ROS 2 control/visualization bridge, ESP32 hardware firmware, and adapted CAD/mechanical assets.

## Credits

The original 3D-printable hexapod design and original Arduino `.ino` code were created by the author of the Instructables project "Hexapod Robot":

https://www.instructables.com/Hexapod-Robot/

For CRAWL, the mechanical design and firmware were adapted and modified for this project's ROS 2, ESP32, and autonomous walking locomotion use case. The included `Hexapod_Step.STEP` file is the modified CAD design, including the plain faceplate change.

The included design assets retain their original licensing where applicable. See `licenses/THINGIVERSE_LICENSE.txt`.

## AI Assistance Disclaimer

AI assistance was used in preparing parts of this repository, including documentation, code adaptation, and project organization. The project authors remain responsible for reviewing, testing, and validating the final code, firmware, and hardware behavior.
