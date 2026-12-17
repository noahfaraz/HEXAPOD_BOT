cmake_minimum_required(VERSION 3.8)
project(hexapod_description)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY launch meshes rviz urdf worlds
  DESTINATION share/${PROJECT_NAME}
)

install(
  FILES README.md
  DESTINATION share/${PROJECT_NAME}
)

install(
  PROGRAMS
    scripts/zero_joint_state_publisher.py
    scripts/hexapod_joy_gait.py
    scripts/controller_gyro_probe.py
    scripts/dualsense_imu_node.py
    scripts/evdev_joy_node.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
