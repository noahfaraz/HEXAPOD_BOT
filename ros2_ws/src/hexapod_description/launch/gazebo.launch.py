import os

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction, TimerAction
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def launch_setup(context, *args, **kwargs):
    package_share = get_package_share_directory("hexapod_description")
    model = LaunchConfiguration("model").perform(context)
    urdf_path = os.path.join(package_share, "urdf", model)
    world_path = LaunchConfiguration("world").perform(context)
    start_joy = LaunchConfiguration("start_joy")
    joy_driver = LaunchConfiguration("joy_driver")
    joy_dev = LaunchConfiguration("joy_dev")
    joy_deadzone = LaunchConfiguration("joy_deadzone")
    deadband = LaunchConfiguration("deadband")
    left_x_axis = LaunchConfiguration("left_x_axis")
    right_x_axis = LaunchConfiguration("right_x_axis")
    right_y_axis = LaunchConfiguration("right_y_axis")
    right_y_axis_candidates = LaunchConfiguration("right_y_axis_candidates")
    forward_sign = LaunchConfiguration("forward_sign")
    strafe_sign = LaunchConfiguration("strafe_sign")
    yaw_sign = LaunchConfiguration("yaw_sign")
    auto_center_axes = LaunchConfiguration("auto_center_axes")
    debug_joy = LaunchConfiguration("debug_joy")
    joy_timeout_sec = LaunchConfiguration("joy_timeout_sec")
    status_rate_hz = LaunchConfiguration("status_rate_hz")
    publish_base_tf = LaunchConfiguration("publish_base_tf")
    body_height_mm = LaunchConfiguration("body_height_mm")
    start_imu = LaunchConfiguration("start_imu")
    imu_hidraw_device = LaunchConfiguration("imu_hidraw_device")
    imu_debug_raw = LaunchConfiguration("imu_debug_raw")
    imu_topic = LaunchConfiguration("imu_topic")
    imu_tilt_enabled = LaunchConfiguration("imu_tilt_enabled")
    imu_tilt_max_deg = LaunchConfiguration("imu_tilt_max_deg")
    imu_tilt_deadband_deg = LaunchConfiguration("imu_tilt_deadband_deg")
    imu_tilt_timeout_sec = LaunchConfiguration("imu_tilt_timeout_sec")
    imu_tilt_response_sec = LaunchConfiguration("imu_tilt_response_sec")
    imu_tilt_max_z_mm = LaunchConfiguration("imu_tilt_max_z_mm")
    imu_tilt_axes_swapped = LaunchConfiguration("imu_tilt_axes_swapped")
    imu_tilt_axis_rotation_deg = LaunchConfiguration("imu_tilt_axis_rotation_deg")
    imu_tilt_roll_sign = LaunchConfiguration("imu_tilt_roll_sign")
    imu_tilt_pitch_sign = LaunchConfiguration("imu_tilt_pitch_sign")
    imu_tilt_button = LaunchConfiguration("imu_tilt_button")
    imu_tilt_lockout_sec = LaunchConfiguration("imu_tilt_lockout_sec")
    dpad_x_axis = LaunchConfiguration("dpad_x_axis")
    dpad_y_axis = LaunchConfiguration("dpad_y_axis")
    dpad_axes_swapped = LaunchConfiguration("dpad_axes_swapped")
    dpad_y_inverted = LaunchConfiguration("dpad_y_inverted")
    hi_wave_button = LaunchConfiguration("hi_wave_button")
    tripod_button = LaunchConfiguration("tripod_button")
    send_hardware = LaunchConfiguration("send_hardware")
    esp_host = LaunchConfiguration("esp_host")
    esp_port = LaunchConfiguration("esp_port")
    hardware_rate_hz = LaunchConfiguration("hardware_rate_hz")

    with open(urdf_path, "r", encoding="utf-8") as urdf_file:
        robot_description = urdf_file.read()

    actions = [
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            parameters=[
                {
                    "robot_description": robot_description,
                    "use_sim_time": True,
                }
            ],
            output="screen",
        ),
        Node(
            package="hexapod_description",
            executable="zero_joint_state_publisher.py",
            parameters=[{"use_sim_time": True}],
            condition=UnlessCondition(start_joy),
            output="screen",
        ),
        Node(
            package="joy",
            executable="joy_node",
            name="joy_node",
            parameters=[{"dev": joy_dev, "deadzone": joy_deadzone, "autorepeat_rate": 20.0}],
            condition=IfCondition(PythonExpression(["'", start_joy, "' == 'true' and '", joy_driver, "' == 'joy'"])),
            output="screen",
        ),
        Node(
            package="hexapod_description",
            executable="evdev_joy_node.py",
            name="evdev_joy_node",
            parameters=[{"event_device": joy_dev, "deadzone": joy_deadzone, "autorepeat_rate": 20.0}],
            condition=IfCondition(PythonExpression(["'", start_joy, "' == 'true' and '", joy_driver, "' == 'evdev'"])),
            output="screen",
        ),
        Node(
            package="hexapod_description",
            executable="dualsense_imu_node.py",
            name="dualsense_imu",
            parameters=[
                {
                    "hidraw_device": imu_hidraw_device,
                    "debug_raw": imu_debug_raw,
                }
            ],
            condition=IfCondition(start_imu),
            output="screen",
        ),
        Node(
            package="hexapod_description",
            executable="hexapod_joy_gait.py",
            name="hexapod_joy_gait",
            parameters=[
                {
                    "use_sim_time": True,
                    "publish_base_tf": publish_base_tf,
                    "body_height_mm": body_height_mm,
                    "left_x_axis": left_x_axis,
                    "right_x_axis": right_x_axis,
                    "right_y_axis": right_y_axis,
                    "right_y_axis_candidates": right_y_axis_candidates,
                    "forward_sign": forward_sign,
                    "strafe_sign": strafe_sign,
                    "yaw_sign": yaw_sign,
                    "dpad_x_axis": dpad_x_axis,
                    "dpad_y_axis": dpad_y_axis,
                    "dpad_axes_swapped": dpad_axes_swapped,
                    "dpad_y_inverted": dpad_y_inverted,
                    "hi_wave_button": hi_wave_button,
                    "tripod_button": tripod_button,
                    "deadband": deadband,
                    "auto_center_axes": auto_center_axes,
                    "debug_joy": debug_joy,
                    "joy_timeout_sec": joy_timeout_sec,
                    "status_rate_hz": status_rate_hz,
                    "imu_topic": imu_topic,
                    "imu_tilt_enabled": imu_tilt_enabled,
                    "imu_tilt_max_deg": imu_tilt_max_deg,
                    "imu_tilt_deadband_deg": imu_tilt_deadband_deg,
                    "imu_tilt_timeout_sec": imu_tilt_timeout_sec,
                    "imu_tilt_response_sec": imu_tilt_response_sec,
                    "imu_tilt_max_z_mm": imu_tilt_max_z_mm,
                    "imu_tilt_axes_swapped": imu_tilt_axes_swapped,
                    "imu_tilt_axis_rotation_deg": imu_tilt_axis_rotation_deg,
                    "imu_tilt_roll_sign": imu_tilt_roll_sign,
                    "imu_tilt_pitch_sign": imu_tilt_pitch_sign,
                    "imu_tilt_button": imu_tilt_button,
                    "imu_tilt_lockout_sec": imu_tilt_lockout_sec,
                    "gait": "wave",
                    "send_hardware": send_hardware,
                    "esp_host": esp_host,
                    "esp_port": esp_port,
                    "hardware_rate_hz": hardware_rate_hz,
                }
            ],
            condition=IfCondition(start_joy),
            output="screen",
        ),
    ]

    try:
        ros_gz_share = get_package_share_directory("ros_gz_sim")
    except PackageNotFoundError:
        actions.append(
            LogInfo(
                msg=(
                    "ros_gz_sim is not installed in this ROS environment. "
                    "Install Gazebo Sim ROS integration, then rerun this launch file."
                )
            )
        )
        return actions

    actions.extend(
        [
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(ros_gz_share, "launch", "gz_sim.launch.py")
                ),
                launch_arguments={"gz_args": f"-r {world_path}"}.items(),
            ),
            TimerAction(
                period=3.0,
                actions=[
                    Node(
                        package="ros_gz_sim",
                        executable="create",
                        arguments=[
                            "-topic",
                            "robot_description",
                            "-name",
                            "hexapod",
                            "-z",
                            "0.05",
                        ],
                        output="screen",
                    )
                ],
            ),
        ]
    )
    return actions


def generate_launch_description():
    package_share = get_package_share_directory("hexapod_description")
    default_world = os.path.join(package_share, "worlds", "empty.sdf")

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "model",
                default_value="hexapod_final_lite.urdf",
                description="URDF file in the package urdf directory. Use hexapod_final.urdf for high-detail meshes.",
            ),
            DeclareLaunchArgument("start_joy", default_value="false"),
            DeclareLaunchArgument(
                "joy_driver",
                default_value="joy",
                description="Use joy for /dev/input/js* or evdev for /dev/input/event*.",
            ),
            DeclareLaunchArgument("joy_dev", default_value="/dev/input/js0"),
            DeclareLaunchArgument(
                "joy_deadzone",
                default_value="0.15",
                description="Raw joystick driver deadzone. Increase if the controller drifts at rest.",
            ),
            DeclareLaunchArgument(
                "deadband",
                default_value="0.20",
                description="Motion command deadband applied by the hexapod gait node.",
            ),
            DeclareLaunchArgument(
                "left_x_axis",
                default_value="0",
                description="Joystick axis index for rotate left/right. Use -1 to disable yaw.",
            ),
            DeclareLaunchArgument(
                "right_x_axis",
                default_value="3",
                description="Joystick axis index for strafe left/right. Use -1 to disable strafe.",
            ),
            DeclareLaunchArgument(
                "right_y_axis",
                default_value="4",
                description="Joystick axis index for forward/back. Use -1 to disable forward/back.",
            ),
            DeclareLaunchArgument(
                "right_y_axis_candidates",
                default_value="4,1,5",
                description="Comma-separated forward/back axis candidates; the moving one is selected automatically.",
            ),
            DeclareLaunchArgument(
                "forward_sign",
                default_value="1.0",
                description="Forward/back command sign. Use -1.0 if forward/back is reversed.",
            ),
            DeclareLaunchArgument(
                "strafe_sign",
                default_value="-1.0",
                description="Strafe command sign. Use 1.0 if left/right strafe is reversed.",
            ),
            DeclareLaunchArgument(
                "yaw_sign",
                default_value="-1.0",
                description="Yaw command sign. Use 1.0 if rotate left/right is reversed.",
            ),
            DeclareLaunchArgument(
                "auto_center_axes",
                default_value="true",
                description="Treat the first joystick packet as the neutral center for movement axes.",
            ),
            DeclareLaunchArgument(
                "debug_joy",
                default_value="true",
                description="Print periodic raw/centered/command joystick movement status.",
            ),
            DeclareLaunchArgument(
                "joy_timeout_sec",
                default_value="0.5",
                description="Stop movement if joystick updates stop for this many seconds. Use 0 to disable.",
            ),
            DeclareLaunchArgument(
                "status_rate_hz",
                default_value="1.0",
                description="Joy status log rate when debug_joy is true.",
            ),
            DeclareLaunchArgument(
                "publish_base_tf",
                default_value="false",
                description="Publish odom->base_link while joystick walking.",
            ),
            DeclareLaunchArgument(
                "body_height_mm",
                default_value="10.0",
                description="Initial body height offset in millimeters.",
            ),
            DeclareLaunchArgument(
                "start_imu",
                default_value="false",
                description="Start the DualSense hidraw IMU publisher.",
            ),
            DeclareLaunchArgument(
                "imu_hidraw_device",
                default_value="/dev/hidraw0",
                description="DualSense hidraw device used by the IMU publisher.",
            ),
            DeclareLaunchArgument(
                "imu_debug_raw",
                default_value="false",
                description="Print raw DualSense IMU reports once per second.",
            ),
            DeclareLaunchArgument(
                "imu_topic",
                default_value="controller/imu",
                description="IMU topic consumed by the gait node.",
            ),
            DeclareLaunchArgument(
                "imu_tilt_enabled",
                default_value="false",
                description="Tilt the ROS hexapod body from controller IMU roll/pitch.",
            ),
            DeclareLaunchArgument(
                "imu_tilt_max_deg",
                default_value="10.0",
                description="Conservative maximum body tilt angle from controller IMU.",
            ),
            DeclareLaunchArgument(
                "imu_tilt_deadband_deg",
                default_value="3.0",
                description="Ignore small controller tilt around the calibrated neutral pose.",
            ),
            DeclareLaunchArgument(
                "imu_tilt_timeout_sec",
                default_value="0.45",
                description="Level body tilt if controller IMU messages stop for this long.",
            ),
            DeclareLaunchArgument(
                "imu_tilt_response_sec",
                default_value="0.18",
                description="Smoothing time for controller IMU body tilt response.",
            ),
            DeclareLaunchArgument(
                "imu_tilt_max_z_mm",
                default_value="22.0",
                description="Maximum per-leg stance Z offset produced by body tilt.",
            ),
            DeclareLaunchArgument(
                "imu_tilt_axes_swapped",
                default_value="false",
                description="Set true if controller front/back tilt drives robot left/right tilt.",
            ),
            DeclareLaunchArgument(
                "imu_tilt_axis_rotation_deg",
                default_value="0.0",
                description="Rotate the controller tilt vector before applying it to the robot axes.",
            ),
            DeclareLaunchArgument(
                "imu_tilt_roll_sign",
                default_value="1.0",
                description="Use -1.0 if controller roll tilt is reversed.",
            ),
            DeclareLaunchArgument(
                "imu_tilt_pitch_sign",
                default_value="1.0",
                description="Use -1.0 if controller pitch tilt is reversed.",
            ),
            DeclareLaunchArgument(
                "imu_tilt_button",
                default_value="3",
                description="Joystick button index that toggles controller IMU tilt mode.",
            ),
            DeclareLaunchArgument(
                "imu_tilt_lockout_sec",
                default_value="2.0",
                description="Ignore movement and other controls briefly after toggling tilt mode.",
            ),
            DeclareLaunchArgument(
                "dpad_x_axis",
                default_value="6",
                description="Joystick axis index for D-pad left/right. Use -1 to disable axis input.",
            ),
            DeclareLaunchArgument(
                "dpad_y_axis",
                default_value="7",
                description="Joystick axis index for D-pad up/down. Use -1 to disable axis input.",
            ),
            DeclareLaunchArgument(
                "dpad_axes_swapped",
                default_value="false",
                description="Set true if D-pad left/right and up/down are swapped by the joystick driver.",
            ),
            DeclareLaunchArgument(
                "dpad_y_inverted",
                default_value="false",
                description="Set true if D-pad up lowers the body and D-pad down raises it.",
            ),
            DeclareLaunchArgument(
                "hi_wave_button",
                default_value="2",
                description="Joystick button index that starts the hi-wave animation.",
            ),
            DeclareLaunchArgument(
                "tripod_button",
                default_value="9",
                description="Joystick button index that selects tripod gait.",
            ),
            DeclareLaunchArgument(
                "send_hardware",
                default_value="false",
                description="Send joystick movement commands to the master ESP32 over UDP.",
            ),
            DeclareLaunchArgument(
                "esp_host",
                default_value="",
                description="Master ESP32 IP address for UDP hardware output.",
            ),
            DeclareLaunchArgument(
                "esp_port",
                default_value="4210",
                description="Master ESP32 UDP control port.",
            ),
            DeclareLaunchArgument(
                "hardware_rate_hz",
                default_value="20.0",
                description="Maximum UDP hardware command send rate.",
            ),
            DeclareLaunchArgument("world", default_value=default_world),
            OpaqueFunction(function=launch_setup),
        ]
    )
