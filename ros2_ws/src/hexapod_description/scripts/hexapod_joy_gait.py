#!/usr/bin/env python3
"""Joystick-driven kinematic gait publisher for the hexapod URDF."""

import math
import socket
from dataclasses import dataclass

import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import Imu, JointState, Joy
from tf2_ros import TransformBroadcaster


COXA_LENGTH = 51.0
FEMUR_LENGTH = 65.0
TIBIA_LENGTH = 121.0
TRAVEL = 30.0

HOME_X = [82.0, 0.0, -82.0, -82.0, 0.0, 82.0]
HOME_Y = [82.0, 116.0, 82.0, -82.0, -116.0, -82.0]
HOME_Z = [-80.0, -80.0, -80.0, -80.0, -80.0, -80.0]

BODY_X = [110.4, 0.0, -110.4, -110.4, 0.0, 110.4]
BODY_Y = [58.4, 90.8, 58.4, -58.4, -90.8, -58.4]

COXA_CAL = [2.0, -1.0, -1.0, -3.0, -2.0, -3.0]
FEMUR_CAL = [4.0, -2.0, 0.0, -1.0, 0.0, 0.0]
TIBIA_CAL = [0.0, -3.0, -3.0, -2.0, -3.0, -1.0]

JOINT_LIMITS = {
    "coxa": (-0.785, 0.785),
    "femur": (-1.047, 0.524),
    "tibia": (-1.571, 0.0),
}

GAIT_PHASES = {
    "tripod": [0.0, 0.5, 0.0, 0.5, 0.0, 0.5],
    "wave": [0.0, 1.0 / 6.0, 2.0 / 6.0, 3.0 / 6.0, 4.0 / 6.0, 5.0 / 6.0],
    "ripple": [1.0 / 6.0, 5.0 / 6.0, 3.0 / 6.0, 0.0, 2.0 / 6.0, 4.0 / 6.0],
    "tetrapod": [0.0, 2.0 / 3.0, 1.0 / 3.0, 0.0, 1.0 / 3.0, 2.0 / 3.0],
}
GAIT_IDS = {
    "tripod": 0,
    "wave": 1,
    "ripple": 2,
    "tetrapod": 3,
}
GAIT_ORDER = ["tripod", "wave", "ripple", "tetrapod"]

DEFAULT_MOTION_DEADBAND = 0.20
MG996R_SAFE_SERVO_MIN_DEG = 15.0
MG996R_SAFE_SERVO_MAX_DEG = 165.0
# Keep stance offsets inside a conservative MG996R working range. The standing
# pose stays away from the 0/180 degree endpoints and leaves room for gait lift.
BODY_HEIGHT_MIN_MM = -10.0
BODY_HEIGHT_MAX_MM = 50.0
BODY_HEIGHT_DEFAULT_MM = 10.0
BODY_HEIGHT_STEP_MM = 5.0
SIT_BODY_HEIGHT_MM = -30.0
SIT_FOOT_SCALE = 1.30
STANCE_ADJUST_HOLD_SEC = 0.35
JOY_TIMEOUT_SEC = 0.5
JOY_STATUS_RATE_HZ = 1.0
MOVING_EPSILON = 0.001
IMU_TILT_MAX_DEG = 10.0
IMU_TILT_DEADBAND_DEG = 3.0
IMU_TILT_TIMEOUT_SEC = 0.45
IMU_TILT_RESPONSE_SEC = 0.18
IMU_TILT_MAX_Z_MM = 22.0
IMU_TILT_ACCEL_MIN = 4.0
IMU_TILT_ACCEL_MAX = 16.0
IMU_TILT_MODE_BUTTON = 3
IMU_TILT_LOCKOUT_SEC = 2.0

HI_WAVE_LEG = 1
HI_WAVE_DURATION = 3.5
HI_WAVE_CYCLE = 0.85
HI_WAVE_COXA_SWING_RAD = math.radians(20.0)
HI_WAVE_FEMUR_LIFT_RAD = -0.75
HI_WAVE_TIBIA_FOLD_RAD = 0.0


@dataclass
class Command:
    x: float = 0.0
    y: float = 0.0
    yaw: float = 0.0


@dataclass
class BodyTilt:
    roll: float = 0.0
    pitch: float = 0.0


def clamp(value, low, high):
    return max(low, min(high, value))


def apply_deadband(value, deadband):
    if abs(value) <= deadband:
        return 0.0
    sign = 1.0 if value > 0.0 else -1.0
    return sign * (abs(value) - deadband) / (1.0 - deadband)


def normalize_centered_axis(value, center):
    value = clamp(value, -1.0, 1.0)
    center = clamp(center, -1.0, 1.0)
    if value >= center:
        span = 1.0 - center
    else:
        span = center + 1.0
    if span <= 1e-6:
        return 0.0
    return clamp((value - center) / span, -1.0, 1.0)


def wrap_angle(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def angle_delta(angle, reference):
    return wrap_angle(angle - reference)


def blend_angle(current, target, target_weight):
    return wrap_angle(current + angle_delta(target, current) * target_weight)


def apply_angle_deadband(value, deadband):
    if abs(value) <= deadband:
        return 0.0
    sign = 1.0 if value > 0.0 else -1.0
    return sign * (abs(value) - deadband)


def quaternion_from_euler(roll, pitch, yaw):
    cr = math.cos(roll * 0.5)
    sr = math.sin(roll * 0.5)
    cp = math.cos(pitch * 0.5)
    sp = math.sin(pitch * 0.5)
    cy = math.cos(yaw * 0.5)
    sy = math.sin(yaw * 0.5)
    return (
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
        cr * cp * cy + sr * sp * sy,
    )


def parse_axis_candidates(value):
    if isinstance(value, (list, tuple)):
        parts = value
    else:
        parts = str(value).split(",")

    candidates = []
    for part in parts:
        try:
            candidates.append(int(str(part).strip()))
        except ValueError:
            continue
    return candidates


def parameter_bool(value):
    if isinstance(value, bool):
        return value
    if isinstance(value, str):
        return value.strip().lower() in ("1", "true", "yes", "on")
    return bool(value)


def servo_ik_degrees(leg, x, y, z):
    l0 = math.hypot(x, y) - COXA_LENGTH
    l3 = math.hypot(l0, z)
    l3 = clamp(l3, abs(TIBIA_LENGTH - FEMUR_LENGTH) + 0.001, TIBIA_LENGTH + FEMUR_LENGTH - 0.001)

    phi_tibia = math.acos(
        clamp(
            (FEMUR_LENGTH**2 + TIBIA_LENGTH**2 - l3**2)
            / (2.0 * FEMUR_LENGTH * TIBIA_LENGTH),
            -1.0,
            1.0,
        )
    )
    theta_tibia = math.degrees(phi_tibia) - 23.0 + TIBIA_CAL[leg]

    gamma_femur = math.atan2(z, l0)
    phi_femur = math.acos(
        clamp(
            (FEMUR_LENGTH**2 + l3**2 - TIBIA_LENGTH**2) / (2.0 * FEMUR_LENGTH * l3),
            -1.0,
            1.0,
        )
    )
    theta_femur = math.degrees(phi_femur + gamma_femur) + 14.0 + 90.0 + FEMUR_CAL[leg]

    theta_coxa = math.degrees(math.atan2(x, y)) + COXA_CAL[leg]
    if leg == 0:
        theta_coxa += 45.0
    elif leg == 1:
        theta_coxa += 90.0
    elif leg == 2:
        theta_coxa += 135.0
    elif leg == 3:
        theta_coxa = theta_coxa + 225.0 if theta_coxa < 0.0 else theta_coxa - 135.0
    elif leg == 4:
        theta_coxa = theta_coxa + 270.0 if theta_coxa < 0.0 else theta_coxa - 90.0
    elif leg == 5:
        theta_coxa = theta_coxa + 315.0 if theta_coxa < 0.0 else theta_coxa - 45.0

    return (
        clamp(theta_coxa, 0.0, 180.0),
        clamp(theta_femur, 0.0, 180.0),
        clamp(theta_tibia, 0.0, 180.0),
    )


HOME_SERVO_DEGREES = [
    servo_ik_degrees(leg, HOME_X[leg], HOME_Y[leg], HOME_Z[leg]) for leg in range(6)
]


class HexapodJoyGait(Node):
    def __init__(self):
        super().__init__("hexapod_joy_gait")
        self.publisher = self.create_publisher(JointState, "joint_states", 10)
        self.subscription = self.create_subscription(Joy, "joy", self.on_joy, 10)
        self.tf_broadcaster = TransformBroadcaster(self)

        self.declare_parameter("left_x_axis", 0)
        self.declare_parameter("right_x_axis", 3)
        self.declare_parameter("right_y_axis", 4)
        self.declare_parameter("right_y_axis_candidates", "4,1,5")
        self.declare_parameter("forward_sign", 1.0)
        self.declare_parameter("strafe_sign", -1.0)
        self.declare_parameter("yaw_sign", -1.0)
        self.declare_parameter("dpad_x_axis", 6)
        self.declare_parameter("dpad_y_axis", 7)
        self.declare_parameter("dpad_axes_swapped", False)
        self.declare_parameter("dpad_y_inverted", False)
        self.declare_parameter("dpad_left_button", 11)
        self.declare_parameter("dpad_right_button", 12)
        self.declare_parameter("dpad_up_button", 13)
        self.declare_parameter("dpad_down_button", 14)
        self.declare_parameter("hi_wave_button", 2)
        self.declare_parameter("tripod_button", 9)
        self.declare_parameter("deadband", DEFAULT_MOTION_DEADBAND)
        self.declare_parameter("rate_hz", 50.0)
        self.declare_parameter("gait", "wave")
        self.declare_parameter("slow", False)
        self.declare_parameter("step_height_multiplier", 1.0)
        self.declare_parameter("body_height_mm", BODY_HEIGHT_DEFAULT_MM)
        self.declare_parameter("publish_base_tf", False)
        self.declare_parameter("base_frame", "base_link")
        self.declare_parameter("odom_frame", "odom")
        self.declare_parameter("linear_speed", 0.10)
        self.declare_parameter("angular_speed", 0.75)
        self.declare_parameter("send_hardware", False)
        self.declare_parameter("esp_host", "")
        self.declare_parameter("esp_port", 4210)
        self.declare_parameter("hardware_rate_hz", 20.0)
        self.declare_parameter("auto_center_axes", True)
        self.declare_parameter("debug_joy", True)
        self.declare_parameter("joy_timeout_sec", JOY_TIMEOUT_SEC)
        self.declare_parameter("status_rate_hz", JOY_STATUS_RATE_HZ)
        self.declare_parameter("imu_topic", "controller/imu")
        self.declare_parameter("imu_tilt_enabled", False)
        self.declare_parameter("imu_tilt_max_deg", IMU_TILT_MAX_DEG)
        self.declare_parameter("imu_tilt_deadband_deg", IMU_TILT_DEADBAND_DEG)
        self.declare_parameter("imu_tilt_timeout_sec", IMU_TILT_TIMEOUT_SEC)
        self.declare_parameter("imu_tilt_response_sec", IMU_TILT_RESPONSE_SEC)
        self.declare_parameter("imu_tilt_max_z_mm", IMU_TILT_MAX_Z_MM)
        self.declare_parameter("imu_tilt_accel_min", IMU_TILT_ACCEL_MIN)
        self.declare_parameter("imu_tilt_accel_max", IMU_TILT_ACCEL_MAX)
        self.declare_parameter("imu_tilt_gyro_weight", 0.85)
        self.declare_parameter("imu_tilt_axes_swapped", False)
        self.declare_parameter("imu_tilt_axis_rotation_deg", 0.0)
        self.declare_parameter("imu_tilt_roll_sign", 1.0)
        self.declare_parameter("imu_tilt_pitch_sign", 1.0)
        self.declare_parameter("imu_tilt_button", IMU_TILT_MODE_BUTTON)
        self.declare_parameter("imu_tilt_lockout_sec", IMU_TILT_LOCKOUT_SEC)

        self.left_x_axis = int(self.get_parameter("left_x_axis").value)
        self.right_x_axis = int(self.get_parameter("right_x_axis").value)
        self.right_y_axis = int(self.get_parameter("right_y_axis").value)
        if self.right_y_axis < 0:
            self.right_y_axis_candidates = []
        else:
            self.right_y_axis_candidates = self.unique_axes(
                [self.right_y_axis]
                + parse_axis_candidates(
                    self.get_parameter("right_y_axis_candidates").value
                )
            )
        self.forward_sign = self.axis_sign(self.get_parameter("forward_sign").value)
        self.strafe_sign = self.axis_sign(self.get_parameter("strafe_sign").value)
        self.yaw_sign = self.axis_sign(self.get_parameter("yaw_sign").value)
        self.dpad_x_axis = int(self.get_parameter("dpad_x_axis").value)
        self.dpad_y_axis = int(self.get_parameter("dpad_y_axis").value)
        self.dpad_axes_swapped = parameter_bool(
            self.get_parameter("dpad_axes_swapped").value
        )
        if self.dpad_axes_swapped:
            self.dpad_x_axis, self.dpad_y_axis = self.dpad_y_axis, self.dpad_x_axis
        self.dpad_y_inverted = parameter_bool(
            self.get_parameter("dpad_y_inverted").value
        )
        self.dpad_left_button = int(self.get_parameter("dpad_left_button").value)
        self.dpad_right_button = int(self.get_parameter("dpad_right_button").value)
        self.dpad_up_button = int(self.get_parameter("dpad_up_button").value)
        self.dpad_down_button = int(self.get_parameter("dpad_down_button").value)
        self.hi_wave_button = int(self.get_parameter("hi_wave_button").value)
        self.tripod_button = int(self.get_parameter("tripod_button").value)
        self.deadband = clamp(float(self.get_parameter("deadband").value), 0.0, 0.95)
        self.gait = str(self.get_parameter("gait").value)
        self.slow = parameter_bool(self.get_parameter("slow").value)
        self.step_height_multiplier = float(self.get_parameter("step_height_multiplier").value)
        self.body_height_mm = clamp(
            float(self.get_parameter("body_height_mm").value),
            BODY_HEIGHT_MIN_MM,
            BODY_HEIGHT_MAX_MM,
        )
        self.publish_base_tf = parameter_bool(
            self.get_parameter("publish_base_tf").value
        )
        self.base_frame = str(self.get_parameter("base_frame").value)
        self.odom_frame = str(self.get_parameter("odom_frame").value)
        self.linear_speed = float(self.get_parameter("linear_speed").value)
        self.angular_speed = float(self.get_parameter("angular_speed").value)
        self.send_hardware = parameter_bool(self.get_parameter("send_hardware").value)
        self.esp_host = str(self.get_parameter("esp_host").value)
        self.esp_port = int(self.get_parameter("esp_port").value)
        hardware_rate_hz = float(self.get_parameter("hardware_rate_hz").value)
        self.hardware_period = 1.0 / hardware_rate_hz if hardware_rate_hz > 0.0 else 0.05
        self.auto_center_axes = parameter_bool(
            self.get_parameter("auto_center_axes").value
        )
        self.debug_joy = parameter_bool(self.get_parameter("debug_joy").value)
        self.joy_timeout_sec = max(0.0, float(self.get_parameter("joy_timeout_sec").value))
        status_rate_hz = float(self.get_parameter("status_rate_hz").value)
        self.status_period = 1.0 / status_rate_hz if status_rate_hz > 0.0 else 0.0
        self.imu_topic = str(self.get_parameter("imu_topic").value)
        self.imu_tilt_enabled = parameter_bool(
            self.get_parameter("imu_tilt_enabled").value
        )
        self.imu_tilt_max_rad = math.radians(
            max(0.0, float(self.get_parameter("imu_tilt_max_deg").value))
        )
        self.imu_tilt_deadband_rad = math.radians(
            max(0.0, float(self.get_parameter("imu_tilt_deadband_deg").value))
        )
        self.imu_tilt_timeout_sec = max(
            0.0, float(self.get_parameter("imu_tilt_timeout_sec").value)
        )
        self.imu_tilt_response_sec = max(
            0.0, float(self.get_parameter("imu_tilt_response_sec").value)
        )
        self.imu_tilt_max_z_mm = max(
            0.0, float(self.get_parameter("imu_tilt_max_z_mm").value)
        )
        self.imu_tilt_accel_min = max(
            0.0, float(self.get_parameter("imu_tilt_accel_min").value)
        )
        self.imu_tilt_accel_max = max(
            self.imu_tilt_accel_min,
            float(self.get_parameter("imu_tilt_accel_max").value),
        )
        self.imu_tilt_gyro_weight = clamp(
            float(self.get_parameter("imu_tilt_gyro_weight").value), 0.0, 1.0
        )
        self.imu_tilt_axes_swapped = parameter_bool(
            self.get_parameter("imu_tilt_axes_swapped").value
        )
        self.imu_tilt_axis_rotation_rad = math.radians(
            float(self.get_parameter("imu_tilt_axis_rotation_deg").value)
        )
        self.imu_tilt_roll_sign = self.axis_sign(
            self.get_parameter("imu_tilt_roll_sign").value
        )
        self.imu_tilt_pitch_sign = self.axis_sign(
            self.get_parameter("imu_tilt_pitch_sign").value
        )
        self.imu_tilt_button = int(self.get_parameter("imu_tilt_button").value)
        self.imu_tilt_lockout_sec = max(
            0.0, float(self.get_parameter("imu_tilt_lockout_sec").value)
        )

        self.command = Command()
        self.phase = 0.0
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.last_buttons = []
        self.last_axes = []
        self.axis_centers = {}
        self.last_raw_motion = Command()
        self.last_centered_motion = Command()
        self.last_active_buttons = []
        self.active_forward_axis = self.right_y_axis
        self.last_joy_time = None
        self.joy_timeout_logged = False
        self.last_status_time = self.get_clock().now()
        self.last_moving = False
        self.hi_wave_time = 0.0
        self.hi_wave_phase = 0.0
        self.last_time = self.get_clock().now()
        self.last_hardware_send_time = self.last_time
        self.last_hardware_tilt_send_time = self.last_time
        self.last_hardware_stance_send_time = self.last_time
        self.last_hardware_wave_send_time = self.last_time
        self.last_hardware_sit_send_time = self.last_time
        self.last_hardware_calibration_send_time = self.last_time
        self.last_hardware_payload = None
        self.last_hardware_tilt_payload = None
        self.last_hardware_stance_payload = None
        self.last_hardware_wave_payload = None
        self.last_hardware_sit_payload = None
        self.last_hardware_calibration_payload = None
        self.hardware_seq = 0
        self.hardware_error_logged = False
        self.hardware_socket = None
        self.hardware_address = None
        self.stance_hold_time = 0.0
        self.imu_tilt_mode_active = False
        self.imu_tilt_target = BodyTilt()
        self.imu_tilt_current = BodyTilt()
        self.imu_tilt_neutral_roll = 0.0
        self.imu_tilt_neutral_pitch = 0.0
        self.imu_tilt_est_roll = 0.0
        self.imu_tilt_est_pitch = 0.0
        self.imu_tilt_calibrated = False
        self.last_imu_time = None
        self.last_imu_sample_time = None
        self.imu_tilt_timeout_logged = False
        self.imu_tilt_invalid_logged = False
        self.imu_tilt_lockout_active = False
        self.control_lockout_until_ns = 0
        self.control_lockout_logged = False
        self.sit_mode_active = False
        self.calibration_mode_active = False
        self.imu_subscription = self.create_subscription(
            Imu, self.imu_topic, self.on_imu, 10
        )

        if self.send_hardware:
            if self.esp_host:
                self.hardware_socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
                self.hardware_socket.setblocking(False)
                self.hardware_address = (self.esp_host, self.esp_port)
                self.get_logger().info(
                    f"Hardware UDP output enabled: {self.esp_host}:{self.esp_port}"
                )
                self.send_hardware_stance_packet(force=True)
            else:
                self.get_logger().warn(
                    "send_hardware is true, but esp_host is empty. Hardware UDP output is disabled."
                )

        self.joint_names = []
        for leg in range(1, 7):
            self.joint_names.extend(
                [f"coxa_joint_{leg}", f"femur_joint_{leg}", f"tibia_joint_{leg}"]
            )

        rate_hz = float(self.get_parameter("rate_hz").value)
        self.timer = self.create_timer(1.0 / rate_hz, self.publish_state)
        self.get_logger().info(
            "Hexapod joystick gait ready: right stick translates, left stick X rotates, d-pad up/down changes height."
        )
        self.get_logger().info(
            f"Motion deadband: {self.deadband:.2f}; body height clamp: "
            f"{BODY_HEIGHT_MIN_MM:+.0f}..{BODY_HEIGHT_MAX_MM:+.0f} mm "
            f"(MG996R stance margin {MG996R_SAFE_SERVO_MIN_DEG:.0f}-"
            f"{MG996R_SAFE_SERVO_MAX_DEG:.0f} deg)."
        )
        self.get_logger().info(
            "Movement axes: "
            f"forward=right_y_axis[{self.right_y_axis}], "
            f"forward_candidates={self.right_y_axis_candidates}, "
            f"strafe=right_x_axis[{self.right_x_axis}], "
            f"yaw=left_x_axis[{self.left_x_axis}], "
            f"dpad x/y=({self.dpad_x_axis},{self.dpad_y_axis}), "
            f"signs f/s/y=({self.forward_sign:+.0f},{self.strafe_sign:+.0f},"
            f"{self.yaw_sign:+.0f}), "
            f"auto_center_axes={self.auto_center_axes}, debug_joy={self.debug_joy}."
        )
        self.get_logger().info(
            "Controls: right stick up/down=forward/back, right stick left/right=strafe, "
            "left stick left/right=rotate, cross=stop, triangle=hi-wave, "
            "options/start=tripod, square=wave or IMU tilt toggle, circle=ripple, R1=tetrapod, "
            "L1=slow, d-pad up/down=stance, d-pad left=sit/stand, d-pad right=calibrated 90."
        )
        if self.imu_tilt_enabled:
            self.get_logger().info(
                "Controller IMU tilt enabled: "
                f"topic=/{self.imu_topic.lstrip('/')}, "
                f"limit={math.degrees(self.imu_tilt_max_rad):.1f} deg, "
                f"deadband={math.degrees(self.imu_tilt_deadband_rad):.1f} deg, "
                f"timeout={self.imu_tilt_timeout_sec:.2f}s, "
                f"axes_swapped={self.imu_tilt_axes_swapped}, "
                f"axis_rotation={math.degrees(self.imu_tilt_axis_rotation_rad):+.1f} deg, "
                f"button={self.imu_tilt_button}, "
                f"lockout={self.imu_tilt_lockout_sec:.1f}s."
            )

    def unique_axes(self, axes):
        unique = []
        for axis in axes:
            if axis >= 0 and axis not in unique:
                unique.append(axis)
        return unique

    def axis_sign(self, value):
        try:
            return 1.0 if float(value) >= 0.0 else -1.0
        except (TypeError, ValueError):
            return 1.0

    def destroy_node(self):
        if self.hardware_socket is not None:
            self.send_hardware_calibration_packet(force=True, mode=0)
            self.send_hardware_sit_packet(force=True, active=False)
            self.send_hardware_tilt_packet(force=True, active=False)
            self.send_hardware_wave_packet(force=True, active=False)
            self.send_hardware_packet(force=True, stop=True)
            self.hardware_socket.close()
            self.hardware_socket = None
        super().destroy_node()

    def axis(self, msg, index):
        if index < 0 or index >= len(msg.axes):
            return 0.0
        return float(msg.axes[index])

    def movement_axis(self, msg, index):
        value = self.axis(msg, index)
        if index < 0 or not self.auto_center_axes:
            return value
        if index not in self.axis_centers:
            self.axis_centers[index] = value
            self.get_logger().info(
                f"Auto-centered movement axis {index} at {value:+.3f}"
        )
        return normalize_centered_axis(value, self.axis_centers[index])

    def forward_axis(self, msg):
        usable_candidates = [
            axis
            for axis in self.right_y_axis_candidates
            if 0 <= axis < len(msg.axes)
        ]
        if not usable_candidates:
            return 0.0

        selected_axis = usable_candidates[0]
        selected_value = self.movement_axis(msg, selected_axis)
        for axis in usable_candidates[1:]:
            value = self.movement_axis(msg, axis)
            if abs(value) > abs(selected_value):
                selected_axis = axis
                selected_value = value

        if selected_axis != self.active_forward_axis and abs(selected_value) > self.deadband:
            self.get_logger().info(f"Forward/back axis active: {selected_axis}")
        self.active_forward_axis = selected_axis
        return selected_value

    def button(self, msg, index):
        if index < 0 or index >= len(msg.buttons):
            return False
        return bool(msg.buttons[index])

    def pressed(self, msg, index):
        old = index < len(self.last_buttons) and bool(self.last_buttons[index])
        return self.button(msg, index) and not old

    def axis_pressed(self, msg, index, direction, threshold=0.5):
        if index < 0:
            return False
        old = float(self.last_axes[index]) if index < len(self.last_axes) else 0.0
        value = self.axis(msg, index)
        if direction > 0.0:
            return value >= threshold and old < threshold
        return value <= -threshold and old > -threshold

    def adjust_body_height(self, delta_mm):
        old_height = self.body_height_mm
        self.body_height_mm = clamp(
            self.body_height_mm + delta_mm,
            BODY_HEIGHT_MIN_MM,
            BODY_HEIGHT_MAX_MM,
        )
        if self.body_height_mm != old_height:
            self.get_logger().info(f"Body height offset: {self.body_height_mm:+.0f} mm")
            return True
        return False

    def hold_for_stance_adjustment(self, send_stance=False):
        self.command = Command()
        self.phase = 0.0
        self.stop_hi_wave()
        self.stance_hold_time = STANCE_ADJUST_HOLD_SEC
        self.send_hardware_packet(force=True, stop=True)
        if send_stance:
            self.send_hardware_stance_packet(force=True)

    def clear_tilt_for_special_mode(self):
        self.imu_tilt_mode_active = False
        self.imu_tilt_target = BodyTilt()
        self.imu_tilt_current = BodyTilt()
        self.control_lockout_until_ns = 0
        self.control_lockout_logged = False
        self.send_hardware_tilt_packet(force=True, active=False)

    def enter_sit_mode(self):
        self.sit_mode_active = True
        self.calibration_mode_active = False
        self.suppress_motion()
        self.stop_hi_wave()
        self.stance_hold_time = 0.0
        self.clear_tilt_for_special_mode()
        self.send_hardware_calibration_packet(force=True, mode=0)
        self.send_hardware_wave_packet(force=True, active=False)
        self.send_hardware_packet(force=True, stop=True)
        self.send_hardware_sit_packet(force=True, active=True)
        self.get_logger().info("Sit mode enabled. Walking and other motion are suppressed.")

    def exit_sit_mode(self):
        if not self.sit_mode_active:
            return
        self.sit_mode_active = False
        self.suppress_motion()
        self.stance_hold_time = 0.0
        self.send_hardware_sit_packet(force=True, active=False)
        self.send_hardware_packet(force=True, stop=True)
        self.get_logger().info("Sit mode disabled. Returning to home stance.")

    def toggle_sit_mode(self):
        if self.sit_mode_active:
            self.exit_sit_mode()
        else:
            self.enter_sit_mode()

    def enter_calibration_mode(self):
        self.calibration_mode_active = True
        self.sit_mode_active = False
        self.suppress_motion()
        self.stop_hi_wave()
        self.stance_hold_time = 0.0
        self.clear_tilt_for_special_mode()
        self.send_hardware_sit_packet(force=True, active=False)
        self.send_hardware_wave_packet(force=True, active=False)
        self.send_hardware_packet(force=True, stop=True)
        self.send_hardware_calibration_packet(force=True, mode=90)
        self.get_logger().info(
            "Calibration mode enabled. Hardware servos are commanded to calibrated 90."
        )

    def exit_calibration_mode(self):
        if not self.calibration_mode_active:
            return
        self.calibration_mode_active = False
        self.suppress_motion()
        self.stance_hold_time = 0.0
        self.send_hardware_calibration_packet(force=True, mode=0)
        self.send_hardware_packet(force=True, stop=True)
        self.get_logger().info("Calibration mode disabled. Returning to home stance.")

    def exit_special_modes(self):
        had_special = (
            self.calibration_mode_active
            or self.sit_mode_active
            or self.imu_tilt_mode_active
            or self.hi_wave_time > 0.0
        )
        if self.calibration_mode_active:
            self.exit_calibration_mode()
        else:
            self.send_hardware_calibration_packet(force=True, mode=0)
        if self.sit_mode_active:
            self.exit_sit_mode()
        else:
            self.send_hardware_sit_packet(force=True, active=False)
        if self.imu_tilt_mode_active:
            self.disable_imu_tilt_mode()
        else:
            self.clear_tilt_for_special_mode()
        self.stop_hi_wave()
        self.send_hardware_wave_packet(force=True, active=False)
        self.send_hardware_packet(force=True, stop=True)
        return had_special

    def cycle_gait(self, direction):
        try:
            index = GAIT_ORDER.index(self.gait)
        except ValueError:
            index = 0
        self.gait = GAIT_ORDER[(index + direction) % len(GAIT_ORDER)]
        self.get_logger().info(f"Gait: {self.gait}")

    def start_hi_wave(self):
        self.command = Command()
        self.phase = 0.0
        self.hi_wave_time = HI_WAVE_DURATION
        self.hi_wave_phase = 0.0
        self.send_hardware_packet(force=True, stop=True)
        self.send_hardware_wave_packet(force=True, active=True)
        self.get_logger().info("Hi wave animation")

    def stop_hi_wave(self):
        was_active = self.hi_wave_time > 0.0
        self.hi_wave_time = 0.0
        self.hi_wave_phase = 0.0
        if was_active:
            self.send_hardware_wave_packet(force=True, active=False)

    def body_height_z(self, z):
        return z - self.body_height_mm

    def sit_z(self, z):
        return z - SIT_BODY_HEIGHT_MM

    def sit_feet(self):
        return [
            (
                HOME_X[leg] * SIT_FOOT_SCALE,
                HOME_Y[leg] * SIT_FOOT_SCALE,
                self.sit_z(HOME_Z[leg]),
            )
            for leg in range(6)
        ]

    def calibration_joint_positions(self):
        positions = []
        for leg in range(6):
            servo = (
                90.0 + COXA_CAL[leg],
                90.0 + FEMUR_CAL[leg],
                90.0 + TIBIA_CAL[leg],
            )
            home = HOME_SERVO_DEGREES[leg]
            positions.extend(
                [
                    clamp(math.radians(servo[0] - home[0]), *JOINT_LIMITS["coxa"]),
                    clamp(math.radians(servo[1] - home[1]), *JOINT_LIMITS["femur"]),
                    clamp(math.radians(servo[2] - home[2]), *JOINT_LIMITS["tibia"]),
                ]
            )
        return positions

    def imu_accel_roll_pitch(self, msg):
        ax = float(msg.linear_acceleration.x)
        ay = float(msg.linear_acceleration.y)
        az = float(msg.linear_acceleration.z)
        accel_mag = math.sqrt(ax * ax + ay * ay + az * az)
        if (
            accel_mag < self.imu_tilt_accel_min
            or accel_mag > self.imu_tilt_accel_max
        ):
            if not self.imu_tilt_invalid_logged:
                self.get_logger().warn(
                    "Controller IMU acceleration outside tilt safety range "
                    f"({accel_mag:.2f} m/s^2); leveling body tilt."
                )
                self.imu_tilt_invalid_logged = True
            return None

        self.imu_tilt_invalid_logged = False
        roll = math.atan2(ay, az)
        pitch = math.atan2(-ax, math.sqrt(ay * ay + az * az))
        return roll, pitch

    def on_imu(self, msg):
        if not self.imu_tilt_enabled:
            return

        now = self.get_clock().now()
        accel_angles = self.imu_accel_roll_pitch(msg)
        if accel_angles is None:
            self.imu_tilt_target = BodyTilt()
            return

        accel_roll, accel_pitch = accel_angles
        if self.last_imu_sample_time is None:
            dt = 0.0
        else:
            dt = clamp(
                (now - self.last_imu_sample_time).nanoseconds / 1e9,
                0.0,
                0.05,
            )
        self.last_imu_sample_time = now

        if not self.imu_tilt_calibrated:
            self.imu_tilt_neutral_roll = accel_roll
            self.imu_tilt_neutral_pitch = accel_pitch
            self.imu_tilt_est_roll = accel_roll
            self.imu_tilt_est_pitch = accel_pitch
            self.imu_tilt_calibrated = True
            self.last_imu_time = now
            self.get_logger().info(
                "Controller IMU tilt neutral calibrated. "
                "Restart/relaunch while holding the controller level to recenter."
            )
            return

        gyro_roll = self.imu_tilt_est_roll + float(msg.angular_velocity.x) * dt
        gyro_pitch = self.imu_tilt_est_pitch + float(msg.angular_velocity.y) * dt
        accel_weight = 1.0 - self.imu_tilt_gyro_weight
        self.imu_tilt_est_roll = blend_angle(gyro_roll, accel_roll, accel_weight)
        self.imu_tilt_est_pitch = blend_angle(gyro_pitch, accel_pitch, accel_weight)

        roll_delta = angle_delta(self.imu_tilt_est_roll, self.imu_tilt_neutral_roll)
        pitch_delta = angle_delta(self.imu_tilt_est_pitch, self.imu_tilt_neutral_pitch)
        if self.imu_tilt_axes_swapped:
            roll_delta, pitch_delta = pitch_delta, roll_delta
        if abs(self.imu_tilt_axis_rotation_rad) > 1e-6:
            c = math.cos(self.imu_tilt_axis_rotation_rad)
            s = math.sin(self.imu_tilt_axis_rotation_rad)
            roll_delta, pitch_delta = (
                roll_delta * c - pitch_delta * s,
                roll_delta * s + pitch_delta * c,
            )
        roll = self.imu_tilt_roll_sign * roll_delta
        pitch = self.imu_tilt_pitch_sign * pitch_delta
        roll = clamp(
            apply_angle_deadband(roll, self.imu_tilt_deadband_rad),
            -self.imu_tilt_max_rad,
            self.imu_tilt_max_rad,
        )
        pitch = clamp(
            apply_angle_deadband(pitch, self.imu_tilt_deadband_rad),
            -self.imu_tilt_max_rad,
            self.imu_tilt_max_rad,
        )
        self.imu_tilt_target = BodyTilt(roll=roll, pitch=pitch)
        self.last_imu_time = now
        self.imu_tilt_timeout_logged = False

    def imu_tilt_locked_out(self):
        if not self.imu_tilt_mode_active:
            return True
        return self.hi_wave_time > 0.0 or self.stance_hold_time > 0.0

    def update_imu_tilt(self, now, dt):
        if not self.imu_tilt_enabled:
            self.imu_tilt_current = BodyTilt()
            return

        target = self.imu_tilt_target
        locked_out = self.imu_tilt_locked_out()
        if locked_out:
            target = BodyTilt()
            if self.imu_tilt_mode_active and not self.imu_tilt_lockout_active:
                self.get_logger().info(
                    "Controller IMU tilt leveling during animation/stance hold."
                )
            self.imu_tilt_lockout_active = True
        else:
            self.imu_tilt_lockout_active = False

        if self.last_imu_time is None:
            target = BodyTilt()
        else:
            elapsed = (now - self.last_imu_time).nanoseconds / 1e9
            if elapsed > self.imu_tilt_timeout_sec:
                target = BodyTilt()
                if not self.imu_tilt_timeout_logged:
                    self.get_logger().warn(
                        f"No controller IMU update for {elapsed:.2f}s; leveling body tilt."
                    )
                    self.imu_tilt_timeout_logged = True

        if self.imu_tilt_response_sec <= 0.0 or dt <= 0.0:
            alpha = 1.0
        else:
            alpha = 1.0 - math.exp(-dt / self.imu_tilt_response_sec)
        self.imu_tilt_current.roll += (
            target.roll - self.imu_tilt_current.roll
        ) * alpha
        self.imu_tilt_current.pitch += (
            target.pitch - self.imu_tilt_current.pitch
        ) * alpha

        if abs(self.imu_tilt_current.roll) < math.radians(0.05):
            self.imu_tilt_current.roll = 0.0
        if abs(self.imu_tilt_current.pitch) < math.radians(0.05):
            self.imu_tilt_current.pitch = 0.0

    def imu_tilt_status(self, now):
        if not self.imu_tilt_enabled:
            return "imu_tilt=off"
        if not self.imu_tilt_mode_active:
            state = "inactive"
        elif self.imu_tilt_locked_out():
            state = "lockout"
        elif self.last_imu_time is None or not self.imu_tilt_calibrated:
            state = "waiting"
        else:
            elapsed = (now - self.last_imu_time).nanoseconds / 1e9
            state = "timeout" if elapsed > self.imu_tilt_timeout_sec else "ok"
        return (
            f"imu_tilt={state}; "
            f"tilt r/p=({math.degrees(self.imu_tilt_current.roll):+.1f},"
            f"{math.degrees(self.imu_tilt_current.pitch):+.1f})deg"
        )

    def body_tilt_z_offset(self, leg):
        if not self.imu_tilt_enabled or self.imu_tilt_max_z_mm <= 0.0:
            return 0.0
        roll = self.imu_tilt_current.roll
        pitch = self.imu_tilt_current.pitch
        if abs(roll) < 1e-6 and abs(pitch) < 1e-6:
            return 0.0
        dz = BODY_X[leg] * math.sin(pitch) - BODY_Y[leg] * math.sin(roll)
        return clamp(dz, -self.imu_tilt_max_z_mm, self.imu_tilt_max_z_mm)

    def apply_body_tilt(self, leg, x, y, z):
        return x, y, z + self.body_tilt_z_offset(leg)

    def start_control_lockout(self):
        now_ns = self.get_clock().now().nanoseconds
        self.control_lockout_until_ns = now_ns + int(self.imu_tilt_lockout_sec * 1e9)
        self.control_lockout_logged = False

    def control_lockout_active(self, now):
        if self.control_lockout_until_ns <= now.nanoseconds:
            return False
        if not self.control_lockout_logged:
            remaining = (self.control_lockout_until_ns - now.nanoseconds) / 1e9
            self.get_logger().info(
                f"Control input lockout active for {remaining:.1f}s."
            )
            self.control_lockout_logged = True
        return True

    def suppress_motion(self):
        self.command = Command()
        self.last_raw_motion = Command()
        self.last_centered_motion = Command()
        self.phase = 0.0

    def enable_imu_tilt_mode(self):
        self.imu_tilt_mode_active = True
        self.suppress_motion()
        self.stop_hi_wave()
        self.stance_hold_time = 0.0
        self.start_control_lockout()
        self.send_hardware_wave_packet(force=True, active=False)
        self.send_hardware_packet(force=True, stop=True)
        self.send_hardware_tilt_packet(force=True, active=True)
        self.get_logger().info(
            "Controller IMU tilt mode enabled. Walking and gait controls are suppressed."
        )

    def disable_imu_tilt_mode(self):
        self.imu_tilt_mode_active = False
        self.imu_tilt_target = BodyTilt()
        self.imu_tilt_current = BodyTilt()
        self.suppress_motion()
        self.stop_hi_wave()
        self.stance_hold_time = 0.0
        self.start_control_lockout()
        self.send_hardware_wave_packet(force=True, active=False)
        self.send_hardware_tilt_packet(force=True, active=False)
        self.send_hardware_packet(force=True, stop=True)
        self.get_logger().info(
            "Controller IMU tilt mode disabled. Returning to straight home pose."
        )

    def toggle_imu_tilt_mode(self):
        if not self.imu_tilt_enabled:
            self.get_logger().warn(
                "IMU tilt button pressed, but imu_tilt_enabled is false."
            )
            return
        if self.imu_tilt_mode_active:
            self.disable_imu_tilt_mode()
        else:
            self.enable_imu_tilt_mode()

    def remember_joy_state(self, msg):
        self.last_buttons = list(msg.buttons)
        self.last_axes = list(msg.axes)

    def on_joy(self, msg):
        now = self.get_clock().now()
        self.last_joy_time = now
        self.joy_timeout_logged = False

        pressed_buttons = [
            index
            for index in range(len(msg.buttons))
            if self.pressed(msg, index)
        ]
        self.last_active_buttons = [
            index
            for index, value in enumerate(msg.buttons)
            if bool(value)
        ]
        if pressed_buttons:
            self.get_logger().info(f"Buttons pressed: {pressed_buttons}")

        # Common PlayStation/Linux joy mapping: cross=0, circle=1, triangle=2,
        # square=3, L1=4, R1=5, options/start=9. D-pad may appear as axes 6/7
        # or buttons 11-14 depending on the controller and driver.
        if self.pressed(msg, 0):
            self.suppress_motion()
            self.exit_special_modes()
            self.remember_joy_state(msg)
            return

        tilt_toggle_pressed = self.pressed(msg, self.imu_tilt_button)
        if self.imu_tilt_enabled and tilt_toggle_pressed:
            if self.sit_mode_active or self.calibration_mode_active:
                self.suppress_motion()
                self.remember_joy_state(msg)
                return
            if not self.control_lockout_active(now):
                self.toggle_imu_tilt_mode()
            self.remember_joy_state(msg)
            return

        if self.control_lockout_active(now) or self.imu_tilt_mode_active:
            self.suppress_motion()
            self.remember_joy_state(msg)
            return

        dpad_left_pressed = self.axis_pressed(
            msg, self.dpad_x_axis, -1.0
        ) or self.pressed(msg, self.dpad_left_button)
        dpad_right_pressed = self.axis_pressed(
            msg, self.dpad_x_axis, 1.0
        ) or self.pressed(msg, self.dpad_right_button)
        if dpad_left_pressed:
            self.toggle_sit_mode()
            self.remember_joy_state(msg)
            return
        if dpad_right_pressed:
            self.enter_calibration_mode()
            self.remember_joy_state(msg)
            return

        if self.sit_mode_active or self.calibration_mode_active:
            self.suppress_motion()
            self.remember_joy_state(msg)
            return

        forward_axis_value = self.forward_axis(msg)
        raw_forward = self.forward_sign * self.axis(msg, self.active_forward_axis)
        raw_strafe = self.strafe_sign * self.axis(msg, self.right_x_axis)
        raw_yaw = self.yaw_sign * self.axis(msg, self.left_x_axis)
        forward = self.forward_sign * forward_axis_value
        strafe = self.strafe_sign * self.movement_axis(msg, self.right_x_axis)
        yaw = self.yaw_sign * self.movement_axis(msg, self.left_x_axis)
        self.last_raw_motion = Command(raw_forward, raw_strafe, raw_yaw)
        self.last_centered_motion = Command(forward, strafe, yaw)
        self.command = Command(
            apply_deadband(forward, self.deadband),
            apply_deadband(strafe, self.deadband),
            apply_deadband(yaw, self.deadband),
        )

        if self.pressed(msg, self.tripod_button):
            self.gait = "tripod"
        if self.pressed(msg, 3) and not (
            self.imu_tilt_enabled and self.imu_tilt_button == 3
        ):
            self.gait = "wave"
        if self.pressed(msg, 1):
            self.gait = "ripple"
        if self.pressed(msg, 5):
            self.gait = "tetrapod"
        if self.pressed(msg, 4):
            self.slow = not self.slow
        if self.pressed(msg, self.hi_wave_button):
            self.start_hi_wave()

        dpad_up_direction = -1.0 if self.dpad_y_inverted else 1.0
        dpad_down_direction = -dpad_up_direction
        stance_input_active = (
            self.axis_pressed(msg, self.dpad_y_axis, dpad_up_direction)
            or self.axis_pressed(msg, self.dpad_y_axis, dpad_down_direction)
            or abs(self.axis(msg, self.dpad_y_axis)) >= 0.5
            or self.button(msg, self.dpad_up_button)
            or self.button(msg, self.dpad_down_button)
        )
        stance_changed = False

        if self.axis_pressed(msg, self.dpad_y_axis, dpad_up_direction) or self.pressed(
            msg, self.dpad_up_button
        ):
            stance_changed = self.adjust_body_height(BODY_HEIGHT_STEP_MM) or stance_changed
        if self.axis_pressed(msg, self.dpad_y_axis, dpad_down_direction) or self.pressed(
            msg, self.dpad_down_button
        ):
            stance_changed = self.adjust_body_height(-BODY_HEIGHT_STEP_MM) or stance_changed
        if stance_input_active or stance_changed:
            self.hold_for_stance_adjustment(send_stance=stance_changed)
        self.remember_joy_state(msg)

    def command_is_moving(self):
        return (
            abs(self.command.x) > MOVING_EPSILON
            or abs(self.command.y) > MOVING_EPSILON
            or abs(self.command.yaw) > MOVING_EPSILON
        )

    def stop_for_joy_timeout(self, now):
        if self.joy_timeout_sec <= 0.0 or self.last_joy_time is None:
            return
        elapsed = (now - self.last_joy_time).nanoseconds / 1e9
        if elapsed <= self.joy_timeout_sec:
            return
        if self.command_is_moving() or not self.joy_timeout_logged:
            self.command = Command()
            self.phase = 0.0
            self.send_hardware_packet(force=True, stop=True)
            self.get_logger().warn(
                f"No joystick update for {elapsed:.2f}s; stopping movement."
            )
            self.joy_timeout_logged = True

    def movement_text(self, moving):
        if self.calibration_mode_active:
            return "calibrated 90"
        if self.sit_mode_active:
            return "sit"
        if self.imu_tilt_mode_active:
            return "tilt mode"
        if self.hi_wave_time > 0.0:
            return "hi-wave"
        if self.stance_hold_time > 0.0:
            return "stance adjust hold"
        if not moving:
            return "idle"

        parts = []
        if abs(self.command.x) > MOVING_EPSILON:
            parts.append("forward" if self.command.x > 0.0 else "backward")
        if abs(self.command.y) > MOVING_EPSILON:
            parts.append("strafe right" if self.command.y > 0.0 else "strafe left")
        if abs(self.command.yaw) > MOVING_EPSILON:
            parts.append("rotate right" if self.command.yaw > 0.0 else "rotate left")
        return " + ".join(parts) if parts else "idle"

    def log_movement_status(self, now, moving):
        should_log = moving != self.last_moving
        if self.debug_joy and self.status_period > 0.0:
            elapsed = (now - self.last_status_time).nanoseconds / 1e9
            should_log = should_log or elapsed >= self.status_period
        if not should_log:
            return

        self.get_logger().info(
            f"Movement: {self.movement_text(moving)}; "
            f"gait={self.gait}; slow={self.slow}; "
            f"raw f/s/y=({self.last_raw_motion.x:+.2f},"
            f"{self.last_raw_motion.y:+.2f},{self.last_raw_motion.yaw:+.2f}); "
            f"centered f/s/y=({self.last_centered_motion.x:+.2f},"
            f"{self.last_centered_motion.y:+.2f},"
            f"{self.last_centered_motion.yaw:+.2f}); "
            f"cmd f/s/y=({self.command.x:+.2f},{self.command.y:+.2f},"
            f"{self.command.yaw:+.2f}); "
            f"sit={self.sit_mode_active}; cal90={self.calibration_mode_active}; "
            f"axes f/s/y=({self.active_forward_axis},{self.right_x_axis},"
            f"{self.left_x_axis}); "
            f"buttons={self.last_active_buttons}; "
            f"{self.imu_tilt_status(now)}"
        )
        self.last_status_time = now
        self.last_moving = moving

    def compute_strides(self):
        stride_x = 90.0 * self.command.x
        stride_y = 90.0 * self.command.y
        stride_r = 35.0 * self.command.yaw
        sin_rot_z = math.sin(math.radians(stride_r))
        cos_rot_z = math.cos(math.radians(stride_r))
        return stride_x, stride_y, sin_rot_z, cos_rot_z

    def compute_amplitudes(self, leg, stride_x, stride_y, sin_rot_z, cos_rot_z):
        total_x = HOME_X[leg] + BODY_X[leg]
        total_y = HOME_Y[leg] + BODY_Y[leg]
        rot_offset_x = total_y * sin_rot_z + total_x * cos_rot_z - total_x
        rot_offset_y = total_y * cos_rot_z - total_x * sin_rot_z - total_y
        amp_x = clamp((stride_x + rot_offset_x) / 2.0, -50.0, 50.0)
        amp_y = clamp((stride_y + rot_offset_y) / 2.0, -50.0, 50.0)
        if abs(stride_x + rot_offset_x) > abs(stride_y + rot_offset_y):
            amp_z = self.step_height_multiplier * (stride_x + rot_offset_x) / 4.0
        else:
            amp_z = self.step_height_multiplier * (stride_y + rot_offset_y) / 4.0
        return amp_x, amp_y, amp_z

    def foot_position(self, leg, phase, amp_x, amp_y, amp_z):
        gait = self.gait if self.gait in GAIT_PHASES else "tripod"
        p = (phase + GAIT_PHASES[gait][leg]) % 1.0
        if p < 0.5:
            s = p / 0.5
            x = HOME_X[leg] - amp_x * math.cos(math.pi * s)
            y = HOME_Y[leg] - amp_y * math.cos(math.pi * s)
            z = HOME_Z[leg] + abs(amp_z) * math.sin(math.pi * s)
        else:
            s = (p - 0.5) / 0.5
            x = HOME_X[leg] + amp_x * math.cos(math.pi * s)
            y = HOME_Y[leg] + amp_y * math.cos(math.pi * s)
            z = HOME_Z[leg]
        return self.apply_body_tilt(leg, x, y, self.body_height_z(z))

    def hi_wave_envelope(self):
        elapsed = HI_WAVE_DURATION - self.hi_wave_time
        lift_ramp = min(1.0, max(0.0, elapsed / 0.45))
        lower_ramp = min(1.0, max(0.0, self.hi_wave_time / 0.45))
        return lift_ramp * lower_ramp

    def hi_wave_joint_positions(self):
        feet = [
            (HOME_X[leg], HOME_Y[leg], self.body_height_z(HOME_Z[leg]))
            for leg in range(6)
        ]
        positions = self.pose_joint_positions(feet)
        envelope = self.hi_wave_envelope()
        swing = math.sin(2.0 * math.pi * self.hi_wave_phase)
        base = HI_WAVE_LEG * 3
        positions[base] = clamp(
            HI_WAVE_COXA_SWING_RAD * envelope * swing,
            *JOINT_LIMITS["coxa"],
        )
        positions[base + 1] = clamp(
            HI_WAVE_FEMUR_LIFT_RAD * envelope,
            *JOINT_LIMITS["femur"],
        )
        positions[base + 2] = clamp(
            HI_WAVE_TIBIA_FOLD_RAD * envelope,
            *JOINT_LIMITS["tibia"],
        )
        return positions

    def joint_positions(self):
        if self.calibration_mode_active:
            return self.calibration_joint_positions()
        if self.sit_mode_active:
            return self.pose_joint_positions(self.sit_feet())
        if self.hi_wave_time > 0.0:
            return self.hi_wave_joint_positions()

        moving = (
            abs(self.command.x) > 0.001
            or abs(self.command.y) > 0.001
            or abs(self.command.yaw) > 0.001
        )
        stride_x, stride_y, sin_rot_z, cos_rot_z = self.compute_strides()
        feet = []
        for leg in range(6):
            if moving:
                feet.append(
                    self.foot_position(
                        leg,
                        self.phase,
                        *self.compute_amplitudes(leg, stride_x, stride_y, sin_rot_z, cos_rot_z),
                    )
                )
            else:
                feet.append(
                    self.apply_body_tilt(
                        leg,
                        HOME_X[leg],
                        HOME_Y[leg],
                        self.body_height_z(HOME_Z[leg]),
                    )
                )
        return self.pose_joint_positions(feet)

    def pose_joint_positions(self, feet):
        positions = []
        for leg, foot in enumerate(feet):
            servo = servo_ik_degrees(leg, *foot)
            home = HOME_SERVO_DEGREES[leg]
            coxa = math.radians(servo[0] - home[0])
            femur = math.radians(servo[1] - home[1])
            tibia = math.radians(servo[2] - home[2])
            positions.extend(
                [
                    clamp(coxa, *JOINT_LIMITS["coxa"]),
                    clamp(femur, *JOINT_LIMITS["femur"]),
                    clamp(tibia, *JOINT_LIMITS["tibia"]),
                ]
            )
        return positions

    def publish_base_transform(self, dt):
        if not self.publish_base_tf and not self.imu_tilt_enabled:
            return
        speed_scale = 0.35 if self.slow else 1.0
        vx = self.command.x * self.linear_speed * speed_scale
        vy = self.command.y * self.linear_speed * speed_scale
        wz = self.command.yaw * self.angular_speed * speed_scale
        if self.publish_base_tf:
            cy = math.cos(self.yaw)
            sy = math.sin(self.yaw)
            self.x += (vx * cy - vy * sy) * dt
            self.y += (vx * sy + vy * cy) * dt
            self.yaw += wz * dt

        qx, qy, qz, qw = quaternion_from_euler(
            self.imu_tilt_current.roll,
            self.imu_tilt_current.pitch,
            self.yaw,
        )

        tf = TransformStamped()
        tf.header.stamp = self.get_clock().now().to_msg()
        tf.header.frame_id = self.odom_frame
        tf.child_frame_id = self.base_frame
        tf.transform.translation.x = self.x
        tf.transform.translation.y = self.y
        body_height_mm = SIT_BODY_HEIGHT_MM if self.sit_mode_active else self.body_height_mm
        tf.transform.translation.z = body_height_mm / 1000.0
        tf.transform.rotation.x = qx
        tf.transform.rotation.y = qy
        tf.transform.rotation.z = qz
        tf.transform.rotation.w = qw
        self.tf_broadcaster.sendTransform(tf)

    def hardware_stick_value(self, value):
        return int(round(clamp(value, -1.0, 1.0) * 127.0))

    def hardware_payload(self, stop=False):
        if (
            stop
            or self.calibration_mode_active
            or self.sit_mode_active
            or self.imu_tilt_mode_active
            or self.hi_wave_time > 0.0
        ):
            forward = 0
            strafe = 0
            yaw = 0
        else:
            forward = self.hardware_stick_value(self.command.x)
            strafe = self.hardware_stick_value(self.command.y)
            yaw = self.hardware_stick_value(self.command.yaw)
        gait_id = GAIT_IDS.get(self.gait, GAIT_IDS["tripod"])
        slow = 1 if self.slow else 0
        return forward, strafe, yaw, gait_id, slow

    def hardware_tilt_payload(self, active=None):
        if active is None:
            active = self.imu_tilt_enabled and self.imu_tilt_mode_active
        if active:
            roll = int(round(math.degrees(self.imu_tilt_current.roll) * 10.0))
            pitch = int(round(math.degrees(self.imu_tilt_current.pitch) * 10.0))
        else:
            roll = 0
            pitch = 0
        limit = int(round(math.degrees(self.imu_tilt_max_rad) * 10.0))
        return 1 if active else 0, clamp(roll, -limit, limit), clamp(pitch, -limit, limit)

    def send_hardware_packet(self, force=False, stop=False):
        if self.hardware_socket is None or self.hardware_address is None:
            return

        now = self.get_clock().now()
        elapsed = (now - self.last_hardware_send_time).nanoseconds / 1e9
        payload = self.hardware_payload(stop=stop)
        if not force and payload == self.last_hardware_payload and elapsed < self.hardware_period:
            return

        self.hardware_seq = (self.hardware_seq + 1) % 65536
        message = "HXP1,{},{},{},{},{},{}\n".format(self.hardware_seq, *payload)
        try:
            self.hardware_socket.sendto(message.encode("ascii"), self.hardware_address)
            self.last_hardware_send_time = now
            self.last_hardware_payload = payload
            self.hardware_error_logged = False
        except OSError as exc:
            if not self.hardware_error_logged:
                self.get_logger().warn(f"Failed to send hardware UDP packet: {exc}")
                self.hardware_error_logged = True

    def send_hardware_tilt_packet(self, force=False, active=None):
        if self.hardware_socket is None or self.hardware_address is None:
            return

        payload = self.hardware_tilt_payload(active=active)
        if not force and payload[0] == 0 and self.last_hardware_tilt_payload is None:
            return

        now = self.get_clock().now()
        elapsed = (now - self.last_hardware_tilt_send_time).nanoseconds / 1e9
        if not force and payload == self.last_hardware_tilt_payload and elapsed < self.hardware_period:
            return

        self.hardware_seq = (self.hardware_seq + 1) % 65536
        message = "HXT1,{},{},{},{}\n".format(self.hardware_seq, *payload)
        try:
            self.hardware_socket.sendto(message.encode("ascii"), self.hardware_address)
            self.last_hardware_tilt_send_time = now
            self.last_hardware_tilt_payload = payload if payload[0] else None
            self.hardware_error_logged = False
        except OSError as exc:
            if not self.hardware_error_logged:
                self.get_logger().warn(f"Failed to send hardware tilt UDP packet: {exc}")
                self.hardware_error_logged = True

    def hardware_stance_payload(self):
        height = int(
            round(clamp(self.body_height_mm, BODY_HEIGHT_MIN_MM, BODY_HEIGHT_MAX_MM))
        )
        return (height,)

    def send_hardware_stance_packet(self, force=False):
        if self.hardware_socket is None or self.hardware_address is None:
            return

        now = self.get_clock().now()
        elapsed = (now - self.last_hardware_stance_send_time).nanoseconds / 1e9
        payload = self.hardware_stance_payload()
        if not force and payload == self.last_hardware_stance_payload and elapsed < self.hardware_period:
            return

        self.hardware_seq = (self.hardware_seq + 1) % 65536
        message = "HXS1,{},{}\n".format(self.hardware_seq, *payload)
        try:
            self.hardware_socket.sendto(message.encode("ascii"), self.hardware_address)
            self.last_hardware_stance_send_time = now
            self.last_hardware_stance_payload = payload
            self.hardware_error_logged = False
        except OSError as exc:
            if not self.hardware_error_logged:
                self.get_logger().warn(f"Failed to send hardware stance UDP packet: {exc}")
                self.hardware_error_logged = True

    def hardware_wave_payload(self, active=None):
        if active is None:
            active = self.hi_wave_time > 0.0
        return (1 if active else 0,)

    def send_hardware_wave_packet(self, force=False, active=None):
        if self.hardware_socket is None or self.hardware_address is None:
            return

        payload = self.hardware_wave_payload(active=active)
        if not force and payload[0] == 0 and self.last_hardware_wave_payload is None:
            return

        now = self.get_clock().now()
        elapsed = (now - self.last_hardware_wave_send_time).nanoseconds / 1e9
        if not force and payload == self.last_hardware_wave_payload and elapsed < self.hardware_period:
            return

        self.hardware_seq = (self.hardware_seq + 1) % 65536
        message = "HXW1,{},{}\n".format(self.hardware_seq, *payload)
        try:
            self.hardware_socket.sendto(message.encode("ascii"), self.hardware_address)
            self.last_hardware_wave_send_time = now
            self.last_hardware_wave_payload = payload if payload[0] else None
            self.hardware_error_logged = False
        except OSError as exc:
            if not self.hardware_error_logged:
                self.get_logger().warn(f"Failed to send hardware wave UDP packet: {exc}")
                self.hardware_error_logged = True

    def hardware_sit_payload(self, active=None):
        if active is None:
            active = self.sit_mode_active
        return (1 if active else 0,)

    def send_hardware_sit_packet(self, force=False, active=None):
        if self.hardware_socket is None or self.hardware_address is None:
            return

        payload = self.hardware_sit_payload(active=active)
        if not force and payload[0] == 0 and self.last_hardware_sit_payload is None:
            return

        now = self.get_clock().now()
        elapsed = (now - self.last_hardware_sit_send_time).nanoseconds / 1e9
        if not force and payload == self.last_hardware_sit_payload and elapsed < self.hardware_period:
            return

        self.hardware_seq = (self.hardware_seq + 1) % 65536
        message = "HST1,{},{}\n".format(self.hardware_seq, *payload)
        try:
            self.hardware_socket.sendto(message.encode("ascii"), self.hardware_address)
            self.last_hardware_sit_send_time = now
            self.last_hardware_sit_payload = payload if payload[0] else None
            self.hardware_error_logged = False
        except OSError as exc:
            if not self.hardware_error_logged:
                self.get_logger().warn(f"Failed to send hardware sit UDP packet: {exc}")
                self.hardware_error_logged = True

    def hardware_calibration_payload(self, mode=None):
        if mode is None:
            mode = 90 if self.calibration_mode_active else 0
        return (mode,)

    def send_hardware_calibration_packet(self, force=False, mode=None):
        if self.hardware_socket is None or self.hardware_address is None:
            return

        payload = self.hardware_calibration_payload(mode=mode)
        if not force and payload[0] == 0 and self.last_hardware_calibration_payload is None:
            return

        now = self.get_clock().now()
        elapsed = (now - self.last_hardware_calibration_send_time).nanoseconds / 1e9
        if (
            not force
            and payload == self.last_hardware_calibration_payload
            and elapsed < self.hardware_period
        ):
            return

        self.hardware_seq = (self.hardware_seq + 1) % 65536
        message = "HCAL1,{},{}\n".format(self.hardware_seq, *payload)
        try:
            self.hardware_socket.sendto(message.encode("ascii"), self.hardware_address)
            self.last_hardware_calibration_send_time = now
            self.last_hardware_calibration_payload = payload if payload[0] else None
            self.hardware_error_logged = False
        except OSError as exc:
            if not self.hardware_error_logged:
                self.get_logger().warn(
                    f"Failed to send hardware calibration UDP packet: {exc}"
                )
                self.hardware_error_logged = True

    def publish_state(self):
        now = self.get_clock().now()
        dt = max(0.0, (now - self.last_time).nanoseconds / 1e9)
        self.last_time = now
        self.stop_for_joy_timeout(now)

        if (
            self.calibration_mode_active
            or self.sit_mode_active
            or self.imu_tilt_mode_active
            or self.control_lockout_active(now)
        ):
            self.suppress_motion()

        if self.stance_hold_time > 0.0:
            self.stance_hold_time = max(0.0, self.stance_hold_time - dt)
            self.command = Command()
            self.phase = 0.0

        if self.hi_wave_time > 0.0:
            self.command = Command()
            self.hi_wave_time = max(0.0, self.hi_wave_time - dt)
            self.hi_wave_phase = (self.hi_wave_phase + dt / HI_WAVE_CYCLE) % 1.0
            if self.hi_wave_time <= 0.0:
                self.send_hardware_wave_packet(force=True, active=False)

        self.update_imu_tilt(now, dt)
        moving = self.command_is_moving()
        if moving:
            cycle_time = 3.24 if self.slow else 1.08
            self.phase = (self.phase + dt / cycle_time) % 1.0
        else:
            self.phase = 0.0

        msg = JointState()
        msg.header.stamp = now.to_msg()
        msg.name = self.joint_names
        msg.position = self.joint_positions()
        self.publisher.publish(msg)
        self.publish_base_transform(dt)
        self.send_hardware_packet()
        self.send_hardware_tilt_packet()
        self.send_hardware_wave_packet()
        self.send_hardware_sit_packet()
        self.send_hardware_calibration_packet()
        self.log_movement_status(now, moving)


def main():
    rclpy.init()
    node = HexapodJoyGait()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except RuntimeError as exc:
        if "Unable to convert call argument" not in str(exc):
            raise
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
