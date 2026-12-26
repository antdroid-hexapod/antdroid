"""ROS 2 Jazzy kinematics node publishing /joint_states and /antdroid/servo_targets at 50 Hz."""

from __future__ import annotations

import math
from typing import Tuple

import rclpy
from rclpy.node import Node

from antdroid_msgs.msg import Balance, Gait, MoveLeg, PoseCommand, ServoTargets
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Imu, JointState

from .core import BalanceCommand, GaitConfig, HexapodController
from .core.constants import (
    DEFAULT_CYCLE_PERIOD_S,
    DEFAULT_FOOT_DISTANCE_MM,
    DEFAULT_FOOT_HEIGHT_MM,
    DEFAULT_STEP_HEIGHT_MM,
    GAIT_SEQUENCES,
    GAIT_TRIPOD,
)


def _quaternion_to_roll_pitch(x: float, y: float, z: float, w: float) -> Tuple[float, float]:
    """Extract roll and pitch (radians) from a unit quaternion."""
    sinr_cosp = 2.0 * (w * x + y * z)
    cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr_cosp, cosr_cosp)

    sinp = 2.0 * (w * y - z * x)
    if abs(sinp) >= 1.0:
        pitch = math.copysign(math.pi / 2.0, sinp)
    else:
        pitch = math.asin(sinp)
    return roll, pitch


class KinematicsNode(Node):
    """50 Hz ROS 2 node wrapping the pure-Python ``HexapodController``."""

    def __init__(self) -> None:
        super().__init__("antdroid_kinematics_node")

        # Parameters
        self.declare_parameter("publish_rate_hz", 50.0)
        self.declare_parameter("cmd_vel_timeout_s", 0.5)
        self.declare_parameter("default_gait", GAIT_TRIPOD)
        self.declare_parameter("step_height_mm", DEFAULT_STEP_HEIGHT_MM)
        self.declare_parameter("foot_distance_mm", DEFAULT_FOOT_DISTANCE_MM)
        self.declare_parameter("body_height_mm", -DEFAULT_FOOT_HEIGHT_MM)
        self.declare_parameter("cycle_period_s", DEFAULT_CYCLE_PERIOD_S)
        self.declare_parameter("max_linear_speed_m_s", 0.08)
        self.declare_parameter("max_angular_speed_rad_s", 0.6)
        self.declare_parameter("enable_imu_stabilization", False)
        self.declare_parameter("imu_gain", 1.0)
        self.declare_parameter("imu_max_compensation_deg", 15.0)
        self.declare_parameter("base_frame_id", "base_link")

        self._rate_hz = max(1.0, float(self.get_parameter("publish_rate_hz").value))
        self._cmd_timeout_s = float(self.get_parameter("cmd_vel_timeout_s").value)
        self._max_lin_m_s = float(self.get_parameter("max_linear_speed_m_s").value)
        self._max_ang_rad_s = float(self.get_parameter("max_angular_speed_rad_s").value)
        self._base_frame = str(self.get_parameter("base_frame_id").value)

        default_gait = int(self.get_parameter("default_gait").value)
        config = GaitConfig(
            gait_type=default_gait if default_gait in GAIT_SEQUENCES else GAIT_TRIPOD,
            sequence=GAIT_SEQUENCES.get(default_gait, GAIT_SEQUENCES[GAIT_TRIPOD]),
            step_height_mm=float(self.get_parameter("step_height_mm").value),
            foot_distance_mm=float(self.get_parameter("foot_distance_mm").value),
            body_height_mm=float(self.get_parameter("body_height_mm").value),
            cycle_period_s=float(self.get_parameter("cycle_period_s").value),
        )

        self._controller = HexapodController(
            config=config,
            enable_imu_stabilization=bool(self.get_parameter("enable_imu_stabilization").value),
            imu_gain=float(self.get_parameter("imu_gain").value),
            imu_max_compensation_deg=float(self.get_parameter("imu_max_compensation_deg").value),
        )

        self._last_cmd_vel_time = self.get_clock().now()
        self._has_cmd_vel = False
        self._override_duration_ms: int = int(round(1000.0 / self._rate_hz))

        # Publishers
        self._joint_pub = self.create_publisher(JointState, "/joint_states", 10)
        self._servo_pub = self.create_publisher(ServoTargets, "/antdroid/servo_targets", 10)

        # Subscribers
        self.create_subscription(Twist, "/cmd_vel", self._on_cmd_vel, 10)
        self.create_subscription(Gait, "/antdroid/gait", self._on_gait, 10)
        self.create_subscription(Balance, "/antdroid/balance", self._on_balance, 10)
        self.create_subscription(PoseCommand, "/antdroid/pose_cmd", self._on_pose_cmd, 10)
        self.create_subscription(MoveLeg, "/antdroid/move_leg", self._on_move_leg, 10)
        self.create_subscription(Imu, "/imu/data", self._on_imu, 10)

        self._timer = self.create_timer(1.0 / self._rate_hz, self._on_timer)
        self._last_tick = self.get_clock().now()
        self.get_logger().info(
            f"AntDroid kinematics node started at {self._rate_hz:.1f} Hz "
            f"(imu_stab={self._controller.gait.enable_imu_stabilization})"
        )

    def _on_cmd_vel(self, msg: Twist) -> None:
        # Clamp to robot capability and convert m/s -> mm/s
        vx_m_s = max(-self._max_lin_m_s, min(self._max_lin_m_s, float(msg.linear.x)))
        vy_m_s = max(-self._max_lin_m_s, min(self._max_lin_m_s, float(msg.linear.y)))
        wz = max(-self._max_ang_rad_s, min(self._max_ang_rad_s, float(msg.angular.z)))
        self._controller.set_velocity(vx_m_s * 1000.0, vy_m_s * 1000.0, wz)
        self._last_cmd_vel_time = self.get_clock().now()
        self._has_cmd_vel = True

    def _on_gait(self, msg: Gait) -> None:
        try:
            self._controller.set_gait(
                gait_type=int(msg.gait_type),
                sequence=list(msg.sequence),
                step_height_mm=msg.step_height_mm if msg.step_height_mm > 0.0 else None,
                foot_distance_mm=msg.foot_distance_mm if msg.foot_distance_mm > 0.0 else None,
                body_height_mm=msg.body_height_mm if msg.body_height_mm > 0.0 else None,
            )
        except ValueError as exc:
            self.get_logger().warning(f"Rejected gait command: {exc}")

    def _on_balance(self, msg: Balance) -> None:
        self._controller.set_balance(
            BalanceCommand(
                pitch_deg=float(msg.pitch_deg),
                roll_deg=float(msg.roll_deg),
                yaw_deg=float(msg.yaw_deg),
                offset_x_mm=float(msg.offset_x_mm),
                offset_y_mm=float(msg.offset_y_mm),
                offset_z_mm=float(msg.offset_z_mm),
            )
        )

    def _on_pose_cmd(self, msg: PoseCommand) -> None:
        try:
            self._controller.set_pose(int(msg.pose))
        except ValueError as exc:
            self.get_logger().warning(f"Rejected pose command: {exc}")

    def _on_move_leg(self, msg: MoveLeg) -> None:
        try:
            self._controller.set_move_leg(
                int(msg.leg), float(msg.x_mm), float(msg.y_mm), float(msg.z_mm)
            )
            if msg.duration_ms > 0:
                self._override_duration_ms = int(msg.duration_ms)
        except ValueError as exc:
            self.get_logger().warning(f"Rejected move_leg command: {exc}")

    def _on_imu(self, msg: Imu) -> None:
        q = msg.orientation
        roll, pitch = _quaternion_to_roll_pitch(q.x, q.y, q.z, q.w)
        self._controller.set_imu_orientation(roll, pitch)

    def _on_timer(self) -> None:
        now = self.get_clock().now()
        dt = (now - self._last_tick).nanoseconds * 1e-9
        self._last_tick = now
        dt = max(0.0, min(dt, 0.1))

        if self._has_cmd_vel and self._cmd_timeout_s > 0.0:
            age = (now - self._last_cmd_vel_time).nanoseconds * 1e-9
            if age > self._cmd_timeout_s:
                self._controller.set_velocity(0.0, 0.0, 0.0)
                self._has_cmd_vel = False

        state = self._controller.update(dt)
        stamp = now.to_msg()

        joint_msg = JointState()
        joint_msg.header.stamp = stamp
        joint_msg.header.frame_id = self._base_frame
        joint_msg.name = list(state.joint_names)
        joint_msg.position = list(state.joint_positions_rad)
        self._joint_pub.publish(joint_msg)

        servo_msg = ServoTargets()
        servo_msg.header.stamp = stamp
        servo_msg.header.frame_id = self._base_frame
        servo_msg.duration_ms = self._override_duration_ms
        servo_msg.angles_tenths_deg = list(state.servo_targets_tenths_deg)
        self._servo_pub.publish(servo_msg)
        self._override_duration_ms = int(round(1000.0 / self._rate_hz))


def main(args=None) -> None:
    rclpy.init(args=args)
    node = KinematicsNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
