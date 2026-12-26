"""Configurable gamepad teleoperation node for AntDroid (PS3/PS4/Xbox)."""

from __future__ import annotations

from typing import Optional

from antdroid_msgs.msg import Balance, Gait, PoseCommand
from antdroid_msgs.srv import SetServoPower
from geometry_msgs.msg import Twist
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Joy

_GAIT_SEQUENCES = {
    Gait.GAIT_TRIPOD: [0, 1, 1, 0, 0, 1],
    Gait.GAIT_RIPPLE: [0, 2, 3, 1, 2, 0],
    Gait.GAIT_WAVE: [0, 1, 2, 3, 4, 5],
}


def _apply_deadzone(value: float, deadzone: float) -> float:
    if abs(value) < deadzone:
        return 0.0
    return float(value)


class JoyTeleopNode(Node):
    """Maps sensor_msgs/Joy inputs to AntDroid walk, balance, gait, pose, and E-STOP."""

    def __init__(self) -> None:
        super().__init__('antdroid_joy_teleop_node')

        # Speed & scale parameters
        self.declare_parameter('deadzone', 0.1)
        self.declare_parameter('max_linear_x', 0.08)     # m/s
        self.declare_parameter('max_linear_y', 0.06)     # m/s
        self.declare_parameter('max_angular_z', 0.8)     # rad/s
        self.declare_parameter('max_pitch_deg', 15.0)
        self.declare_parameter('max_roll_deg', 15.0)
        self.declare_parameter('step_height_mm', 30.0)
        self.declare_parameter('min_body_height_mm', 60.0)
        self.declare_parameter('max_body_height_mm', 160.0)
        self.declare_parameter('min_foot_distance_mm', 90.0)
        self.declare_parameter('max_foot_distance_mm', 165.0)
        self.declare_parameter('body_height_step_mm', 10.0)
        self.declare_parameter('foot_distance_step_mm', 10.0)
        self.declare_parameter('invert_linear_x', False)
        self.declare_parameter('invert_linear_y', False)
        self.declare_parameter('invert_angular_z', False)

        # Axis indices (default Xbox/generic Linux joydev mapping)
        self.declare_parameter('axis_linear_x', 1)
        self.declare_parameter('axis_linear_y', 0)
        self.declare_parameter('axis_angular_z', 3)
        self.declare_parameter('axis_balance_pitch', 4)
        self.declare_parameter('axis_balance_roll', 3)
        self.declare_parameter('axis_dpad_x', 6)
        self.declare_parameter('axis_dpad_y', 7)

        # Button indices
        self.declare_parameter('btn_balance_mode', 4)   # Hold LB / L1 to use right stick for balance
        self.declare_parameter('btn_gait_tripod', 0)
        self.declare_parameter('btn_gait_ripple', 1)
        self.declare_parameter('btn_gait_wave', 2)
        self.declare_parameter('btn_pose_attack', 3)
        self.declare_parameter('btn_pose_hello', 5)
        self.declare_parameter('btn_pose_stand', 7)
        self.declare_parameter('btn_estop', 6)
        # Optional button-based D-pad (e.g. PS3 DualShock 3)
        self.declare_parameter('btn_dpad_up', -1)
        self.declare_parameter('btn_dpad_down', -1)
        self.declare_parameter('btn_dpad_left', -1)
        self.declare_parameter('btn_dpad_right', -1)

        # Internal state
        self._active_gait = Gait.GAIT_TRIPOD
        self._body_height_mm = 110.0
        self._foot_distance_mm = 120.0
        self._step_height_mm = float(self.get_parameter('step_height_mm').value)
        self._prev_buttons: list[int] = []
        self._prev_dpad_x = 0
        self._prev_dpad_y = 0

        # Publishers & service client
        self._cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self._gait_pub = self.create_publisher(Gait, '/antdroid/gait', 10)
        self._balance_pub = self.create_publisher(Balance, '/antdroid/balance', 10)
        self._pose_pub = self.create_publisher(PoseCommand, '/antdroid/pose_cmd', 10)
        self._power_client = self.create_client(SetServoPower, '/antdroid/set_servo_power')

        self._joy_sub = self.create_subscription(Joy, '/joy', self._on_joy, 10)
        self.get_logger().info('JoyTeleopNode initialized.')

    def _axis(self, msg: Joy, param_name: str, deadzone: float) -> float:
        idx = int(self.get_parameter(param_name).value)
        if idx < 0 or idx >= len(msg.axes):
            return 0.0
        return _apply_deadzone(float(msg.axes[idx]), deadzone)

    def _button(self, msg: Joy, param_name: str) -> bool:
        idx = int(self.get_parameter(param_name).value)
        if idx < 0 or idx >= len(msg.buttons):
            return False
        return msg.buttons[idx] != 0

    def _button_rising(self, msg: Joy, param_name: str) -> bool:
        idx = int(self.get_parameter(param_name).value)
        if idx < 0 or idx >= len(msg.buttons):
            return False
        prev = self._prev_buttons[idx] if idx < len(self._prev_buttons) else 0
        return msg.buttons[idx] != 0 and prev == 0

    def _publish_gait(self) -> None:
        gait_msg = Gait()
        gait_msg.gait_type = int(self._active_gait)
        gait_msg.sequence = list(_GAIT_SEQUENCES[self._active_gait])
        gait_msg.step_height_mm = float(self._step_height_mm)
        gait_msg.foot_distance_mm = float(self._foot_distance_mm)
        gait_msg.body_height_mm = float(self._body_height_mm)
        self._gait_pub.publish(gait_msg)

    def _publish_pose(self, pose: int) -> None:
        pose_msg = PoseCommand()
        pose_msg.pose = int(pose)
        self._pose_pub.publish(pose_msg)

    def _trigger_estop(self) -> None:
        stop = Twist()
        self._cmd_vel_pub.publish(stop)
        if self._power_client.service_is_ready():
            req = SetServoPower.Request()
            req.enable = False
            self._power_client.call_async(req)
        else:
            self.get_logger().warn('E-STOP requested, but /antdroid/set_servo_power service not ready.')
        self.get_logger().warn('E-STOP triggered from gamepad!')

    def _on_joy(self, msg: Joy) -> None:
        deadzone = float(self.get_parameter('deadzone').value)
        balance_mode = self._button(msg, 'btn_balance_mode')

        # Walking vs Balance control
        twist = Twist()
        balance = Balance()

        if balance_mode:
            pitch_in = self._axis(msg, 'axis_balance_pitch', deadzone)
            roll_in = self._axis(msg, 'axis_balance_roll', deadzone)
            balance.pitch_deg = float(pitch_in * float(self.get_parameter('max_pitch_deg').value))
            balance.roll_deg = float(roll_in * float(self.get_parameter('max_roll_deg').value))
            self._balance_pub.publish(balance)
        else:
            lx = self._axis(msg, 'axis_linear_x', deadzone)
            ly = self._axis(msg, 'axis_linear_y', deadzone)
            az = self._axis(msg, 'axis_angular_z', deadzone)
            if bool(self.get_parameter('invert_linear_x').value):
                lx = -lx
            if bool(self.get_parameter('invert_linear_y').value):
                ly = -ly
            if bool(self.get_parameter('invert_angular_z').value):
                az = -az
            twist.linear.x = float(lx * float(self.get_parameter('max_linear_x').value))
            twist.linear.y = float(ly * float(self.get_parameter('max_linear_y').value))
            twist.angular.z = float(az * float(self.get_parameter('max_angular_z').value))
            self._cmd_vel_pub.publish(twist)

        # D-pad stance & body height adjustment (axis or buttons)
        dpad_x_raw = self._axis(msg, 'axis_dpad_x', 0.5)
        dpad_y_raw = self._axis(msg, 'axis_dpad_y', 0.5)
        if self._button(msg, 'btn_dpad_right'):
            dpad_x_raw = -1.0
        elif self._button(msg, 'btn_dpad_left'):
            dpad_x_raw = 1.0
        if self._button(msg, 'btn_dpad_up'):
            dpad_y_raw = 1.0
        elif self._button(msg, 'btn_dpad_down'):
            dpad_y_raw = -1.0

        dpad_x = 1 if dpad_x_raw > 0.5 else (-1 if dpad_x_raw < -0.5 else 0)
        dpad_y = 1 if dpad_y_raw > 0.5 else (-1 if dpad_y_raw < -0.5 else 0)

        stance_changed = False
        if dpad_y != 0 and self._prev_dpad_y == 0:
            step = float(self.get_parameter('body_height_step_mm').value)
            # Positive body_height_mm matches antdroid_kinematics (60..160 mm, default 110).
            # Up raises body (+step), down lowers body (-step).
            new_h = self._body_height_mm + (step if dpad_y > 0 else -step)
            min_h = float(self.get_parameter('min_body_height_mm').value)
            max_h = float(self.get_parameter('max_body_height_mm').value)
            self._body_height_mm = max(min_h, min(max_h, new_h))
            stance_changed = True

        if dpad_x != 0 and self._prev_dpad_x == 0:
            step = float(self.get_parameter('foot_distance_step_mm').value)
            new_d = self._foot_distance_mm + (step if dpad_x < 0 else -step)
            min_d = float(self.get_parameter('min_foot_distance_mm').value)
            max_d = float(self.get_parameter('max_foot_distance_mm').value)
            self._foot_distance_mm = max(min_d, min(max_d, new_d))
            stance_changed = True

        self._prev_dpad_x = dpad_x
        self._prev_dpad_y = dpad_y

        # Gait buttons
        if self._button_rising(msg, 'btn_gait_tripod'):
            self._active_gait = Gait.GAIT_TRIPOD
            stance_changed = True
        elif self._button_rising(msg, 'btn_gait_ripple'):
            self._active_gait = Gait.GAIT_RIPPLE
            stance_changed = True
        elif self._button_rising(msg, 'btn_gait_wave'):
            self._active_gait = Gait.GAIT_WAVE
            stance_changed = True

        if stance_changed:
            self._publish_gait()

        # Pose & E-STOP buttons
        if self._button_rising(msg, 'btn_pose_attack'):
            self._publish_pose(PoseCommand.POSE_ATTACK)
        elif self._button_rising(msg, 'btn_pose_hello'):
            self._publish_pose(PoseCommand.POSE_SAY_HELLO)
        elif self._button_rising(msg, 'btn_pose_stand'):
            self._publish_pose(PoseCommand.POSE_STAND)

        if self._button_rising(msg, 'btn_estop'):
            self._trigger_estop()

        self._prev_buttons = list(msg.buttons)


def main(args: Optional[list[str]] = None) -> None:
    rclpy.init(args=args)
    node = JoyTeleopNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
