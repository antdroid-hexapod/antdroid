"""Terminal keyboard teleoperation node for AntDroid ROS 2 Jazzy."""

from __future__ import annotations

import select
import sys
from typing import Optional

from antdroid_msgs.msg import Gait, PoseCommand
from geometry_msgs.msg import Twist
import rclpy
from rclpy.node import Node

try:
    import termios
    import tty
except ImportError:
    termios = None
    tty = None

HELP_BANNER = """
AntDroid Keyboard Teleop
------------------------
Move:    W/S (forward/back)   A/D (strafe left/right)   Q/E (turn left/right)
Gaits:   1 = Tripod           2 = Ripple                3 = Wave
Poses:   R = High             F = Mid                   V = Low
         T = Attack           H = Say Hello             C = Stand
Stop:    Space                Quit: Ctrl-C / X
"""

_GAIT_SEQUENCES = {
    Gait.GAIT_TRIPOD: [0, 1, 1, 0, 0, 1],
    Gait.GAIT_RIPPLE: [0, 2, 3, 1, 2, 0],
    Gait.GAIT_WAVE: [0, 1, 2, 3, 4, 5],
}


class KeyTeleopNode(Node):
    """Publishes /cmd_vel, /antdroid/gait, and /antdroid/pose_cmd from keyboard."""

    def __init__(self) -> None:
        super().__init__('key_teleop_node')
        self.declare_parameter('linear_speed', 0.06)
        self.declare_parameter('angular_speed', 0.6)
        self.declare_parameter('step_height_mm', 30.0)
        self.declare_parameter('foot_distance_mm', 120.0)
        self.declare_parameter('body_height_mm', 110.0)

        self._cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self._gait_pub = self.create_publisher(Gait, '/antdroid/gait', 10)
        self._pose_pub = self.create_publisher(PoseCommand, '/antdroid/pose_cmd', 10)

    def publish_gait(self, gait_type: int) -> None:
        msg = Gait()
        msg.gait_type = int(gait_type)
        msg.sequence = list(_GAIT_SEQUENCES[gait_type])
        msg.step_height_mm = float(self.get_parameter('step_height_mm').value)
        msg.foot_distance_mm = float(self.get_parameter('foot_distance_mm').value)
        msg.body_height_mm = float(self.get_parameter('body_height_mm').value)
        self._gait_pub.publish(msg)

    def publish_pose(self, pose: int) -> None:
        msg = PoseCommand()
        msg.pose = int(pose)
        self._pose_pub.publish(msg)

    def handle_key(self, key: str) -> bool:
        """Process one lowercase keypress. Return False to quit."""
        lin = float(self.get_parameter('linear_speed').value)
        ang = float(self.get_parameter('angular_speed').value)
        twist = Twist()

        if key == 'w':
            twist.linear.x = lin
            self._cmd_vel_pub.publish(twist)
        elif key == 's':
            twist.linear.x = -lin
            self._cmd_vel_pub.publish(twist)
        elif key == 'a':
            twist.linear.y = lin
            self._cmd_vel_pub.publish(twist)
        elif key == 'd':
            twist.linear.y = -lin
            self._cmd_vel_pub.publish(twist)
        elif key == 'q':
            twist.angular.z = ang
            self._cmd_vel_pub.publish(twist)
        elif key == 'e':
            twist.angular.z = -ang
            self._cmd_vel_pub.publish(twist)
        elif key == ' ':
            self._cmd_vel_pub.publish(twist)
        elif key == '1':
            self.publish_gait(Gait.GAIT_TRIPOD)
        elif key == '2':
            self.publish_gait(Gait.GAIT_RIPPLE)
        elif key == '3':
            self.publish_gait(Gait.GAIT_WAVE)
        elif key == 'c':
            self.publish_pose(PoseCommand.POSE_STAND)
        elif key == 'r':
            self.publish_pose(PoseCommand.POSE_HIGH)
        elif key == 'f':
            self.publish_pose(PoseCommand.POSE_MID)
        elif key == 'v':
            self.publish_pose(PoseCommand.POSE_LOW)
        elif key == 't':
            self.publish_pose(PoseCommand.POSE_ATTACK)
        elif key == 'h':
            self.publish_pose(PoseCommand.POSE_SAY_HELLO)
        elif key in ('x', '\x03'):
            self._cmd_vel_pub.publish(Twist())
            return False
        return True


def _read_key_nonblocking(timeout_s: float = 0.1) -> str:
    ready, _, _ = select.select([sys.stdin], [], [], timeout_s)
    if ready:
        return sys.stdin.read(1).lower()
    return ''


def main(args: Optional[list[str]] = None) -> None:
    rclpy.init(args=args)
    node = KeyTeleopNode()

    if termios is None or tty is None or not sys.stdin.isatty():
        node.get_logger().error('Keyboard teleop requires an interactive POSIX terminal.')
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        return

    print(HELP_BANNER, flush=True)
    fd = sys.stdin.fileno()
    old_settings = termios.tcgetattr(fd)
    try:
        tty.setraw(fd)
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.0)
            key = _read_key_nonblocking(0.1)
            if key and not node.handle_key(key):
                break
    except KeyboardInterrupt:
        pass
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old_settings)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
