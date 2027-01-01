"""A body velocity (cmd_vel) as the velocities of two wheels.

  ros2 run esasim_ros2_sim_examples diff_drive_cmd_vel --ros-args
      -p joint_commands_topic:=/rover/joint_command [-p cmd_vel_topic:=cmd_vel]
      [-p wheel_radius:=0.1] [-p wheel_separation:=0.4]
      [-p left_joint:=left_wheel_joint] [-p right_joint:=right_wheel_joint]

One command goes out for each cmd_vel that comes, nothing in between: the node keeps no time of
its own, so it behaves the same at any speed of the simulation.
"""
import math

import rclpy
from geometry_msgs.msg import Twist
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState


class DiffDriveCmdVel(Node):

    def __init__(self):
        super().__init__('diff_drive_cmd_vel')
        self._radius = self.declare_parameter('wheel_radius', 0.1).value
        self._separation = self.declare_parameter('wheel_separation', 0.4).value
        self._joints = [self.declare_parameter('left_joint', 'left_wheel_joint').value,
                        self.declare_parameter('right_joint', 'right_wheel_joint').value]
        self._commands = self.create_publisher(
            JointState, self.declare_parameter('joint_commands_topic', 'joint_command').value, 10)
        self.create_subscription(Twist, self.declare_parameter('cmd_vel_topic', 'cmd_vel').value, self._on_cmd_vel, 10)

    def _on_cmd_vel(self, msg):
        turn = msg.angular.z * self._separation / 2
        command = JointState(name=self._joints)
        command.header.stamp = self.get_clock().now().to_msg()
        command.position = [math.nan, math.nan]
        command.velocity = [(msg.linear.x - turn) / self._radius, (msg.linear.x + turn) / self._radius]
        command.effort = [math.nan, math.nan]
        self._commands.publish(command)


def main():
    rclpy.init()
    try:
        rclpy.spin(DiffDriveCmdVel())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
