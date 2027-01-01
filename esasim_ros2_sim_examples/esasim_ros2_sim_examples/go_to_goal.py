"""Drives a robot to a point: the node under test of the example.

  ros2 run esasim_ros2_sim_examples go_to_goal --ros-args -p pose_topic:=/rover/ground_truth
      -p goal_x:=3.0 -p goal_y:=2.0 [-p cmd_vel_topic:=cmd_vel] [-p tolerance:=0.05]
      [-p max_linear:=0.5] [-p max_angular:=1.5] [-p k_linear:=1.0] [-p k_angular:=2.5]

It turns towards the goal and drives, slower as it comes near, and stops within `tolerance`.
Where the robot is comes from `pose_topic` (PoseStamped; the simulator's ground truth stands
in for a localization). One cmd_vel goes out for each pose that comes.
"""
import math

import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data


class GoToGoal(Node):

    def __init__(self):
        super().__init__('go_to_goal')
        self._goal = (self.declare_parameter('goal_x', 1.0).value, self.declare_parameter('goal_y', 0.0).value)
        self._tolerance = self.declare_parameter('tolerance', 0.05).value
        self._max_linear = self.declare_parameter('max_linear', 0.5).value
        self._max_angular = self.declare_parameter('max_angular', 1.5).value
        self._k_linear = self.declare_parameter('k_linear', 1.0).value
        self._k_angular = self.declare_parameter('k_angular', 2.5).value
        self._arrived = False
        self._cmd_vel = self.create_publisher(Twist, self.declare_parameter('cmd_vel_topic', 'cmd_vel').value, 10)
        self.create_subscription(PoseStamped, self.declare_parameter('pose_topic', 'ground_truth').value,
                                 self._on_pose, qos_profile_sensor_data)

    def _on_pose(self, msg):
        p, q = msg.pose.position, msg.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        dx, dy = self._goal[0] - p.x, self._goal[1] - p.y
        distance = math.hypot(dx, dy)
        command = Twist()
        if distance <= self._tolerance:
            if not self._arrived:
                self._arrived = True
                self.get_logger().info('arrived at (%.3f, %.3f), %.3f m from the goal' % (p.x, p.y, distance))
        else:
            self._arrived = False
            error = math.atan2(dy, dx) - yaw
            error = math.atan2(math.sin(error), math.cos(error))
            command.angular.z = max(-self._max_angular, min(self._max_angular, self._k_angular * error))
            # Forward only when it faces the goal, more or less: it turns on the spot first.
            command.linear.x = min(self._max_linear, self._k_linear * distance) * max(0.0, math.cos(error)) ** 2
        self._cmd_vel.publish(command)


def main():
    rclpy.init()
    try:
        rclpy.spin(GoToGoal())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
