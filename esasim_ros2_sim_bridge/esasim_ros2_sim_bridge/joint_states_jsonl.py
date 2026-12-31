"""A robot's joint states as JSON lines on stdout, for EsaSim's 3D view.

  ros2 run esasim_ros2_sim_bridge joint_states_jsonl --ros-args -p topic:=/robot/joint_states

Each line is {"channel": "joints", "data": {"joints": {"<name>": <position>}, "units": "rad"}}:
the block that runs this node gives every line to ctx.telemetry(channel, data). The node itself
knows nothing of EsaSim, so it runs in a terminal as well.
"""
import json
import sys

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState


class JointStatesJsonl(Node):

    def __init__(self):
        super().__init__('joint_states_jsonl')
        topic = self.declare_parameter('topic', 'joint_states').value
        # Lines per second at most: the view draws at the screen's rate, not at the simulator's.
        rate = self.declare_parameter('rate', 30.0).value
        # The name of the robot in the view, when it shows several.
        self._robot = self.declare_parameter('robot', '').value
        self._channel = self.declare_parameter('channel', 'joints').value
        self._period_ns = int(1e9 / rate)
        self._last_ns = None
        self.create_subscription(JointState, topic, self._on_joint_states, qos_profile_sensor_data)

    def _on_joint_states(self, msg):
        now_ns = self.get_clock().now().nanoseconds
        if self._last_ns is not None and now_ns - self._last_ns < self._period_ns:
            return
        self._last_ns = now_ns
        data = {'joints': dict(zip(msg.name, msg.position)), 'units': 'rad'}
        if self._robot:
            data['robot'] = self._robot
        sys.stdout.write(json.dumps({'channel': self._channel, 'data': data}) + '\n')
        sys.stdout.flush()


def main():
    rclpy.init()
    try:
        rclpy.spin(JointStatesJsonl())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
