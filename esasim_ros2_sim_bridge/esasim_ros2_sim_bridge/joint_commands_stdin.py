"""Joint commands read from stdin as JSON lines, published as sensor_msgs/JointState.

  ros2 run esasim_ros2_sim_bridge joint_commands_stdin --ros-args -p topic:=/robot/joint_command

Each line sets the commands of the joints it names and leaves the others as they were:
  {"wheel_joint": {"velocity": 2.0}, "arm_joint": {"effort": 0.01}}
The commands as they stand are published at `rate` [Hz], so a simulator that stops the drives
of a silent bus (command_timeout) keeps going. It runs until it is stopped, also after stdin ends.
"""
import json
import math
import sys
import threading

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState

FIELDS = ('position', 'velocity', 'effort')


class JointCommandsStdin(Node):

    def __init__(self):
        super().__init__('joint_commands_stdin')
        topic = self.declare_parameter('topic', 'joint_command').value
        rate = self.declare_parameter('rate', 20.0).value
        self._commands = {}  # joint: {field: value}
        self._lock = threading.Lock()
        self._publisher = self.create_publisher(JointState, topic, 10)
        self.create_timer(1.0 / rate, self._publish)
        threading.Thread(target=self._read, daemon=True).start()

    def _read(self):
        for line in sys.stdin:
            try:
                update = json.loads(line)
                with self._lock:
                    for joint, fields in update.items():
                        self._commands.setdefault(joint, {}).update({f: float(fields[f]) for f in FIELDS if f in fields})
            except (ValueError, TypeError, AttributeError) as error:
                self.get_logger().warning('line left out (%s): %s' % (error, line.strip()))

    def _publish(self):
        with self._lock:
            commands = {joint: dict(fields) for joint, fields in self._commands.items()}
        if not commands:
            return
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = list(commands)
        for field in FIELDS:
            # A field some joint is not commanded by is NaN there: the arrays are as long as name.
            if any(field in fields for fields in commands.values()):
                setattr(msg, field, [fields.get(field, math.nan) for fields in commands.values()])
        self._publisher.publish(msg)


def main():
    rclpy.init()
    try:
        rclpy.spin(JointCommandsStdin())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
