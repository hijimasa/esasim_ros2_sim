"""A robot's joint states, and where it is, as JSON lines on stdout for EsaSim's 3D view.

  ros2 run esasim_ros2_sim_bridge joint_states_jsonl --ros-args -p topic:=/robot/joint_states
      [-p entity:=<name in the simulator>] [-p rate:=30.0] [-p robot:=<name in the view>]

Each line is {"channel": "joints", "stamp": <s>, "data": {"joints": {"<name>": <position>}, "units": "rad"}}:
the block that runs this node gives channel and data to ctx.telemetry(channel, data). `stamp` is
the time of the joint states (the simulation's time). The node itself knows nothing of EsaSim,
so it runs in a terminal as well.

With `entity`, the entity's pose is asked of the simulator (/get_entity_state of
simulation_interfaces) and goes with the joints as the six base joints of the robot model
(urdf_to_robot_json: base:x ... base:roll), the angles not wrapped so that the view turns the
short way between two lines.
"""
import json
import math
import sys

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from simulation_interfaces.srv import GetEntityState
from std_msgs.msg import Empty


def yaw_pitch_roll(q):
    """Of a quaternion, the angles of Rz(yaw) Ry(pitch) Rx(roll)."""
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x))))
    roll = math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y))
    return yaw, pitch, roll


def unwrapped(angle, before):
    """`angle` plus the turns that bring it nearest to `before`."""
    return angle if before is None else angle + 2 * math.pi * round((before - angle) / (2 * math.pi))


class JointStatesJsonl(Node):

    def __init__(self):
        super().__init__('joint_states_jsonl')
        topic = self.declare_parameter('topic', 'joint_states').value
        # Lines per second at most: the view draws at the screen's rate, not at the simulator's.
        self._period = 1.0 / self.declare_parameter('rate', 30.0).value
        # The name of the robot in the view, when it shows several.
        self._robot = self.declare_parameter('robot', '').value
        self._channel = self.declare_parameter('channel', 'joints').value
        self._entity = self.declare_parameter('entity', '').value
        self._last_stamp = None
        self._angles = {}
        self._pending = None
        self._client = self.create_client(GetEntityState, 'get_entity_state') if self._entity else None
        # For a simulator stepped in lockstep (step_sync): an empty message here once each joint
        # state is dealt with (written with its pose, or left out), so that the next step waits for it.
        ack = self.declare_parameter('ack_topic', '').value
        self._ack = self.create_publisher(Empty, ack, 10) if ack else None
        self.create_subscription(JointState, topic, self._on_joint_states, qos_profile_sensor_data)

    def _on_joint_states(self, msg):
        # Every n-th message, by the messages' own time: the lines are then evenly apart in the
        # simulation, which a timer of this node's is not (30 a second out of 50 would take
        # one message, then two).
        stamp = msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec or 1e-9 * self.get_clock().now().nanoseconds
        if self._last_stamp is not None and 0 <= stamp - self._last_stamp < self._period - 1e-6:
            self._done()
            return
        joints = dict(zip(msg.name, msg.position))
        if self._client is None:
            self._last_stamp = stamp
            self._write(joints, stamp)
            self._done()
        elif self._pending is None and self._client.service_is_ready():
            # The pose is asked now and goes out with these joints, so a line is one moment.
            # A message that comes before the answer is left out.
            self._last_stamp = stamp
            self._pending = self._client.call_async(GetEntityState.Request(entity=self._entity))
            self._pending.add_done_callback(lambda future: self._on_entity_state(future, joints, stamp))
        else:
            self._done()

    def _on_entity_state(self, future, joints, stamp):
        self._pending = None
        response = future.result()
        if response is None or response.result.result != response.result.RESULT_OK:
            self._done()
            return
        pose = response.state.pose
        for name, angle in zip(('base:yaw', 'base:pitch', 'base:roll'), yaw_pitch_roll(pose.orientation)):
            self._angles[name] = unwrapped(angle, self._angles.get(name))
        self._write({'base:x': pose.position.x, 'base:y': pose.position.y, 'base:z': pose.position.z, **self._angles, **joints}, stamp)
        self._done()

    def _done(self):
        if self._ack is not None:
            self._ack.publish(Empty())

    def _write(self, joints, stamp):
        data = {'joints': joints, 'units': 'rad'}
        if self._robot:
            data['robot'] = self._robot
        sys.stdout.write(json.dumps({'channel': self._channel, 'stamp': round(stamp, 6), 'data': data}) + '\n')
        sys.stdout.flush()


def main():
    rclpy.init()
    try:
        rclpy.spin(JointStatesJsonl())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
