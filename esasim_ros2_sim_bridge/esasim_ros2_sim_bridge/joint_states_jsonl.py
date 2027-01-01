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
short way between two lines. The pose is asked as each joint state comes, and the answers,
which carry the simulation's time, make a series of poses; a line gets the pose at the time of
its joint state, between the two answers around it. So a line is one moment at any speed of
the simulator, and an answer that is late or lost holds nothing up.
"""
import collections
import json
import math
import sys
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from simulation_interfaces.srv import GetEntityState
from std_msgs.msg import Empty

BASE = ('base:x', 'base:y', 'base:z', 'base:yaw', 'base:pitch', 'base:roll')
QUEUE = 1000  # joint states kept: those that wait for their pose, and those not yet read
ASKED = 8     # pose requests without an answer at most: more would only queue in the simulator
FORGET = 2.0  # seconds after which a request without an answer is given up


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
        self._waiting = collections.deque()  # (joints, stamp) that wait for a pose at their time, oldest first
        self._poses = collections.deque()    # (stamp, [x, y, z, yaw, pitch, roll]) from the answers, oldest first
        self._asked = collections.deque()    # (request, when) without an answer yet
        self._client = self.create_client(GetEntityState, 'get_entity_state') if self._entity else None
        # For a simulator stepped in lockstep (step_sync): an empty message here once each joint
        # state is dealt with (written with its pose, or left out), so that the next step waits for it.
        ack = self.declare_parameter('ack_topic', '').value
        self._ack = self.create_publisher(Empty, ack, 10) if ack else None
        # Reliable when the publishers are, so that no state is lost when they come faster than
        # this node reads them; best effort otherwise, which goes with any publisher. The
        # publishers are looked for a moment: the simulator is there before this node as a rule.
        deadline = time.monotonic() + 2.0
        publishers = self.get_publishers_info_by_topic(topic)
        while not publishers and time.monotonic() < deadline:
            time.sleep(0.1)
            publishers = self.get_publishers_info_by_topic(topic)
        reliable = bool(publishers) and all(p.qos_profile.reliability == ReliabilityPolicy.RELIABLE for p in publishers)
        self.create_subscription(JointState, topic, self._on_joint_states, QoSProfile(
            depth=QUEUE, reliability=ReliabilityPolicy.RELIABLE if reliable else ReliabilityPolicy.BEST_EFFORT))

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
        else:
            self._last_stamp = stamp
            self._waiting.append((joints, stamp))
            if len(self._waiting) > QUEUE:  # the simulator does not answer
                self._waiting.popleft()
            while self._asked and time.monotonic() - self._asked[0][1] > FORGET:
                self._client.remove_pending_request(self._asked.popleft()[0])
            if len(self._asked) < ASKED and self._client.service_is_ready():
                future = self._client.call_async(GetEntityState.Request(entity=self._entity))
                self._asked.append((future, time.monotonic()))
                future.add_done_callback(lambda future: self._on_entity_state(future, stamp))
            else:
                self._done()

    def _on_entity_state(self, future, asked_at):
        self._asked = collections.deque(a for a in self._asked if a[0] is not future)
        response = future.result()
        if response is not None and response.result.result == response.result.RESULT_OK:
            # The pose's own time; a simulator that gives none: the time of the joint state it was asked for.
            at = response.state.header.stamp.sec + 1e-9 * response.state.header.stamp.nanosec or asked_at
            if not self._poses or at > self._poses[-1][0]:
                pose, angles = response.state.pose, []
                for name, angle in zip(('base:yaw', 'base:pitch', 'base:roll'), yaw_pitch_roll(pose.orientation)):
                    self._angles[name] = unwrapped(angle, self._angles.get(name))
                    angles.append(self._angles[name])
                self._poses.append((at, [pose.position.x, pose.position.y, pose.position.z] + angles))
            self._write_ready()
        self._done()

    def _write_ready(self):
        """The lines of the joint states whose time the poses have reached."""
        while self._waiting and self._waiting[0][1] <= self._poses[-1][0] + 1e-9:
            joints, stamp = self._waiting.popleft()
            while len(self._poses) > 1 and self._poses[1][0] <= stamp + 1e-9:
                self._poses.popleft()
            (t0, p0), (t1, p1) = self._poses[0], self._poses[min(1, len(self._poses) - 1)]
            if stamp <= t0 + 1e-9 or t1 <= t0:  # at a pose's time, or before the first one
                pose = p0
            else:
                pose = [a + (b - a) * (stamp - t0) / (t1 - t0) for a, b in zip(p0, p1)]
            self._write({**dict(zip(BASE, pose)), **joints}, stamp)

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
