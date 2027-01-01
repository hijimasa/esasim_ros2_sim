"""Steps a paused simulator in lockstep with the nodes under test.

  ros2 run esasim_ros2_sim_bridge step_sync --wait <topic> [<topic> ...]
      [--steps <n>] [--timeout <s>]

Over and over: /step_simulation (simulation_interfaces) for --steps steps, then wait until a
new message has come on every --wait topic, which is the nodes' answer to that step (a
controller's command, say). The simulation then goes as fast as the nodes answer, and no
faster, so a run repeats itself whatever the load of the machine.

  --steps    steps of the simulator per cycle (one is its step_simulation_dt, 0.02 s by
             default): as long as the period of the topic the nodes answer to
  --timeout  seconds to wait for the answer to a step before going on without it; a run
             where that happens is not in lockstep, and the summary counts them

It runs until it is stopped (SIGINT), and stops with an error when the first steps get no
answer at all (a wrong topic, most likely). On the end it prints one line of JSON: {"cycles", "unanswered", "wall_seconds"}.
"""
import argparse
import json
import sys
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rosidl_runtime_py.utilities import get_message
from simulation_interfaces.srv import StepSimulation

FIRST_CYCLES = 3  # without an answer to any of these, the topics are not what the nodes answer on


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--wait', nargs='+', required=True)
    parser.add_argument('--steps', type=int, default=1)
    parser.add_argument('--timeout', type=float, default=1.0)
    arguments = parser.parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])

    rclpy.init()
    node = rclpy.create_node('step_sync')
    client = node.create_client(StepSimulation, 'step_simulation')
    if not client.wait_for_service(timeout_sec=30.0):
        sys.exit('step_sync: no /step_simulation')

    # The topics' types are the graph's: any message will do as an answer, so it is not decoded.
    seen = {topic: 0 for topic in arguments.wait}
    deadline = time.monotonic() + 10.0
    while True:
        types = dict(node.get_topic_names_and_types())
        missing = [topic for topic in arguments.wait if topic not in types]
        if not missing:
            break
        if time.monotonic() > deadline:
            sys.exit('step_sync: no such topic: ' + ', '.join(missing))
        time.sleep(0.1)

    def count(topic):
        def on_message(_):
            seen[topic] += 1
        return on_message

    for topic in arguments.wait:
        node.create_subscription(get_message(types[topic][0]), topic, count(topic), 10, raw=True)
    # The publishers have to find these subscriptions before the first step, or its answer is lost.
    deadline = time.monotonic() + 5.0
    while any(node.count_publishers(topic) == 0 for topic in arguments.wait) and time.monotonic() < deadline:
        time.sleep(0.05)
    time.sleep(0.3)

    request = StepSimulation.Request()
    request.steps = arguments.steps
    cycles = unanswered = 0
    start = time.monotonic()
    try:
        while rclpy.ok():
            before = dict(seen)
            future = client.call_async(request)
            rclpy.spin_until_future_complete(node, future, timeout_sec=30.0)
            if not future.done():
                sys.exit('step_sync: /step_simulation did not answer')
            result = future.result().result
            if result.result != result.RESULT_OK:
                sys.exit('step_sync: %s (result %d)' % (result.error_message, result.result))
            deadline = time.monotonic() + arguments.timeout
            while any(seen[topic] == before[topic] for topic in arguments.wait) and time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=max(0.0, deadline - time.monotonic()))
            cycles += 1
            if any(seen[topic] == before[topic] for topic in arguments.wait):
                unanswered += 1
                if cycles == unanswered == FIRST_CYCLES:
                    sys.exit('step_sync: no message on %s after the first %d steps: the nodes do not answer there'
                             % (', '.join(t for t in arguments.wait if seen[t] == 0), FIRST_CYCLES))
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        print(json.dumps({'cycles': cycles, 'unanswered': unanswered, 'wall_seconds': round(time.monotonic() - start, 2)}), flush=True)
