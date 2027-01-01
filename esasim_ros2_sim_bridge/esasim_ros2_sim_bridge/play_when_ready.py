"""Sets a paused simulator playing (/set_simulation_state) once the ROS graph has settled.

  ros2 run esasim_ros2_sim_bridge play_when_ready [--expect-change] [--settle <s>] [--timeout <s>] [--no-play]
      [--recorded all | --recorded <topic> ...]

For a run that starts the same way every time: the simulator waits, paused, while the nodes
under test and the recorder start; it plays when nothing has changed in the graph (nodes,
topics, publishers, subscribers) for --settle seconds.

  --expect-change  the nodes are started after this prints "watching": wait for them to show
                   in the graph before counting the quiet time
  --recorded       topics a recorder (ros2 bag record) is to take: each one that has a
                   publisher must have a subscriber too; "all" means every topic

  --no-play        only wait: something else moves the simulator then (step_sync)

After --timeout seconds it plays anyway, and says so on stderr.
"""
import argparse
import sys
import time

import rclpy
from simulation_interfaces.msg import SimulationState
from simulation_interfaces.srv import SetSimulationState


def graph_of(node):
    """What is in the ROS graph now, to compare with later: the nodes, and each topic's publishers and subscribers."""
    topics = {name: (node.count_publishers(name), node.count_subscribers(name)) for name, _ in node.get_topic_names_and_types()}
    return sorted(node.get_node_names_and_namespaces()), topics


def unrecorded(topics, recorded):
    """The topics to record that are published and that nobody listens to yet."""
    names = [name for name in topics if '/_' not in name] if recorded == ['all'] else recorded  # a recorder leaves hidden topics out
    return sorted(name for name in names if topics.get(name, (0, 0))[0] > 0 and topics[name][1] == 0)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--expect-change', action='store_true')
    parser.add_argument('--settle', type=float, default=2.0, help='seconds the graph must stay as it is')
    parser.add_argument('--timeout', type=float, default=30.0, help='seconds after which it plays anyway')
    parser.add_argument('--recorded', nargs='*', default=[])
    parser.add_argument('--no-play', action='store_true')
    arguments = parser.parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])

    rclpy.init()
    node = rclpy.create_node('play_when_ready')
    client = node.create_client(SetSimulationState, 'set_simulation_state')
    if not client.wait_for_service(timeout_sec=arguments.timeout):
        sys.exit('play_when_ready: no /set_simulation_state after %g s' % arguments.timeout)
    time.sleep(0.5)  # for this node to see what is there already
    first = last = graph_of(node)
    print('watching', flush=True)

    start = quiet_since = time.monotonic()
    changed, why = not arguments.expect_change, ''
    while True:
        time.sleep(0.1)
        now, graph = time.monotonic(), graph_of(node)
        if graph != last:
            last, quiet_since = graph, now
        changed = changed or graph != first
        waiting = unrecorded(graph[1], arguments.recorded)
        if changed and not waiting and now - quiet_since >= arguments.settle:
            break
        if now - start > arguments.timeout:
            why = ('the recorder does not listen to ' + ', '.join(waiting)) if waiting else \
                  'the graph kept changing' if changed else 'no node appeared'
            print('play_when_ready: playing after %g s though %s' % (arguments.timeout, why), file=sys.stderr)
            break

    if arguments.no_play:
        print('ready after %.1f s: %d nodes, %d topics' % (time.monotonic() - start, len(last[0]), len(last[1])), flush=True)
        return
    request = SetSimulationState.Request()
    request.state.state = SimulationState.STATE_PLAYING
    future = client.call_async(request)
    rclpy.spin_until_future_complete(node, future, timeout_sec=10.0)
    if not future.done():
        sys.exit('play_when_ready: /set_simulation_state did not answer')
    result = future.result().result
    if result.result not in (result.RESULT_OK, SetSimulationState.Response.ALREADY_IN_TARGET_STATE):
        sys.exit('play_when_ready: %s (result %d)' % (result.error_message, result.result))
    print('playing after %.1f s: %d nodes, %d topics' % (time.monotonic() - start, len(last[0]), len(last[1])), flush=True)
