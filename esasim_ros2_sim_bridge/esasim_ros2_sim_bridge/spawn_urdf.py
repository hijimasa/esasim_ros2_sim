"""Spawns a URDF file through /spawn_entity (simulation_interfaces), waiting for the simulator.

  ros2 run esasim_ros2_sim_bridge spawn_urdf <robot.urdf> <name> [x y z yaw] [--timeout <s>]
"""
import argparse
import math
import os
import sys

import rclpy
from simulation_interfaces.srv import SpawnEntity


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('urdf')
    parser.add_argument('name')
    parser.add_argument('pose', nargs='*', type=float, default=[0.0, 0.0, 0.0, 0.0], help='x y z yaw')
    parser.add_argument('--timeout', type=float, default=30.0, help='seconds to wait for the simulator')
    arguments = parser.parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])
    if len(arguments.pose) != 4:
        parser.error('the pose is x y z yaw')

    rclpy.init()
    node = rclpy.create_node('spawn_urdf')
    client = node.create_client(SpawnEntity, 'spawn_entity')
    if not client.wait_for_service(timeout_sec=arguments.timeout):
        sys.exit('spawn_urdf: no /spawn_entity after %g s' % arguments.timeout)
    request = SpawnEntity.Request()
    request.name = arguments.name
    request.entity_resource.uri = os.path.abspath(arguments.urdf)
    x, y, z, yaw = arguments.pose
    request.initial_pose.pose.position.x, request.initial_pose.pose.position.y = x, y
    request.initial_pose.pose.position.z = z
    request.initial_pose.pose.orientation.z = math.sin(yaw / 2)
    request.initial_pose.pose.orientation.w = math.cos(yaw / 2)
    future = client.call_async(request)
    rclpy.spin_until_future_complete(node, future, timeout_sec=arguments.timeout)
    if not future.done():
        sys.exit('spawn_urdf: /spawn_entity did not answer in %g s' % arguments.timeout)
    result = future.result().result
    if result.result != result.RESULT_OK:
        sys.exit('spawn_urdf: %s (result %d)' % (result.error_message, result.result))
    print('spawned ' + future.result().entity_name)
