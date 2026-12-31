"""A simulator that speaks simulation_interfaces (/spawn_entity, /clock, ...).

  ros2 launch esasim_ros2_sim_bringup sim.launch.py [backend:=mujoco] [world:=<a world file>]
      [start_paused:=true] [realtime_factor:=1.0] [gui:=true]

What comes after (spawning, the stack under test, recording) only uses simulation_interfaces
and the robots' topics, so it does not change with the backend.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare

# backend: (package, launch file)
BACKENDS = {
    'mujoco': ('mujoco_ros2_sim_core', 'mujoco_sim.launch.py'),
}


def include_backend(context):
    package, launch_file = BACKENDS[LaunchConfiguration('backend').perform(context)]
    # The other arguments are the backend's own: declared here, an argument left out would
    # hide the backend's default. Given on the command line, they reach the included file.
    return [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([FindPackageShare(package), 'launch', launch_file])))]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('backend', default_value='mujoco', choices=sorted(BACKENDS)),
        OpaqueFunction(function=include_backend),
    ])
