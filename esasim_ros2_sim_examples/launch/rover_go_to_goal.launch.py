"""The example's nodes for the rover (rover.urdf of mujoco_ros2_sim_tests): go_to_goal and the
wheels' commands from its cmd_vel.

  ros2 launch esasim_ros2_sim_examples rover_go_to_goal.launch.py goal_x:=3.0 goal_y:=2.0
      [tolerance:=0.05] [max_linear:=0.5] [max_angular:=1.5] [k_linear:=1.0] [k_angular:=2.5]
      [robot:=rover]
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

NUMBERS = {'goal_x': '1.0', 'goal_y': '0.0', 'tolerance': '0.05', 'max_linear': '0.5', 'max_angular': '1.5',
           'k_linear': '1.0', 'k_angular': '2.5'}


def generate_launch_description():
    robot = LaunchConfiguration('robot')
    sim_time = {'use_sim_time': True}
    return LaunchDescription(
        [DeclareLaunchArgument('robot', default_value='rover', description="The robot's topics are under /<robot>")]
        + [DeclareLaunchArgument(name, default_value=value) for name, value in NUMBERS.items()]
        + [
            Node(package='esasim_ros2_sim_examples', executable='go_to_goal', namespace=robot, output='screen',
                 parameters=[sim_time, {'pose_topic': 'ground_truth', 'cmd_vel_topic': 'cmd_vel'},
                             {name: ParameterValue(LaunchConfiguration(name), value_type=float) for name in NUMBERS}]),
            Node(package='esasim_ros2_sim_examples', executable='diff_drive_cmd_vel', namespace=robot, output='screen',
                 parameters=[sim_time, {'joint_commands_topic': 'joint_command', 'cmd_vel_topic': 'cmd_vel',
                                        'wheel_radius': 0.1, 'wheel_separation': 0.4}]),
        ])
