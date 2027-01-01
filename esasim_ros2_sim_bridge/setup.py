from setuptools import find_packages, setup

package_name = 'esasim_ros2_sim_bridge'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Masaaki Hijikata',
    maintainer_email='hijimasa@gmail.com',
    description="The nodes EsaSim's blocks run: ROS 2 topics as JSON lines on stdout.",
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'joint_commands_stdin = esasim_ros2_sim_bridge.joint_commands_stdin:main',
            'play_when_ready = esasim_ros2_sim_bridge.play_when_ready:main',
            'joint_states_jsonl = esasim_ros2_sim_bridge.joint_states_jsonl:main',
            'spawn_urdf = esasim_ros2_sim_bridge.spawn_urdf:main',
            'step_sync = esasim_ros2_sim_bridge.step_sync:main',
            'urdf_to_robot_json = esasim_ros2_sim_bridge.urdf_to_robot_json:main',
        ],
    },
)
