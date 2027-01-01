from glob import glob

from setuptools import find_packages, setup

package_name = 'esasim_ros2_sim_examples'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Masaaki Hijikata',
    maintainer_email='hijimasa@gmail.com',
    description='Nodes to try the evaluation blocks with: a rover driven to a goal.',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'diff_drive_cmd_vel = esasim_ros2_sim_examples.diff_drive_cmd_vel:main',
            'go_to_goal = esasim_ros2_sim_examples.go_to_goal:main',
        ],
    },
)
