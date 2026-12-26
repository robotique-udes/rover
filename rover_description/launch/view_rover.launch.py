"""Test launch: shows the rover in RViz with joint sliders (no controllers).

    ros2 launch rover_description view_rover.launch.py tool:=arm
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg = get_package_share_directory('rover_description')
    xacro_path = os.path.join(pkg, 'urdf', 'rover.urdf.xacro')
    robot_description = ParameterValue(
        Command(['xacro ', xacro_path, ' tool:=', LaunchConfiguration('tool')]),
        value_type=str,
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'tool',
            default_value='none',
            choices=['none', 'arm', 'science'],
            description='Module mounted on the rover, it must have been imported in urdf/<tool>/',
        ),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[{'robot_description': robot_description}],
        ),
        Node(
            package='joint_state_publisher_gui',
            executable='joint_state_publisher_gui',
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            arguments=['-d', os.path.join(pkg, 'rviz', 'rover.rviz')],
        ),
    ])
