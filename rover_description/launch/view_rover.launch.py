"""Test launch: shows rover.urdf in RViz with joint sliders.

Expected layout:
    launch/view_rover.launch.py
    urdf/rover.urdf
    urdf/assets/*.stl

Run from the launch/ folder:
    ros2 launch ./view_rover.launch.py
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_setup(context):
    here = os.path.dirname(os.path.realpath(__file__))
    urdf_dir = os.path.join(here, '..', 'urdf')
    config_name = LaunchConfiguration('config_dir').perform(context)
    config_dir = os.path.normpath(os.path.join(urdf_dir, config_name))
    urdf_path = os.path.normpath(os.path.join(config_dir, 'rover.urdf'))

    # The URDF uses package://assets/..., which only resolves if "assets" is a
    # ROS package. Rewrite it to absolute file:// paths so RViz finds the STLs.
    assets_dir = os.path.normpath(os.path.join(config_dir, 'assets'))
    assets_uri = 'file://' + assets_dir + '/'
    with open(urdf_path, 'r') as f:
        urdf = f.read().replace('package://assets/', assets_uri)

    return [
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[{'robot_description': urdf}],
        ),
        Node(
            package='joint_state_publisher_gui',
            executable='joint_state_publisher_gui',
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            arguments=['-d', os.path.normpath(
                os.path.join(here, '..', 'rviz', 'rover.rviz'))],
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'config_dir',
            default_value='default',
            choices=['default', 'with_arm', 'with_science'],
            description='Select which generated rover configuration to display',
        ),
        OpaqueFunction(function=launch_setup),
    ])