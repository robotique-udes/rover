"""Starts ros2_control for the rover, with simulated hardware by default.

    ros2 launch rover_control control.launch.py use_rviz:=true
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import Command, EqualsSubstitution, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    description_pkg = get_package_share_directory('rover_description')
    control_pkg = get_package_share_directory('rover_control')

    tool = LaunchConfiguration('tool')
    use_mock_hardware = LaunchConfiguration('use_mock_hardware')

    robot_description = ParameterValue(
        Command([
            'xacro ', os.path.join(description_pkg, 'urdf', 'rover.urdf.xacro'),
            ' tool:=', tool,
            ' use_mock_hardware:=', use_mock_hardware,
        ]),
        value_type=str,
    )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description}],
    )

    controller_manager = Node(
        package='controller_manager',
        executable='ros2_control_node',
        parameters=[os.path.join(control_pkg, 'config', 'Controllers.yaml')],
        output='screen',
    )

    # The spawner waits for the controller manager and starts the controllers in order
    controllers_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster', 'diff_drive_controller'],
    )

    # The rockers have no actuator on the real rover, they can only be moved in simulation
    rocker_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['rocker_controller'],
        condition=IfCondition(use_mock_hardware),
    )

    arm_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['arm_controller'],
        condition=IfCondition(EqualsSubstitution(tool, 'arm')),
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', os.path.join(description_pkg, 'rviz', 'rover.rviz')],
        condition=IfCondition(LaunchConfiguration('use_rviz')),
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'tool',
            default_value='none',
            choices=['none', 'arm', 'science'],
            description='Module mounted on the rover, it must have been imported in urdf/<tool>/',
        ),
        DeclareLaunchArgument(
            'use_mock_hardware',
            default_value='true',
            choices=['true', 'false'],
            description='true: simulated hardware, false: real motors through rover_control/RoverSystem',
        ),
        DeclareLaunchArgument('use_rviz', default_value='false', choices=['true', 'false']),
        robot_state_publisher,
        controller_manager,
        controllers_spawner,
        rocker_spawner,
        arm_spawner,
        rviz,
    ])
