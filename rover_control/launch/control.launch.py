import os
 
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
 
# Must match the joint names in the URDF and in config/controllers.yaml
WHEEL_JOINTS = [
    'left_front_wheel_joint',
    'left_rear_wheel_joint',
    'right_front_wheel_joint',
    'right_rear_wheel_joint',
]
 
 
def ros2_control_block():
    joints = ''.join(
        f'''
    <joint name="{j}">
      <command_interface name="velocity"/>
      <state_interface name="position"/>
      <state_interface name="velocity"/>
    </joint>''' for j in WHEEL_JOINTS)
    return f'''
  <ros2_control name="DiffBotSystem" type="system">
    <hardware>
      <plugin>mock_components/GenericSystem</plugin>
      <param name="calculate_dynamics">true</param>
    </hardware>{joints}
  </ros2_control>
'''
 
 
def launch_setup(context):
    pkg = get_package_share_directory('diffbot_description')
 
    urdf_path = LaunchConfiguration('urdf').perform(context)
    if not urdf_path:
        urdf_path = os.path.join(pkg, 'urdf', 'diffbot.urdf')
    with open(urdf_path) as f:
        urdf = f.read()
 
    # Inject mock hardware unless the URDF already has its own block
    if '<ros2_control' not in urdf:
        urdf = urdf.replace('</robot>', ros2_control_block() + '</robot>')
 
    robot_description = {'robot_description': urdf}
    controllers_yaml = os.path.join(pkg, 'config', 'controllers.yaml')
 
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[robot_description],
    )
 
    controller_manager = Node(
        package='controller_manager',
        executable='ros2_control_node',
        parameters=[controllers_yaml],
        remappings=[('~/robot_description', '/robot_description')],
        output='screen',
    )
 
    joint_state_broadcaster = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster'],
    )
 
    diff_drive_controller = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['diff_drive_controller'],
    )
 
    # Start the drive controller after the broadcaster spawner has finished
    delay_diff_drive = RegisterEventHandler(
        OnProcessExit(
            target_action=joint_state_broadcaster,
            on_exit=[diff_drive_controller],
        )
    )
 
    return [robot_state_publisher, controller_manager,
            joint_state_broadcaster, delay_diff_drive]
 
 
def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'urdf', default_value='',
            description='Path to a URDF file (default: built-in mock)'),
        OpaqueFunction(function=launch_setup),
    ])
 