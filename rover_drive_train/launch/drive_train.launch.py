import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch.substitutions import TextSubstitution
from launch_ros.actions import Node

def generate_launch_description():
        ld: LaunchDescription = LaunchDescription()

        teleop_node = Node (package="rover_drive_train",
                                    namespace="/rover/drive_train",
                                    executable="teleop",
                                    name="teleop",
                                    # Keep equal to max_speed in drive_train.ros2_control.xacro and wheel_separation in Controllers.yaml
                                    parameters=[{"max_speed": 1.0},
                                                {"wheel_separation": 0.67}]
                                                )
        
        arbitration_node = Node(package="rover_drive_train",
                                        namespace="/rover/drive_train",
                                        executable="arbitration",
                                        name="demux",
                                        )
        
        ld.add_action(teleop_node)
        ld.add_action(arbitration_node)

        return ld
