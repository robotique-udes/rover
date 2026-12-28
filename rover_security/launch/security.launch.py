from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

def generate_launch_description():
        ld: LaunchDescription = LaunchDescription()

        ld.add_action(DeclareLaunchArgument("standalone", default_value="false", choices=["true", "false"],
                                            description="true when the rover leaves the base on purpose: no base heartbeat, "
                                                        "it restarts by itself after a stop"))

        node_heartbeat_base = Node (package="rover_security",
                                    namespace="/base",
                                    executable="heartbeat",
                                    name="heartbeat",
                                    parameters=[{"heartbeat_frequency": 4}],
                                    remappings=[("security", "raw")])
 
        node_heartbeat_rover = Node (package="rover_security",
                                     namespace="/rover",
                                     executable="heartbeat",
                                     name="heartbeat",
                                     parameters=[{"heartbeat_frequency": 4}],
                                     remappings=[("security", "raw")])

        # TODO: remove engaged_at_startup once the GUI can release the e-stop
        node_estop = Node (package="rover_security",
                           namespace="/rover/security",
                           executable="estop",
                           name="estop",
                           parameters=[{"engaged_at_startup": False}])

        node_safety_gate = Node (package="rover_security",
                                 namespace="/rover/security",
                                 executable="safety_gate",
                                 name="safety_gate",
                                 parameters=[{"standalone": ParameterValue(LaunchConfiguration("standalone"), value_type=bool)}])
        
        ld.add_action(node_heartbeat_base)
        ld.add_action(node_heartbeat_rover)
        ld.add_action(node_estop)
        ld.add_action(node_safety_gate)

        return ld
