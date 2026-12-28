from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
        ld: LaunchDescription = LaunchDescription()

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
                                 name="safety_gate")
        
        ld.add_action(node_heartbeat_base)
        ld.add_action(node_heartbeat_rover)
        ld.add_action(node_estop)
        ld.add_action(node_safety_gate)

        return ld
