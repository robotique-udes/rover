bool motion_allowed
bool standalone             # launched with standalone:=true: no base heartbeat, restarts by itself after a stop
bool estop_engaged
string[] estop_engaged_by
bool estop_lost
bool base_heartbeat_lost
bool rover_heartbeat_lost
bool command_lost           # nothing from ros2_control (RoverSystem)
bool waiting_for_restart    # the stop causes are gone, release then press L1 to drive again
