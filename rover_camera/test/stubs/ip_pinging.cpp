// Replaces ip_pinging.cpp of rover_lib in aruco_detection_test_node: aruco_detection always checks port 554 of the camera, which
// the RTSP test server can't use without root privileges
#include <rover_lib2/helpers/ip_pinging.hpp>

namespace RoverLib2
{
    bool isIPReachable(const std::string& /*ip_*/, size_t /*port_*/, size_t /*timeoutMs_*/)
    {
        return true;
    }
}  // namespace RoverLib2
