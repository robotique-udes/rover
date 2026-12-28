#ifndef ROVER_SECURITY_SAFETY_GATE_HPP
#define ROVER_SECURITY_SAFETY_GATE_HPP

#include <rclcpp/rclcpp.hpp>
#include <rover_msgs/msg/estop_state.hpp>
#include <rover_msgs/msg/joy.hpp>
#include <rover_msgs/msg/propulsion_motor.hpp>
#include <rover_msgs/msg/safety_status.hpp>
#include <std_msgs/msg/empty.hpp>

#include <chrono>
#include <optional>
#include <string>
#include <vector>

// Last node before the motors. Stops the wheels on any stop cause, then keeps them stopped once the causes are gone
// until the operator restarts: L1 released then pressed, both seen after the causes cleared. Resetting a stop must
// never restart the rover by itself.
// standalone (launch parameter, for when the rover leaves the base on purpose): no base heartbeat, and the rover
// restarts by itself once the causes are gone.
class SafetyGate : public rclcpp::Node
{
    using Clock = std::chrono::steady_clock;

    static constexpr const char* TOPIC_ESTOP_STATE = "/rover/security/estop_state";
    static constexpr const char* TOPIC_HEARTBEAT_BASE = "/base/heartbeat";
    static constexpr const char* TOPIC_HEARTBEAT_ROVER = "/rover/heartbeat";

    static constexpr std::chrono::milliseconds CMD_TIMEOUT = std::chrono::milliseconds(200);
    static constexpr std::chrono::milliseconds ESTOP_TIMEOUT = std::chrono::milliseconds(500);
    static constexpr std::chrono::milliseconds HEARTBEAT_TIMEOUT = std::chrono::milliseconds(500);
    static constexpr std::chrono::milliseconds SEND_PERIOD = std::chrono::milliseconds(10);
    static constexpr std::chrono::milliseconds STATUS_PERIOD = std::chrono::milliseconds(200);

  public:
    SafetyGate();

  private:
    void CB_wheelsCmd(const rover_msgs::msg::PropulsionMotor& msg_);
    void CB_joy(const rover_msgs::msg::Joy& msg_);
    void CB_send(void);
    void updateStatus(void);
    void publishStatus(void) const;

    static bool isLost(const std::optional<Clock::time_point>& lastTime_, std::chrono::milliseconds timeout_);
    static bool hasStopCause(const rover_msgs::msg::SafetyStatus& status_);
    static std::string describe(const rover_msgs::msg::SafetyStatus& status_);

    bool _standalone = false;
    bool _running = false;
    bool _deadmanReleaseSeen = false;  // L1 seen released since the stop causes cleared

    rover_msgs::msg::PropulsionMotor _cmd;
    rover_msgs::msg::SafetyStatus _status;
    std::vector<std::string> _estopEngagedBy;

    std::optional<Clock::time_point> _lastCmd;
    std::optional<Clock::time_point> _lastEstop;
    std::optional<Clock::time_point> _lastHeartbeatBase;
    std::optional<Clock::time_point> _lastHeartbeatRover;

    rclcpp::Subscription<rover_msgs::msg::PropulsionMotor>::SharedPtr _sub_wheelsCmd;
    rclcpp::Subscription<rover_msgs::msg::EstopState>::SharedPtr _sub_estop;
    rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr _sub_heartbeatBase;
    rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr _sub_heartbeatRover;
    rclcpp::Subscription<rover_msgs::msg::Joy>::SharedPtr _sub_joy;
    rclcpp::Publisher<rover_msgs::msg::PropulsionMotor>::SharedPtr _pub_wheelsCmd;
    rclcpp::Publisher<rover_msgs::msg::SafetyStatus>::SharedPtr _pub_status;
    rclcpp::TimerBase::SharedPtr _timer_send;
    rclcpp::TimerBase::SharedPtr _timer_status;
};

#endif  // ROVER_SECURITY_SAFETY_GATE_HPP
