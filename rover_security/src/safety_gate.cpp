#include <rclcpp/rclcpp.hpp>
#include <rover_lib2/helpers/constants.hpp>
#include <rover_msgs/msg/estop_state.hpp>
#include <rover_msgs/msg/joy.hpp>
#include <rover_msgs/msg/propulsion_motor.hpp>
#include <rover_msgs/msg/safety_status.hpp>
#include <std_msgs/msg/empty.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <optional>
#include <string>
#include <utility>
#include <vector>

// Last node before the motors. Stops the wheels on any stop cause, then keeps them stopped once the causes are gone
// until the operator restarts: L1 released then pressed, both seen after the causes cleared. Resetting a stop must
// never restart the rover by itself.
// standalone (launch parameter, for when the rover leaves the base on purpose): no base heartbeat, and the rover
// restarts by itself once the causes are gone.
class SafetyGate : public rclcpp::Node
{
    using Clock = std::chrono::steady_clock;

    static constexpr const char* TOPIC_CMD_WHEELS_IN = "/rover/drive_train/wheels_cmd_request";
    static constexpr const char* TOPIC_CMD_WHEELS_OUT = "/rover/drive_train/wheels_cmd_out";
    static constexpr const char* TOPIC_ESTOP_STATE = "/rover/security/estop_state";
    static constexpr const char* TOPIC_HEARTBEAT_BASE = "/base/heartbeat";
    static constexpr const char* TOPIC_HEARTBEAT_ROVER = "/rover/heartbeat";
    static constexpr const char* TOPIC_JOY_DRIVE_TRAIN = "/base/joy/drive_train";
    static constexpr const char* TOPIC_STATUS = "/rover/security/safety_status";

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

SafetyGate::SafetyGate():
    Node("safety_gate")
{
    rcl_interfaces::msg::ParameterDescriptor standaloneDescriptor;
    standaloneDescriptor.description
        = "The rover is away from the base on purpose: no base heartbeat, and it restarts by itself after a stop";
    standaloneDescriptor.read_only = true;
    _standalone = this->declare_parameter<bool>("standalone", false, standaloneDescriptor);
    if (_standalone)
    {
        RCLCPP_WARN(this->get_logger(), "Standalone: base heartbeat ignored, the rover restarts by itself after a stop");
    }

    const rclcpp::QoS qos(rclcpp::KeepLast(1));

    _status.standalone = _standalone;
    _status.waiting_for_restart = !_standalone;

    _pub_wheelsCmd = this->create_publisher<rover_msgs::msg::PropulsionMotor>(TOPIC_CMD_WHEELS_OUT, qos);
    _pub_status = this->create_publisher<rover_msgs::msg::SafetyStatus>(TOPIC_STATUS, qos);

    _sub_wheelsCmd
        = this->create_subscription<rover_msgs::msg::PropulsionMotor>(TOPIC_CMD_WHEELS_IN,
                                                                      qos,
                                                                      [this](const rover_msgs::msg::PropulsionMotor& msg_)
                                                                      {
                                                                          this->CB_wheelsCmd(msg_);
                                                                      });
    _sub_estop = this->create_subscription<rover_msgs::msg::EstopState>(TOPIC_ESTOP_STATE,
                                                                        qos,
                                                                        [this](const rover_msgs::msg::EstopState& msg_)
                                                                        {
                                                                            _estopEngagedBy = msg_.engaged_by;
                                                                            _lastEstop = Clock::now();
                                                                        });
    _sub_heartbeatBase = this->create_subscription<std_msgs::msg::Empty>(TOPIC_HEARTBEAT_BASE,
                                                                         qos,
                                                                         [this](const std_msgs::msg::Empty& /*msg_*/)
                                                                         {
                                                                             _lastHeartbeatBase = Clock::now();
                                                                         });
    _sub_heartbeatRover = this->create_subscription<std_msgs::msg::Empty>(TOPIC_HEARTBEAT_ROVER,
                                                                          qos,
                                                                          [this](const std_msgs::msg::Empty& /*msg_*/)
                                                                          {
                                                                              _lastHeartbeatRover = Clock::now();
                                                                          });
    _sub_joy = this->create_subscription<rover_msgs::msg::Joy>(TOPIC_JOY_DRIVE_TRAIN,
                                                               qos,
                                                               [this](const rover_msgs::msg::Joy& msg_)
                                                               {
                                                                   this->CB_joy(msg_);
                                                               });

    _timer_send = this->create_wall_timer(SEND_PERIOD,
                                          [this]()
                                          {
                                              this->CB_send();
                                          });
    _timer_status = this->create_wall_timer(STATUS_PERIOD,
                                            [this]()
                                            {
                                                this->publishStatus();
                                            });
}

void SafetyGate::CB_wheelsCmd(const rover_msgs::msg::PropulsionMotor& msg_)
{
    for (float speed : msg_.target_speed)
    {
        if (!std::isfinite(speed))
        {
            RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), 1000, "Wheel command ignored, it contains NaN or inf");
            return;
        }
    }

    for (size_t i = 0; i < _cmd.target_speed.size(); ++i)
    {
        _cmd.target_speed[i] = std::clamp(msg_.target_speed[i], -1.0F, 1.0F);
    }
    _lastCmd = Clock::now();
}

// Only a release followed by a press counts: a lost message can hide a restart, never create one
void SafetyGate::CB_joy(const rover_msgs::msg::Joy& msg_)
{
    this->updateStatus();
    if (_running || hasStopCause(_status))
    {
        return;
    }

    const bool deadmanPressed = msg_.joy_data[std::to_underlying(Constants::Keybinds::DriveTrain::DEADMAN_SWITCH)] > 0.5F;
    if (!deadmanPressed)
    {
        _deadmanReleaseSeen = true;
    }
    else if (_deadmanReleaseSeen)
    {
        _running = true;
        RCLCPP_INFO(this->get_logger(), "Restarted with L1");
        this->updateStatus();
    }
}

void SafetyGate::CB_send(void)
{
    this->updateStatus();
    _pub_wheelsCmd->publish(_status.motion_allowed ? _cmd : rover_msgs::msg::PropulsionMotor());
}

void SafetyGate::updateStatus(void)
{
    const rover_msgs::msg::SafetyStatus previous = _status;

    _status.estop_lost = isLost(_lastEstop, ESTOP_TIMEOUT);
    _status.estop_engaged = !_estopEngagedBy.empty();
    _status.estop_engaged_by = _estopEngagedBy;
    _status.base_heartbeat_lost = !_standalone && isLost(_lastHeartbeatBase, HEARTBEAT_TIMEOUT);
    _status.rover_heartbeat_lost = isLost(_lastHeartbeatRover, HEARTBEAT_TIMEOUT);
    _status.command_lost = isLost(_lastCmd, CMD_TIMEOUT);

    if (hasStopCause(_status))
    {
        _running = false;
        _deadmanReleaseSeen = false;
    }
    else if (_standalone)
    {
        _running = true;
    }

    _status.motion_allowed = _running;
    _status.waiting_for_restart = !_running && !hasStopCause(_status);

    if (_status != previous)
    {
        if (_status.motion_allowed)
        {
            RCLCPP_INFO(this->get_logger(), "Wheels allowed to move");
        }
        else
        {
            RCLCPP_WARN(this->get_logger(), "Wheels stopped:%s", describe(_status).c_str());
        }
        this->publishStatus();
    }
}

void SafetyGate::publishStatus(void) const
{
    _pub_status->publish(_status);
}

bool SafetyGate::isLost(const std::optional<Clock::time_point>& lastTime_, std::chrono::milliseconds timeout_)
{
    return !lastTime_.has_value() || Clock::now() - *lastTime_ > timeout_;
}

bool SafetyGate::hasStopCause(const rover_msgs::msg::SafetyStatus& status_)
{
    return status_.estop_engaged || status_.estop_lost || status_.base_heartbeat_lost || status_.rover_heartbeat_lost
           || status_.command_lost;
}

std::string SafetyGate::describe(const rover_msgs::msg::SafetyStatus& status_)
{
    std::string reasons;
    reasons += status_.estop_lost ? " [no e-stop node]" : "";
    for (const std::string& source : status_.estop_engaged_by)
    {
        reasons += " [e-stop: " + source + "]";
    }
    reasons += status_.base_heartbeat_lost ? " [base heartbeat lost]" : "";
    reasons += status_.rover_heartbeat_lost ? " [rover heartbeat lost]" : "";
    reasons += status_.command_lost ? " [no command from ros2_control]" : "";
    reasons += status_.waiting_for_restart ? " [release then press L1 to restart]" : "";
    return reasons;
}

int main(int argc, char* argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<SafetyGate>());
    rclcpp::shutdown();

    return 0;
}
