#include <rclcpp/rclcpp.hpp>
#include <rover_msgs/msg/estop_state.hpp>
#include <rover_msgs/msg/propulsion_motor.hpp>
#include <rover_msgs/msg/safety_status.hpp>
#include <std_msgs/msg/empty.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <optional>
#include <string>
#include <vector>

class SafetyGate : public rclcpp::Node
{
    using Clock = std::chrono::steady_clock;

    static constexpr const char* TOPIC_CMD_WHEELS_IN = "/rover/drive_train/wheels_cmd_request";
    static constexpr const char* TOPIC_CMD_WHEELS_OUT = "/rover/drive_train/wheels_cmd_out";
    static constexpr const char* TOPIC_ESTOP_STATE = "/rover/security/estop_state";
    static constexpr const char* TOPIC_HEARTBEAT_BASE = "/base/heartbeat";
    static constexpr const char* TOPIC_HEARTBEAT_ROVER = "/rover/heartbeat";
    static constexpr const char* TOPIC_STATUS = "/rover/security/safety_status";

    static constexpr std::chrono::milliseconds CMD_TIMEOUT = std::chrono::milliseconds(200);
    static constexpr std::chrono::milliseconds ESTOP_TIMEOUT = std::chrono::milliseconds(500);
    static constexpr std::chrono::milliseconds HEARTBEAT_TIMEOUT = std::chrono::milliseconds(500);
    static constexpr std::chrono::milliseconds SEND_PERIOD = std::chrono::milliseconds(10);
    static constexpr std::chrono::milliseconds STATUS_PERIOD = std::chrono::milliseconds(200);
    static constexpr float NEUTRAL_THRESHOLD = 0.01F;

  public:
    SafetyGate();

  private:
    void CB_wheelsCmd(const rover_msgs::msg::PropulsionMotor& msg_);
    void CB_send(void);
    void updateStatus(void);
    void publishStatus(void) const;

    static bool isLost(const std::optional<Clock::time_point>& lastTime_, std::chrono::milliseconds timeout_);
    static bool isNeutral(const rover_msgs::msg::PropulsionMotor& cmd_);
    static std::string describe(const rover_msgs::msg::SafetyStatus& status_);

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
    rclcpp::Publisher<rover_msgs::msg::PropulsionMotor>::SharedPtr _pub_wheelsCmd;
    rclcpp::Publisher<rover_msgs::msg::SafetyStatus>::SharedPtr _pub_status;
    rclcpp::TimerBase::SharedPtr _timer_send;
    rclcpp::TimerBase::SharedPtr _timer_status;
};

SafetyGate::SafetyGate():
    Node("safety_gate")
{
    const rclcpp::QoS qos(rclcpp::KeepLast(1));

    _status.waiting_for_neutral = true;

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
    _status.base_heartbeat_lost = isLost(_lastHeartbeatBase, HEARTBEAT_TIMEOUT);
    _status.rover_heartbeat_lost = isLost(_lastHeartbeatRover, HEARTBEAT_TIMEOUT);
    _status.command_lost = isLost(_lastCmd, CMD_TIMEOUT);

    if (_status.estop_engaged || _status.estop_lost || _status.base_heartbeat_lost || _status.rover_heartbeat_lost)
    {
        _status.waiting_for_neutral = true;
    }
    else if (!_status.command_lost && isNeutral(_cmd))
    {
        _status.waiting_for_neutral = false;
    }

    _status.motion_allowed = !_status.waiting_for_neutral && !_status.command_lost;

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

bool SafetyGate::isNeutral(const rover_msgs::msg::PropulsionMotor& cmd_)
{
    return std::all_of(cmd_.target_speed.begin(),
                       cmd_.target_speed.end(),
                       [](float speed_)
                       {
                           return std::abs(speed_) < NEUTRAL_THRESHOLD;
                       });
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
    reasons += status_.command_lost ? " [no command]" : "";
    reasons += status_.waiting_for_neutral ? " [waiting for a command of 0]" : "";
    return reasons;
}

int main(int argc, char* argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<SafetyGate>());
    rclcpp::shutdown();

    return 0;
}
