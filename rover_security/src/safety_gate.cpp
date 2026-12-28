#include "rover_security/safety_gate.hpp"

#include <rover_lib2/helpers/constants.hpp>

#include <algorithm>
#include <cmath>
#include <utility>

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

    _pub_wheelsCmd = this->create_publisher<rover_msgs::msg::PropulsionMotor>(Constants::Topics::DriveTrain::WHEELS_CMD_OUT, qos);
    _pub_status = this->create_publisher<rover_msgs::msg::SafetyStatus>(Constants::Topics::Security::SAFETY_STATUS, qos);

    _sub_wheelsCmd
        = this->create_subscription<rover_msgs::msg::PropulsionMotor>(Constants::Topics::DriveTrain::WHEELS_CMD_REQUEST,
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
    _sub_joy = this->create_subscription<rover_msgs::msg::Joy>(Constants::Topics::DriveTrain::JOY,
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
    if (_running || this->hasStopCause(_status))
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

    _status.estop_lost = this->isLost(_lastEstop, ESTOP_TIMEOUT);
    _status.estop_engaged = !_estopEngagedBy.empty();
    _status.estop_engaged_by = _estopEngagedBy;
    _status.base_heartbeat_lost = !_standalone && this->isLost(_lastHeartbeatBase, HEARTBEAT_TIMEOUT);
    _status.rover_heartbeat_lost = this->isLost(_lastHeartbeatRover, HEARTBEAT_TIMEOUT);
    _status.command_lost = this->isLost(_lastCmd, CMD_TIMEOUT);

    if (this->hasStopCause(_status))
    {
        _running = false;
        _deadmanReleaseSeen = false;
    }
    else if (_standalone)
    {
        _running = true;
    }

    _status.motion_allowed = _running;
    _status.waiting_for_restart = !_running && !this->hasStopCause(_status);

    if (_status != previous)
    {
        if (_status.motion_allowed)
        {
            RCLCPP_INFO(this->get_logger(), "Wheels allowed to move");
        }
        else
        {
            RCLCPP_WARN(this->get_logger(), "Wheels stopped:%s", this->describe(_status).c_str());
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
