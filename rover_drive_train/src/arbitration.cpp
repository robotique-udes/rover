#include "rover_drive_train/arbitration.hpp"

#include <rover_lib2/helpers/constants.hpp>

#include <rclcpp/qos.hpp>
#include <rclcpp/subscription_options.hpp>

Arbitration::Arbitration():
    Node("arbitration")
{
    _arbitration.arbitration = rover_msgs::msg::DrivetrainArbitration::TELEOP;

    // Teleop only publishes while L1 is held, so a missed deadline is normal once L1 is released
    rclcpp::SubscriptionOptions teleopSubOptions;
    teleopSubOptions.event_callbacks.deadline_callback = [this](rclcpp::QOSDeadlineRequestedInfo& info_)
    {
        if (info_.total_count_change > 0 && !_deadlineWarningActive)
        {
            _deadlineWarningActive = true;
            RCLCPP_DEBUG(this->get_logger(), "No teleop command for %ld ms", Constants::Qos::COMMAND_DEADLINE.count());
        }
    };

    _sub_cmdVelTeleop = this->create_subscription<geometry_msgs::msg::TwistStamped>(
        Constants::Topics::DriveTrain::CMD_VEL_TELEOP,
        Constants::Qos::command(),
        [this](const geometry_msgs::msg::TwistStamped& msg_)
        {
            this->CB_teleop(msg_);
        },
        teleopSubOptions);
    _sub_cmdVelAuto
        = this->create_subscription<geometry_msgs::msg::TwistStamped>(Constants::Topics::DriveTrain::CMD_VEL_AUTO,
                                                                      rclcpp::QoS(rclcpp::KeepLast(1)),
                                                                      [this](const geometry_msgs::msg::TwistStamped& msg_)
                                                                      {
                                                                          this->CB_auto(msg_);
                                                                      });
    _sub_safetyStatus = this->create_subscription<rover_msgs::msg::SafetyStatus>(Constants::Topics::Security::SAFETY_STATUS,
                                                                                 rclcpp::QoS(rclcpp::KeepLast(1)),
                                                                                 [this](const rover_msgs::msg::SafetyStatus& msg_)
                                                                                 {
                                                                                     this->CB_safetyStatus(msg_);
                                                                                 });

    _pub_cmdVel = this->create_publisher<geometry_msgs::msg::TwistStamped>(Constants::Topics::DriveTrain::CMD_VEL_CONTROLLER,
                                                                           rclcpp::QoS(rclcpp::KeepLast(1)));
    _pub_arbitrationStatus
        = this->create_publisher<rover_msgs::msg::DrivetrainArbitration>(TOPIC_ARBITRATION_STATUS, QOS_DEFAULT);

    _srv_arbitrationControl = this->create_service<rover_msgs::srv::DriveTrainArbitration>(
        SERVICE_ARBITRATION_CONTROL,
        [this](const rover_msgs::srv::DriveTrainArbitration::Request::SharedPtr& request_,
               const rover_msgs::srv::DriveTrainArbitration::Response::SharedPtr& response_)
        {
            this->CB_arbitrationControl(request_, response_);
        });

    _timer_status = this->create_wall_timer(STATUS_PERIOD,
                                            [this]()
                                            {
                                                this->publishStatus();
                                            });
}

// Pressing L1 takes over from auton, never from NONE (drive train disabled from the GUI)
void Arbitration::CB_teleop(const geometry_msgs::msg::TwistStamped& msg_)
{
    _deadlineWarningActive = false;

    if (_arbitration.arbitration == rover_msgs::msg::DrivetrainArbitration::AUTONOMUS)
    {
        this->setArbitration(rover_msgs::msg::DrivetrainArbitration::TELEOP, "L1 pressed");
    }

    if (_arbitration.arbitration == rover_msgs::msg::DrivetrainArbitration::TELEOP)
    {
        _pub_cmdVel->publish(msg_);
    }
}

void Arbitration::CB_auto(const geometry_msgs::msg::TwistStamped& msg_) const
{
    if (_arbitration.arbitration == rover_msgs::msg::DrivetrainArbitration::AUTONOMUS)
    {
        _pub_cmdVel->publish(msg_);
    }
}

void Arbitration::CB_safetyStatus(const rover_msgs::msg::SafetyStatus& msg_)
{
    _safetyStatus = msg_;

    if (_arbitration.arbitration == rover_msgs::msg::DrivetrainArbitration::AUTONOMUS && !msg_.motion_allowed && !msg_.standalone)
    {
        this->setArbitration(rover_msgs::msg::DrivetrainArbitration::TELEOP, "the rover was stopped");
    }
}

void Arbitration::CB_arbitrationControl(const rover_msgs::srv::DriveTrainArbitration::Request::ConstSharedPtr& request_,
                                        const rover_msgs::srv::DriveTrainArbitration::Response::SharedPtr& response_)
{
    const uint8_t target = request_->target_arbitration.arbitration;

    if (target == rover_msgs::msg::DrivetrainArbitration::NONE || target == rover_msgs::msg::DrivetrainArbitration::TELEOP)
    {
        this->setArbitration(target, "requested");
    }
    else if (target == rover_msgs::msg::DrivetrainArbitration::AUTONOMUS)
    {
        if (_safetyStatus.has_value() && _safetyStatus->motion_allowed)
        {
            this->setArbitration(target, "requested");
        }
        else
        {
            RCLCPP_WARN(this->get_logger(), "Auton refused: the rover is stopped, press L1 to restart it first");
        }
    }
    else
    {
        RCLCPP_ERROR(this->get_logger(), "Unknown arbitration requested: %u", target);
    }

    response_->current_arbitration = _arbitration;
}

// Every change stops the rover until the new source sends a command, diff_drive_controller would otherwise keep
// the last one until its timeout
void Arbitration::setArbitration(uint8_t arbitration_, const char* reason_)
{
    if (_arbitration.arbitration == arbitration_)
    {
        return;
    }

    _arbitration.arbitration = arbitration_;
    RCLCPP_INFO(this->get_logger(), "Arbitration set to %u (%s)", arbitration_, reason_);

    geometry_msgs::msg::TwistStamped stop;
    stop.header.stamp = this->now();
    _pub_cmdVel->publish(stop);
    this->publishStatus();
}

void Arbitration::publishStatus(void) const
{
    _pub_arbitrationStatus->publish(_arbitration);
}

int main(int argc, char* argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<Arbitration>());
    rclcpp::shutdown();

    return 0;
}
