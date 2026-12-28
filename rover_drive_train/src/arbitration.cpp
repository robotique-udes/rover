#include <rover_lib2/helpers/macros.hpp>
#include <rover_lib2/helpers/constants.hpp>

#include <rover_msgs/srv/drive_train_arbitration.hpp>
#include <rover_msgs/msg/drivetrain_arbitration.hpp>
#include <rover_msgs/msg/safety_status.hpp>

#include <geometry_msgs/msg/twist_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/qos.hpp>
#include <rclcpp/subscription_options.hpp>

#include <optional>

// Chooses who drives: teleop (L1 held), autonomous (Nav2) or nobody, and forwards its velocity to diff_drive_controller.
// Not a safety node: safety_gate stops the wheels and decides when they may move again. The safety status is only
// used to keep the mode right: auton ends on any stop, unless the rover runs standalone, and can't start while stopped.
class Arbitration : public rclcpp::Node
{
    static constexpr const char* TOPIC_CMD_VEL_TELEOP = "/rover/drive_train/cmd_vel_teleop";
    static constexpr const char* TOPIC_CMD_VEL_AUTO = "/rover/drive_train/cmd_vel_auto";
    static constexpr const char* TOPIC_CMD_VEL_OUT = "/diff_drive_controller/cmd_vel";
    static constexpr const char* TOPIC_SAFETY_STATUS = "/rover/security/safety_status";
    static constexpr const char* SERVICE_ARBITRATION_CONTROL = "/rover/drive_train/demux_control";
    static constexpr const char* TOPIC_ARBITRATION_STATUS = "/rover/drive_train/demux_status";
    static constexpr std::chrono::milliseconds TELEOP_DEADLINE = std::chrono::milliseconds(200);
    static constexpr std::chrono::milliseconds TELEOP_LEASE_DURATION = std::chrono::milliseconds(300);
    static constexpr std::chrono::milliseconds STATUS_PERIOD = std::chrono::milliseconds(1000);

  public:
    Arbitration();

  private:
    void CB_teleop(const geometry_msgs::msg::TwistStamped& msg_);
    void CB_auto(const geometry_msgs::msg::TwistStamped& msg_) const;
    void CB_safetyStatus(const rover_msgs::msg::SafetyStatus& msg_);
    void CB_arbitrationControl(const rover_msgs::srv::DriveTrainArbitration::Request::ConstSharedPtr& request_,
                               const rover_msgs::srv::DriveTrainArbitration::Response::SharedPtr& response_);
    void setArbitration(uint8_t arbitration_, const char* reason_);
    void publishStatus(void) const;

    rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr _sub_cmdVelTeleop;
    rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr _sub_cmdVelAuto;
    rclcpp::Subscription<rover_msgs::msg::SafetyStatus>::SharedPtr _sub_safetyStatus;
    rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr _pub_cmdVel;
    rclcpp::Publisher<rover_msgs::msg::DrivetrainArbitration>::SharedPtr _pub_arbitrationStatus;
    rclcpp::Service<rover_msgs::srv::DriveTrainArbitration>::SharedPtr _srv_arbitrationControl;
    rclcpp::TimerBase::SharedPtr _timer_status;

    rover_msgs::msg::DrivetrainArbitration _arbitration;
    std::optional<rover_msgs::msg::SafetyStatus> _safetyStatus;

    bool _deadlineWarningActive = false;
};

Arbitration::Arbitration():
    Node("arbitration")
{
    _arbitration.arbitration = rover_msgs::msg::DrivetrainArbitration::TELEOP;

    rclcpp::QoS teleopQos(rclcpp::KeepLast(1));
    teleopQos.reliability(RMW_QOS_POLICY_RELIABILITY_RELIABLE);
    teleopQos.durability(RMW_QOS_POLICY_DURABILITY_VOLATILE);
    teleopQos.deadline(TELEOP_DEADLINE);
    teleopQos.liveliness(RMW_QOS_POLICY_LIVELINESS_AUTOMATIC);
    teleopQos.liveliness_lease_duration(TELEOP_LEASE_DURATION);

    // Teleop only publishes while L1 is held, so a missed deadline is normal once L1 is released
    rclcpp::SubscriptionOptions teleopSubOptions;
    teleopSubOptions.event_callbacks.deadline_callback = [this](rclcpp::QOSDeadlineRequestedInfo& info_)
    {
        if (info_.total_count_change > 0 && !_deadlineWarningActive)
        {
            _deadlineWarningActive = true;
            RCLCPP_DEBUG(this->get_logger(), "No teleop command for %ld ms", TELEOP_DEADLINE.count());
        }
    };

    _sub_cmdVelTeleop = this->create_subscription<geometry_msgs::msg::TwistStamped>(
        TOPIC_CMD_VEL_TELEOP,
        teleopQos,
        [this](const geometry_msgs::msg::TwistStamped& msg_)
        {
            this->CB_teleop(msg_);
        },
        teleopSubOptions);
    _sub_cmdVelAuto
        = this->create_subscription<geometry_msgs::msg::TwistStamped>(TOPIC_CMD_VEL_AUTO,
                                                                      rclcpp::QoS(rclcpp::KeepLast(1)),
                                                                      [this](const geometry_msgs::msg::TwistStamped& msg_)
                                                                      {
                                                                          this->CB_auto(msg_);
                                                                      });
    _sub_safetyStatus = this->create_subscription<rover_msgs::msg::SafetyStatus>(TOPIC_SAFETY_STATUS,
                                                                                 rclcpp::QoS(rclcpp::KeepLast(1)),
                                                                                 [this](const rover_msgs::msg::SafetyStatus& msg_)
                                                                                 {
                                                                                     this->CB_safetyStatus(msg_);
                                                                                 });

    _pub_cmdVel = this->create_publisher<geometry_msgs::msg::TwistStamped>(TOPIC_CMD_VEL_OUT, rclcpp::QoS(rclcpp::KeepLast(1)));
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
