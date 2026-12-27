#include <rover_lib2/helpers/macros.hpp>
#include <rover_lib2/helpers/constants.hpp>

#include <rover_msgs/srv/drive_train_arbitration.hpp>
#include <rover_msgs/msg/drivetrain_arbitration.hpp>
#include <rover_msgs/msg/joy.hpp>
#include <rover_msgs/msg/joy_demux_status.hpp>
#include <rover_msgs/msg/propulsion_motor.hpp>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp/qos.hpp>
#include <rclcpp/subscription_options.hpp>

// Never publish a 0 from here: safety_gate would take it for the operator releasing the stick
class Arbitration : public rclcpp::Node
{
    static constexpr const char* TOPIC_CMD_WHEELS_AUTO = "/rover/drive_train/wheels_cmd_auto";
    static constexpr const char* TOPIC_CMD_WHEELS_TELEOP = "/rover/drive_train/wheels_cmd_telelop";
    static constexpr const char* TOPIC_CMD_WHEELS_OUT = "/rover/drive_train/wheels_cmd_request";
    static constexpr const char* SERVICE_ARBITRATION_CONTROL = "/rover/drive_train/demux_control";
    static constexpr const char* TOPIC_ARBITRATION_STATUS = "/rover/drive_train/demux_status";
    static constexpr std::chrono::milliseconds TELEOP_DEADLINE = std::chrono::milliseconds(200);
    static constexpr std::chrono::milliseconds TELEOP_LEASE_DURATION = std::chrono::milliseconds(300);

  public:
    Arbitration();

  private:
    void cbTimerSendStatus(void) const;
    void forwardCmd(const rover_msgs::msg::PropulsionMotor& msg_, uint8_t source_) const;
    void cbAbtr(const rover_msgs::srv::DriveTrainArbitration::Request::ConstSharedPtr& request_,
                const rover_msgs::srv::DriveTrainArbitration::Response::SharedPtr& response_);

    rclcpp::Subscription<rover_msgs::msg::PropulsionMotor>::SharedPtr _subMotorCmdTeleop;
    rclcpp::Subscription<rover_msgs::msg::PropulsionMotor>::SharedPtr _subMotorCmdAuto;

    rclcpp::Publisher<rover_msgs::msg::PropulsionMotor>::SharedPtr _pubCmd;

    rclcpp::Service<rover_msgs::srv::DriveTrainArbitration>::SharedPtr _srvControlDemux;
    rclcpp::Publisher<rover_msgs::msg::DrivetrainArbitration>::SharedPtr _pubArbitrationStatus;

    rover_msgs::msg::DrivetrainArbitration _arbitration;

    rclcpp::TimerBase::SharedPtr _timerSendStatus;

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

    rclcpp::SubscriptionOptions teleopSubOptions;
    teleopSubOptions.event_callbacks.deadline_callback = [this](rclcpp::QOSDeadlineRequestedInfo& info_)
    {
        if (info_.total_count_change > 0 && !_deadlineWarningActive)
        {
            _deadlineWarningActive = true;
            RCLCPP_WARN(this->get_logger(),
                        "Teleop deadline missed: total=%d change=%d",
                        info_.total_count,
                        info_.total_count_change);
        }
    };

    teleopSubOptions.event_callbacks.liveliness_callback = [this](rclcpp::QOSLivelinessChangedInfo& info_)
    {
        if (info_.not_alive_count_change > 0)
        {
            RCLCPP_WARN(this->get_logger(),
                        "Teleop liveliness lost: alive=%d not_alive=%d",
                        info_.alive_count,
                        info_.not_alive_count);
        }
    };

    _subMotorCmdTeleop = this->create_subscription<rover_msgs::msg::PropulsionMotor>(
        TOPIC_CMD_WHEELS_TELEOP,
        teleopQos,
        [this](const rover_msgs::msg::PropulsionMotor& msg_)
        {
            _deadlineWarningActive = false;
            this->forwardCmd(msg_, rover_msgs::msg::DrivetrainArbitration::TELEOP);
        },
        teleopSubOptions);
    _subMotorCmdAuto = this->create_subscription<rover_msgs::msg::PropulsionMotor>(
        TOPIC_CMD_WHEELS_AUTO,
        QOS_DEFAULT,
        [this](const rover_msgs::msg::PropulsionMotor& msg_)
        {
            this->forwardCmd(msg_, rover_msgs::msg::DrivetrainArbitration::AUTONOMUS);
        });

    _pubCmd = this->create_publisher<rover_msgs::msg::PropulsionMotor>(TOPIC_CMD_WHEELS_OUT, QOS_DEFAULT);
    _pubArbitrationStatus = this->create_publisher<rover_msgs::msg::DrivetrainArbitration>(TOPIC_ARBITRATION_STATUS, QOS_DEFAULT);

    _srvControlDemux = this->create_service<rover_msgs::srv::DriveTrainArbitration>(
        SERVICE_ARBITRATION_CONTROL,
        [this](const rover_msgs::srv::DriveTrainArbitration::Request::SharedPtr& request_,
               const rover_msgs::srv::DriveTrainArbitration::Response::SharedPtr& response_)
        {
            this->cbAbtr(request_, response_);
        });

    _timerSendStatus = this->create_wall_timer(std::chrono::milliseconds(1000),
                                               [this]()
                                               {
                                                   this->cbTimerSendStatus();
                                               });
}

void Arbitration::cbTimerSendStatus(void) const
{
    _pubArbitrationStatus->publish(_arbitration);
}

void Arbitration::forwardCmd(const rover_msgs::msg::PropulsionMotor& msg_, uint8_t source_) const
{
    if (_arbitration.arbitration == source_)
    {
        _pubCmd->publish(msg_);
    }
}

void Arbitration::cbAbtr(const rover_msgs::srv::DriveTrainArbitration::Request::ConstSharedPtr& request_,
                         const rover_msgs::srv::DriveTrainArbitration::Response::SharedPtr& response_)
{
    if (request_->target_arbitration.arbitration == rover_msgs::msg::DrivetrainArbitration::NONE
        || request_->target_arbitration.arbitration == rover_msgs::msg::DrivetrainArbitration::TELEOP)
    {
        _arbitration = request_->target_arbitration;
    }
    else
    {
        RCLCPP_ERROR(this->get_logger(),
                     "Can't see requested arbitration: %u, not implemented yet",
                     request_->target_arbitration.arbitration);
    }

    response_->current_arbitration = _arbitration;
}

int main(int argc, char* argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<Arbitration>());
    rclcpp::shutdown();

    return 0;
}
