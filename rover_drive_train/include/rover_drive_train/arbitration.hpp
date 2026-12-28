#ifndef ROVER_DRIVE_TRAIN_ARBITRATION_HPP
#define ROVER_DRIVE_TRAIN_ARBITRATION_HPP

#include <geometry_msgs/msg/twist_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rover_msgs/msg/drivetrain_arbitration.hpp>
#include <rover_msgs/msg/safety_status.hpp>
#include <rover_msgs/srv/drive_train_arbitration.hpp>

#include <chrono>
#include <cstdint>
#include <optional>

// Chooses who drives: teleop (L1 held), autonomous (Nav2) or nobody, and forwards its velocity to diff_drive_controller.
// Not a safety node: safety_gate stops the wheels and decides when they may move again. The safety status is only
// used to keep the mode right: auton ends on any stop, unless the rover runs standalone, and can't start while stopped.
class Arbitration : public rclcpp::Node
{
    static constexpr const char* SERVICE_ARBITRATION_CONTROL = "/rover/drive_train/demux_control";
    static constexpr const char* TOPIC_ARBITRATION_STATUS = "/rover/drive_train/demux_status";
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

#endif  // ROVER_DRIVE_TRAIN_ARBITRATION_HPP
