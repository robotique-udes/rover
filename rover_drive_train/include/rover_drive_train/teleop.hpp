#ifndef ROVER_DRIVE_TRAIN_TELEOP_HPP
#define ROVER_DRIVE_TRAIN_TELEOP_HPP

#include <geometry_msgs/msg/twist_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rover_lib2/helpers/constants.hpp>
#include <rover_msgs/msg/joy.hpp>

#include <cstdint>
#include <utility>

// Publishes a velocity only while L1 (deadman) is held, and one stop when it is released: arbitration gives the rover
// to teleop as soon as a command arrives.
// Driving modes, kept until another one is chosen:
//   square: pure tank (default), left stick = left wheels, right stick = right wheels
//   cross:  virtual car, left stick only, forward = speed, side = turning radius, never turns in place
//   circle: virtual tank, left stick forward = speed, right stick side = rotation, can turn in place
// R1 (normal) and R1 + R2 (turbo) raise the speed, crawler otherwise.
class Teleop : public rclcpp::Node
{
    static constexpr float CAR_CONTROL_MAP_FACTOR = 1.0f - Constants::DriveTrain::SMALLEST_RADIUS;
    static constexpr float CAR_MODE_TURN_DEADZONE = 0.50F / 2.0F;  // 50% total, 50%/2 right + 50%/2 left

    enum class eDriveMode : uint8_t
    {
        PURE_TANK,
        VIRTUAL_CAR,
        VIRTUAL_TANK,
    };

    struct sSides
    {
        float left;
        float right;
    };

  public:
    Teleop();

  private:
    static bool isPressed(const rover_msgs::msg::Joy& msg_, Constants::Keybinds::eJoyInput input_)
    {
        return msg_.joy_data[std::to_underlying(input_)] == 1.0f;
    }

    static float axis(const rover_msgs::msg::Joy& msg_, Constants::Keybinds::eJoyInput input_)
    {
        return msg_.joy_data[std::to_underlying(input_)];
    }

    void CB_joy(const rover_msgs::msg::Joy& msg_);
    void updateMode(const rover_msgs::msg::Joy& msg_);
    static float speedFactor(const rover_msgs::msg::Joy& msg_);
    static sSides pureTank(const rover_msgs::msg::Joy& msg_);
    static sSides virtualCar(const rover_msgs::msg::Joy& msg_);
    static sSides virtualTank(const rover_msgs::msg::Joy& msg_);
    void publishSides(sSides sides_) const;

    rclcpp::Subscription<rover_msgs::msg::Joy>::SharedPtr _sub_joy_formated;
    rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr _pub_cmdVel;

    double _maxSpeedMps = 0.0;
    double _wheelSeparationM = 0.0;
    bool _deadmanHeld = false;
    eDriveMode _mode = eDriveMode::PURE_TANK;
};

#endif  // ROVER_DRIVE_TRAIN_TELEOP_HPP
