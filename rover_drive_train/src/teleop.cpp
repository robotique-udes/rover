#include <geometry_msgs/msg/twist_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/qos.hpp>
#include <rover_msgs/msg/joy.hpp>
#include <rover_lib2/helpers/constants.hpp>
#include <rover_lib2/helpers/macros.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>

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

Teleop::Teleop():
    Node("teleop")
{
    // Keep equal to max_speed in rover_description drive_train.ros2_control.xacro and to wheel_separation in
    // rover_control Controllers.yaml, diff_drive_controller turns the velocity back into wheel speeds with them
    _maxSpeedMps = this->declare_parameter<double>("max_speed", 1.0);
    _wheelSeparationM = this->declare_parameter<double>("wheel_separation", 0.67);

    _sub_joy_formated = this->create_subscription<rover_msgs::msg::Joy>(Constants::Topics::DriveTrain::JOY,
                                                                        QOS_DEFAULT,
                                                                        [this](const rover_msgs::msg::Joy& msg_)
                                                                        {
                                                                            this->CB_joy(msg_);
                                                                        });

    _pub_cmdVel = this->create_publisher<geometry_msgs::msg::TwistStamped>(Constants::Topics::DriveTrain::CMD_VEL_TELEOP,
                                                                           Constants::Qos::command());

    RCLCPP_INFO(this->get_logger(), "Drive mode: pure tank (square), virtual car (cross), virtual tank (circle)");
}

void Teleop::CB_joy(const rover_msgs::msg::Joy& msg_)
{
    this->updateMode(msg_);

    if (!isPressed(msg_, Constants::Keybinds::DriveTrain::DEADMAN_SWITCH))
    {
        if (_deadmanHeld)
        {
            this->publishSides({0.0F, 0.0F});
        }
        _deadmanHeld = false;
        return;
    }
    _deadmanHeld = true;

    switch (_mode)
    {
        case eDriveMode::PURE_TANK:
            this->publishSides(pureTank(msg_));
            break;
        case eDriveMode::VIRTUAL_CAR:
            this->publishSides(virtualCar(msg_));
            break;
        case eDriveMode::VIRTUAL_TANK:
            this->publishSides(virtualTank(msg_));
            break;
    }
}

void Teleop::updateMode(const rover_msgs::msg::Joy& msg_)
{
    eDriveMode mode = _mode;
    const char* name = nullptr;

    if (isPressed(msg_, Constants::Keybinds::DriveTrain::DRIVE_MODE_PURE_TANK))
    {
        mode = eDriveMode::PURE_TANK;
        name = "pure tank";
    }
    else if (isPressed(msg_, Constants::Keybinds::DriveTrain::DRIVE_MODE_VIRTUAL_CAR))
    {
        mode = eDriveMode::VIRTUAL_CAR;
        name = "virtual car";
    }
    else if (isPressed(msg_, Constants::Keybinds::DriveTrain::DRIVE_MODE_VIRTUAL_TANK))
    {
        mode = eDriveMode::VIRTUAL_TANK;
        name = "virtual tank";
    }

    if (mode != _mode)
    {
        _mode = mode;
        RCLCPP_INFO(this->get_logger(), "Drive mode: %s", name);
    }
}

float Teleop::speedFactor(const rover_msgs::msg::Joy& msg_)
{
    if (!isPressed(msg_, Constants::Keybinds::DriveTrain::MODE_NORMAL_ENABLE))
    {
        return Constants::DriveTrain::SPEED_FACTOR_CRAWLER;
    }
    if (axis(msg_, Constants::Keybinds::DriveTrain::MODE_TURBO_ENABLE) > 0.5f)
    {
        return Constants::DriveTrain::SPEED_FACTOR_TURBO;
    }
    return Constants::DriveTrain::SPEED_FACTOR_NORMAL;
}

Teleop::sSides Teleop::pureTank(const rover_msgs::msg::Joy& msg_)
{
    const float factor = speedFactor(msg_);
    return {axis(msg_, Constants::Keybinds::DriveTrain::LINEAR_INPUT) * factor,
            axis(msg_, Constants::Keybinds::DriveTrain::TANK_RIGHT_INPUT) * factor};
}

// The inner wheels slow down to SMALLEST_RADIUS of the outer ones at most, so the rover never turns in place
Teleop::sSides Teleop::virtualCar(const rover_msgs::msg::Joy& msg_)
{
    const float speed = axis(msg_, Constants::Keybinds::DriveTrain::LINEAR_INPUT) * speedFactor(msg_);
    float turn = axis(msg_, Constants::Keybinds::DriveTrain::ANGULAR_INPUT);
    sSides sides = {speed, speed};

    if (IN_ERROR(turn, CAR_MODE_TURN_DEADZONE, 0.0F))
    {
        return sides;
    }

    if (turn > 0.0f)
    {
        turn = MAP(turn, CAR_MODE_TURN_DEADZONE, 1.0F, 0.0F, 1.0F);
        sides.left *= std::max(1.0f - turn * CAR_CONTROL_MAP_FACTOR, 0.01f);
    }
    else
    {
        turn = MAP(turn, -1.0F, -CAR_MODE_TURN_DEADZONE, -1.0F, 0.0F);
        sides.right *= std::max(1.0f + turn * CAR_CONTROL_MAP_FACTOR, 0.01f);
    }
    return sides;
}

Teleop::sSides Teleop::virtualTank(const rover_msgs::msg::Joy& msg_)
{
    const float factor = speedFactor(msg_);
    const float speed = axis(msg_, Constants::Keybinds::DriveTrain::LINEAR_INPUT) * factor;
    const float rotation = axis(msg_, Constants::Keybinds::DriveTrain::MODE_TANK_ANGULAR_INPUT) * factor;  // left > 0
    return {speed - rotation, speed + rotation};
}

// sides_ are fractions of max_speed, turned into the body velocity that gives them back in diff_drive_controller.
// Both sides are scaled down together past max_speed to keep the turning radius.
void Teleop::publishSides(sSides sides_) const
{
    const float fastest = std::max({1.0f, std::abs(sides_.left), std::abs(sides_.right)});
    sides_.left /= fastest;
    sides_.right /= fastest;

    geometry_msgs::msg::TwistStamped msg;
    msg.header.stamp = this->now();
    msg.twist.linear.x = (sides_.left + sides_.right) / 2.0 * _maxSpeedMps;
    msg.twist.angular.z = (sides_.right - sides_.left) * _maxSpeedMps / _wheelSeparationM;
    _pub_cmdVel->publish(msg);
}

int main(int argc, char* argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<Teleop>());
    rclcpp::shutdown();

    return 0;
}
