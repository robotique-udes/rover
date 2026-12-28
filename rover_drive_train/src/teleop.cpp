#include <geometry_msgs/msg/twist_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/qos.hpp>
#include <rover_msgs/msg/joy.hpp>
#include <rover_lib2/helpers/constants.hpp>
#include <rover_lib2/helpers/macros.hpp>

// Publishes a velocity only while L1 (deadman) is held, and one stop when it is released: arbitration gives the rover
// to teleop as soon as a command arrives
class Teleop : public rclcpp::Node
{
    static constexpr const char* TOPIC_JOY = "/base/joy/drive_train";
    static constexpr const char* TOPIC_CMD_VEL = "/rover/drive_train/cmd_vel_teleop";
    static constexpr float CAR_CONTROL_MAP_FACTOR = 1.0f - Constants::DriveTrain::SMALLEST_RADIUS;
    static constexpr float CAR_MODE_INPUT_BYPASS_THREASHOLD = 0.05F;
    static constexpr float CAR_MODE_TURN_DEADZONE = 0.50F / 2.0F;  // 50% total, 50%/2 right + 50%/2 left
    static constexpr std::chrono::milliseconds TELEOP_DEADLINE = std::chrono::milliseconds(200);
    static constexpr std::chrono::milliseconds TELEOP_LEASE_DURATION = std::chrono::milliseconds(300);

  public:
    Teleop();

  private:
    bool floatToBool(float variable_) const
    {
        return variable_ == 1.0f;
    }

    void CB_joy(const rover_msgs::msg::Joy& msg_);
    void publishSides(float left_, float right_) const;

    rclcpp::Subscription<rover_msgs::msg::Joy>::SharedPtr _sub_joy_formated;
    rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr _pub_cmdVel;

    double _maxSpeedMps = 0.0;
    double _wheelSeparationM = 0.0;
    bool _deadmanHeld = false;
};

Teleop::Teleop():
    Node("teleop")
{
    // Keep equal to max_speed in rover_description drive_train.ros2_control.xacro and to wheel_separation in
    // rover_control Controllers.yaml, diff_drive_controller turns the velocity back into wheel speeds with them
    _maxSpeedMps = this->declare_parameter<double>("max_speed", 1.0);
    _wheelSeparationM = this->declare_parameter<double>("wheel_separation", 0.67);

    _sub_joy_formated = this->create_subscription<rover_msgs::msg::Joy>(TOPIC_JOY,
                                                                        QOS_DEFAULT,
                                                                        [this](const rover_msgs::msg::Joy& msg_)
                                                                        {
                                                                            this->CB_joy(msg_);
                                                                        });

    rclcpp::QoS teleopQos(rclcpp::KeepLast(1));
    teleopQos.reliability(RMW_QOS_POLICY_RELIABILITY_RELIABLE);
    teleopQos.durability(RMW_QOS_POLICY_DURABILITY_VOLATILE);
    teleopQos.deadline(TELEOP_DEADLINE);
    teleopQos.liveliness(RMW_QOS_POLICY_LIVELINESS_AUTOMATIC);
    teleopQos.liveliness_lease_duration(TELEOP_LEASE_DURATION);
    _pub_cmdVel = this->create_publisher<geometry_msgs::msg::TwistStamped>(TOPIC_CMD_VEL, teleopQos);
}

void Teleop::CB_joy(const rover_msgs::msg::Joy& msg_)
{
    float deadmanSwitch = msg_.joy_data[std::to_underlying(Constants::Keybinds::DriveTrain::DEADMAN_SWITCH)];
    float linearInput = msg_.joy_data[std::to_underlying(Constants::Keybinds::DriveTrain::LINEAR_INPUT)];
    float angularInput = msg_.joy_data[std::to_underlying(Constants::Keybinds::DriveTrain::ANGULAR_INPUT)];
    float modeTankAngularInput = msg_.joy_data[std::to_underlying(Constants::Keybinds::DriveTrain::MODE_TANK_ANGULAR_INPUT)];
    float modeNormalEnable = msg_.joy_data[std::to_underlying(Constants::Keybinds::DriveTrain::MODE_NORMAL_ENABLE)];
    float modeTurboEnable = msg_.joy_data[std::to_underlying(Constants::Keybinds::DriveTrain::MODE_TURBO_ENABLE)];

    if (!this->floatToBool(deadmanSwitch))
    {
        if (_deadmanHeld)
        {
            this->publishSides(0.0F, 0.0F);
        }
        _deadmanHeld = false;
        return;
    }
    _deadmanHeld = true;

    float speedFactor = Constants::DriveTrain::SPEED_FACTOR_CRAWLER;

    if (modeTurboEnable > 0.5f && this->floatToBool(modeNormalEnable))
    {
        speedFactor = Constants::DriveTrain::SPEED_FACTOR_TURBO;
    }
    else if (this->floatToBool(modeNormalEnable))
    {
        speedFactor = Constants::DriveTrain::SPEED_FACTOR_NORMAL;
    }

    float speedLeftMotor = linearInput * speedFactor;
    float speedRightMotor = linearInput * speedFactor;

    if (!IN_ERROR(modeTankAngularInput, CAR_MODE_INPUT_BYPASS_THREASHOLD, 0.0F))
    {
        speedLeftMotor += -1.0f * modeTankAngularInput * speedFactor;
        speedRightMotor -= -1.0f * modeTankAngularInput * speedFactor;
    }
    else if (!IN_ERROR(angularInput, CAR_MODE_TURN_DEADZONE, 0.0F))
    {
        float adjustedFactor = 0.0F;

        if (angularInput > 0.0f)
        {
            angularInput = MAP(angularInput, CAR_MODE_TURN_DEADZONE, 1.0F, 0.0F, 1.0F);
            adjustedFactor = 1.0f - angularInput * CAR_CONTROL_MAP_FACTOR;
            speedLeftMotor *= adjustedFactor < 0.01f ? 0.01f : adjustedFactor;
        }
        else
        {
            angularInput = MAP(angularInput, -1.0F, -CAR_MODE_TURN_DEADZONE, -1.0F, 0.0F);
            adjustedFactor = 1.0f + angularInput * CAR_CONTROL_MAP_FACTOR;
            speedRightMotor *= adjustedFactor < 0.01f ? 0.01f : adjustedFactor;
        }
    }

    this->publishSides(speedLeftMotor, speedRightMotor);
}

// left_ and right_ are fractions of max_speed, turned into the body velocity that gives them back in diff_drive_controller
void Teleop::publishSides(float left_, float right_) const
{
    geometry_msgs::msg::TwistStamped msg;
    msg.header.stamp = this->now();
    msg.twist.linear.x = (left_ + right_) / 2.0 * _maxSpeedMps;
    msg.twist.angular.z = (right_ - left_) * _maxSpeedMps / _wheelSeparationM;
    _pub_cmdVel->publish(msg);
}

int main(int argc, char* argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<Teleop>());
    rclcpp::shutdown();

    return 0;
}
