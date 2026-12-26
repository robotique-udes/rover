#include "rover_control/rover_system.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <map>

#include <pluginlib/class_list_macros.hpp>

namespace rover_control
{

    namespace
    {
        // Keep equal to TELEOP_DEADLINE and TELEOP_LEASE_DURATION in rover_drive_train/src/arbitration.cpp
        constexpr std::chrono::milliseconds COMMAND_DEADLINE{200};
        constexpr std::chrono::milliseconds COMMAND_LEASE_DURATION{300};
    }  // namespace

    hardware_interface::CallbackReturn RoverSystem::on_init(const hardware_interface::HardwareComponentInterfaceParams& params_)
    {
        if (SystemInterface::on_init(params_) != CallbackReturn::SUCCESS)
        {
            return CallbackReturn::ERROR;
        }

        auto param = [this](const std::string& key_, const std::string& fallback_)
        {
            auto it = info_.hardware_parameters.find(key_);
            return it != info_.hardware_parameters.end() ? it->second : fallback_;
        };

        try
        {
            _wheelRadius = std::stod(param("wheel_radius", "0.05"));
            _maxSpeed = std::stod(param("max_speed", "1.0"));
        }
        catch (const std::exception& e)
        {
            RCLCPP_FATAL(rclcpp::get_logger("RoverSystem"), "Bad numeric hardware parameter: %s", e.what());
            return CallbackReturn::ERROR;
        }
        if (_wheelRadius <= 0.0 || _maxSpeed <= 0.0)
        {
            RCLCPP_FATAL(rclcpp::get_logger("RoverSystem"), "wheel_radius and max_speed must be > 0");
            return CallbackReturn::ERROR;
        }
        _commandTopic = param("command_topic", _commandTopic);

        // Joint name -> motor slot. Names can be overridden with hardware parameters.
        const std::map<std::string, int> nameToMotor = {
            {param("front_left_joint", "left_front_wheel_joint"), rover_msgs::msg::PropulsionMotor::MOTOR_FRONT_LEFT},
            {param("rear_left_joint", "left_rear_wheel_joint"), rover_msgs::msg::PropulsionMotor::MOTOR_REAR_LEFT},
            {param("front_right_joint", "right_front_wheel_joint"), rover_msgs::msg::PropulsionMotor::MOTOR_FRONT_RIGHT},
            {param("rear_right_joint", "right_rear_wheel_joint"), rover_msgs::msg::PropulsionMotor::MOTOR_REAR_RIGHT},
        };

        if (info_.joints.size() != 4)
        {
            RCLCPP_FATAL(rclcpp::get_logger("RoverSystem"), "Expected 4 wheel joints, got %zu", info_.joints.size());
            return CallbackReturn::ERROR;
        }

        _motorIndex.clear();
        for (const auto& joint : info_.joints)
        {
            auto it = nameToMotor.find(joint.name);
            if (it == nameToMotor.end())
            {
                RCLCPP_FATAL(rclcpp::get_logger("RoverSystem"), "Unknown joint '%s'", joint.name.c_str());
                return CallbackReturn::ERROR;
            }
            if (joint.command_interfaces.size() != 1 || joint.command_interfaces[0].name != hardware_interface::HW_IF_VELOCITY)
            {
                RCLCPP_FATAL(rclcpp::get_logger("RoverSystem"),
                             "Joint '%s' needs exactly one velocity command interface",
                             joint.name.c_str());
                return CallbackReturn::ERROR;
            }
            _motorIndex.push_back(it->second);
        }

        _hwCommands.assign(4, 0.0);
        _hwPositions.assign(4, 0.0);
        _hwVelocities.assign(4, 0.0);
        return CallbackReturn::SUCCESS;
    }

    std::vector<hardware_interface::StateInterface> RoverSystem::export_state_interfaces()
    {
        std::vector<hardware_interface::StateInterface> out;
        for (size_t i = 0; i < info_.joints.size(); ++i)
        {
            out.emplace_back(info_.joints[i].name, hardware_interface::HW_IF_POSITION, &_hwPositions[i]);
            out.emplace_back(info_.joints[i].name, hardware_interface::HW_IF_VELOCITY, &_hwVelocities[i]);
        }
        return out;
    }

    std::vector<hardware_interface::CommandInterface> RoverSystem::export_command_interfaces()
    {
        std::vector<hardware_interface::CommandInterface> out;
        for (size_t i = 0; i < info_.joints.size(); ++i)
        {
            out.emplace_back(info_.joints[i].name, hardware_interface::HW_IF_VELOCITY, &_hwCommands[i]);
        }
        return out;
    }

    hardware_interface::CallbackReturn RoverSystem::on_configure(const rclcpp_lifecycle::State&)
    {
        _node = rclcpp::Node::make_shared("rover_hardware_interface");

        // Must offer at least what rover_drive_train/arbitration requests, otherwise it receives nothing.
        // Lets arbitration stop the motors if ros2_control crashes or freezes.
        rclcpp::QoS commandQos(rclcpp::KeepLast(1));
        commandQos.reliable();
        commandQos.durability_volatile();
        commandQos.deadline(COMMAND_DEADLINE);
        commandQos.liveliness(rclcpp::LivelinessPolicy::Automatic);
        commandQos.liveliness_lease_duration(COMMAND_LEASE_DURATION);
        _pub_motorCmd = _node->create_publisher<rover_msgs::msg::PropulsionMotor>(_commandTopic, commandQos);

        RCLCPP_INFO(_node->get_logger(), "Publishing wheel targets on %s", _commandTopic.c_str());
        return CallbackReturn::SUCCESS;
    }

    hardware_interface::CallbackReturn RoverSystem::on_cleanup(const rclcpp_lifecycle::State&)
    {
        _pub_motorCmd.reset();
        _node.reset();
        return CallbackReturn::SUCCESS;
    }

    hardware_interface::CallbackReturn RoverSystem::on_activate(const rclcpp_lifecycle::State&)
    {
        std::fill(_hwCommands.begin(), _hwCommands.end(), 0.0);
        std::fill(_hwVelocities.begin(), _hwVelocities.end(), 0.0);
        return CallbackReturn::SUCCESS;
    }

    hardware_interface::CallbackReturn RoverSystem::on_deactivate(const rclcpp_lifecycle::State&)
    {
        std::fill(_hwCommands.begin(), _hwCommands.end(), 0.0);
        this->publishZero();
        return CallbackReturn::SUCCESS;
    }

    hardware_interface::return_type RoverSystem::read(const rclcpp::Time&, const rclcpp::Duration& period_)
    {
        // TODO: replace with real feedback from the CAN node (wheel position/velocity in rad, rad/s).
        // Until then the state is a loopback of the command, so odometry is open-loop.
        const double dt = period_.seconds();
        for (size_t i = 0; i < _hwCommands.size(); ++i)
        {
            _hwVelocities[i] = _hwCommands[i];
            _hwPositions[i] += _hwCommands[i] * dt;
        }
        return return_type::OK;
    }

    hardware_interface::return_type RoverSystem::write(const rclcpp::Time&, const rclcpp::Duration&)
    {
        if (!_pub_motorCmd)
        {
            return return_type::OK;
        }

        rover_msgs::msg::PropulsionMotor msg;
        for (size_t i = 0; i < _hwCommands.size(); ++i)
        {
            double cmd = _hwCommands[i];
            if (!std::isfinite(cmd))
            {
                cmd = 0.0;
            }
            const double normalized = cmd * _wheelRadius / _maxSpeed;  // rad/s -> m/s -> -1..1
            msg.target_speed[_motorIndex[i]] = static_cast<float>(std::clamp(normalized, -1.0, 1.0));
        }
        _pub_motorCmd->publish(msg);
        return return_type::OK;
    }

    void RoverSystem::publishZero()
    {
        if (!_pub_motorCmd)
        {
            return;
        }
        rover_msgs::msg::PropulsionMotor msg;
        for (auto& s : msg.target_speed)
        {
            s = 0.0f;
        }
        _pub_motorCmd->publish(msg);
    }

}  // namespace rover_control

PLUGINLIB_EXPORT_CLASS(rover_control::RoverSystem, hardware_interface::SystemInterface)
