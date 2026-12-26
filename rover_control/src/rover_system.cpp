#include "rover_control/rover_system.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <map>

#include "pluginlib/class_list_macros.hpp"

namespace rover_control
{

    namespace
    {
        using rover_msgs::msg::PropulsionMotor;

        // Keep equal to TELEOP_DEADLINE and TELEOP_LEASE_DURATION in rover_drive_train/src/arbitration.cpp
        constexpr std::chrono::milliseconds COMMAND_DEADLINE{200};
        constexpr std::chrono::milliseconds COMMAND_LEASE_DURATION{300};
    }  // namespace

    hardware_interface::CallbackReturn RoverSystem::on_init(const hardware_interface::HardwareComponentInterfaceParams& params)
    {
        if (SystemInterface::on_init(params) != CallbackReturn::SUCCESS)
        {
            return CallbackReturn::ERROR;
        }

        auto param = [this](const std::string& key, const std::string& fallback)
        {
            auto it = info_.hardware_parameters.find(key);
            return it != info_.hardware_parameters.end() ? it->second : fallback;
        };

        try
        {
            wheel_radius_ = std::stod(param("wheel_radius", "0.05"));
            max_speed_ = std::stod(param("max_speed", "1.0"));
        }
        catch (const std::exception& e)
        {
            RCLCPP_FATAL(rclcpp::get_logger("RoverSystem"), "Bad numeric hardware parameter: %s", e.what());
            return CallbackReturn::ERROR;
        }
        if (wheel_radius_ <= 0.0 || max_speed_ <= 0.0)
        {
            RCLCPP_FATAL(rclcpp::get_logger("RoverSystem"), "wheel_radius and max_speed must be > 0");
            return CallbackReturn::ERROR;
        }
        command_topic_ = param("command_topic", command_topic_);

        // Joint name -> motor slot. Names can be overridden with hardware parameters.
        const std::map<std::string, int> name_to_motor = {
            {param("front_left_joint", "left_front_wheel_joint"), PropulsionMotor::MOTOR_FRONT_LEFT},
            {param("rear_left_joint", "left_rear_wheel_joint"), PropulsionMotor::MOTOR_REAR_LEFT},
            {param("front_right_joint", "right_front_wheel_joint"), PropulsionMotor::MOTOR_FRONT_RIGHT},
            {param("rear_right_joint", "right_rear_wheel_joint"), PropulsionMotor::MOTOR_REAR_RIGHT},
        };

        if (info_.joints.size() != 4)
        {
            RCLCPP_FATAL(rclcpp::get_logger("RoverSystem"), "Expected 4 wheel joints, got %zu", info_.joints.size());
            return CallbackReturn::ERROR;
        }

        motor_index_.clear();
        for (const auto& joint : info_.joints)
        {
            auto it = name_to_motor.find(joint.name);
            if (it == name_to_motor.end())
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
            motor_index_.push_back(it->second);
        }

        hw_commands_.assign(4, 0.0);
        hw_positions_.assign(4, 0.0);
        hw_velocities_.assign(4, 0.0);
        return CallbackReturn::SUCCESS;
    }

    std::vector<hardware_interface::StateInterface> RoverSystem::export_state_interfaces()
    {
        std::vector<hardware_interface::StateInterface> out;
        for (size_t i = 0; i < info_.joints.size(); ++i)
        {
            out.emplace_back(info_.joints[i].name, hardware_interface::HW_IF_POSITION, &hw_positions_[i]);
            out.emplace_back(info_.joints[i].name, hardware_interface::HW_IF_VELOCITY, &hw_velocities_[i]);
        }
        return out;
    }

    std::vector<hardware_interface::CommandInterface> RoverSystem::export_command_interfaces()
    {
        std::vector<hardware_interface::CommandInterface> out;
        for (size_t i = 0; i < info_.joints.size(); ++i)
        {
            out.emplace_back(info_.joints[i].name, hardware_interface::HW_IF_VELOCITY, &hw_commands_[i]);
        }
        return out;
    }

    hardware_interface::CallbackReturn RoverSystem::on_configure(const rclcpp_lifecycle::State&)
    {
        node_ = rclcpp::Node::make_shared("rover_hardware_interface");

        // Must offer at least what rover_drive_train/arbitration requests, otherwise it receives nothing.
        // Lets arbitration stop the motors if ros2_control crashes or freezes.
        rclcpp::QoS commandQos(rclcpp::KeepLast(1));
        commandQos.reliable();
        commandQos.durability_volatile();
        commandQos.deadline(COMMAND_DEADLINE);
        commandQos.liveliness(rclcpp::LivelinessPolicy::Automatic);
        commandQos.liveliness_lease_duration(COMMAND_LEASE_DURATION);
        pub_ = node_->create_publisher<PropulsionMotor>(command_topic_, commandQos);

        RCLCPP_INFO(node_->get_logger(), "Publishing wheel targets on %s", command_topic_.c_str());
        return CallbackReturn::SUCCESS;
    }

    hardware_interface::CallbackReturn RoverSystem::on_cleanup(const rclcpp_lifecycle::State&)
    {
        pub_.reset();
        node_.reset();
        return CallbackReturn::SUCCESS;
    }

    hardware_interface::CallbackReturn RoverSystem::on_activate(const rclcpp_lifecycle::State&)
    {
        std::fill(hw_commands_.begin(), hw_commands_.end(), 0.0);
        std::fill(hw_velocities_.begin(), hw_velocities_.end(), 0.0);
        return CallbackReturn::SUCCESS;
    }

    hardware_interface::CallbackReturn RoverSystem::on_deactivate(const rclcpp_lifecycle::State&)
    {
        std::fill(hw_commands_.begin(), hw_commands_.end(), 0.0);
        publishZero();
        return CallbackReturn::SUCCESS;
    }

    hardware_interface::return_type RoverSystem::read(const rclcpp::Time&, const rclcpp::Duration& period)
    {
        // TODO: replace with real feedback from the CAN node (wheel position/velocity in rad, rad/s).
        // Until then the state is a loopback of the command, so odometry is open-loop.
        const double dt = period.seconds();
        for (size_t i = 0; i < hw_commands_.size(); ++i)
        {
            hw_velocities_[i] = hw_commands_[i];
            hw_positions_[i] += hw_commands_[i] * dt;
        }
        return return_type::OK;
    }

    hardware_interface::return_type RoverSystem::write(const rclcpp::Time&, const rclcpp::Duration&)
    {
        if (!pub_)
        {
            return return_type::OK;
        }

        PropulsionMotor msg;
        for (size_t i = 0; i < hw_commands_.size(); ++i)
        {
            double cmd = hw_commands_[i];
            if (!std::isfinite(cmd))
            {
                cmd = 0.0;
            }
            const double normalized = cmd * wheel_radius_ / max_speed_;  // rad/s -> m/s -> -1..1
            msg.target_speed[motor_index_[i]] = static_cast<float>(std::clamp(normalized, -1.0, 1.0));
        }
        pub_->publish(msg);
        return return_type::OK;
    }

    void RoverSystem::publishZero()
    {
        if (!pub_)
        {
            return;
        }
        PropulsionMotor msg;
        for (auto& s : msg.target_speed)
        {
            s = 0.0f;
        }
        pub_->publish(msg);
    }

}  // namespace rover_control

PLUGINLIB_EXPORT_CLASS(rover_control::RoverSystem, hardware_interface::SystemInterface)