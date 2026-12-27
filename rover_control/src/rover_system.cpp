#include "rover_control/rover_system.hpp"

#include <algorithm>
#include <cmath>
#include <map>
#include <optional>

#include <pluginlib/class_list_macros.hpp>

namespace rover_control
{

    hardware_interface::CallbackReturn RoverSystem::on_init(const hardware_interface::HardwareComponentInterfaceParams& params_)
    {
        if (SystemInterface::on_init(params_) != CallbackReturn::SUCCESS)
        {
            return CallbackReturn::ERROR;
        }

        const rclcpp::Logger logger = rclcpp::get_logger("RoverSystem");

        auto param = [this](const std::string& key_) -> std::optional<std::string>
        {
            auto it = info_.hardware_parameters.find(key_);
            if (it == info_.hardware_parameters.end())
            {
                return std::nullopt;
            }
            return it->second;
        };

        for (const char* key :
             {"wheel_radius", "max_speed", "front_left_joint", "rear_left_joint", "front_right_joint", "rear_right_joint"})
        {
            if (!param(key))
            {
                RCLCPP_FATAL(logger, "Missing hardware parameter '%s'", key);
                return CallbackReturn::ERROR;
            }
        }

        try
        {
            _wheelRadiusM = std::stod(*param("wheel_radius"));
            _maxSpeedMps = std::stod(*param("max_speed"));
        }
        catch (const std::exception& e)
        {
            RCLCPP_FATAL(logger, "Bad numeric hardware parameter: %s", e.what());
            return CallbackReturn::ERROR;
        }
        if (_wheelRadiusM <= 0.0 || _maxSpeedMps <= 0.0)
        {
            RCLCPP_FATAL(logger, "wheel_radius and max_speed must be > 0");
            return CallbackReturn::ERROR;
        }
        _commandTopic = param("command_topic").value_or(_commandTopic);

        if (info_.joints.size() != WHEEL_COUNT)
        {
            RCLCPP_FATAL(logger, "Expected %zu wheel joints, got %zu", WHEEL_COUNT, info_.joints.size());
            return CallbackReturn::ERROR;
        }

        const std::map<std::string, int> nameToMotor = {
            {*param("front_left_joint"), rover_msgs::msg::PropulsionMotor::MOTOR_FRONT_LEFT},
            {*param("rear_left_joint"), rover_msgs::msg::PropulsionMotor::MOTOR_REAR_LEFT},
            {*param("front_right_joint"), rover_msgs::msg::PropulsionMotor::MOTOR_FRONT_RIGHT},
            {*param("rear_right_joint"), rover_msgs::msg::PropulsionMotor::MOTOR_REAR_RIGHT},
        };

        _motorIndex.clear();
        for (const auto& joint : info_.joints)
        {
            auto it = nameToMotor.find(joint.name);
            if (it == nameToMotor.end())
            {
                RCLCPP_FATAL(logger, "Unknown joint '%s'", joint.name.c_str());
                return CallbackReturn::ERROR;
            }
            if (joint.command_interfaces.size() != 1 || joint.command_interfaces[0].name != hardware_interface::HW_IF_VELOCITY)
            {
                RCLCPP_FATAL(logger, "Joint '%s' needs exactly one velocity command interface", joint.name.c_str());
                return CallbackReturn::ERROR;
            }
            _motorIndex.push_back(it->second);
        }

        _hwCommandsRadPerSec.assign(WHEEL_COUNT, 0.0);
        _hwPositionsRad.assign(WHEEL_COUNT, 0.0);
        _hwVelocitiesRadPerSec.assign(WHEEL_COUNT, 0.0);
        _sentVelocitiesRadPerSec.assign(WHEEL_COUNT, 0.0);
        return CallbackReturn::SUCCESS;
    }

    std::vector<hardware_interface::StateInterface> RoverSystem::export_state_interfaces()
    {
        std::vector<hardware_interface::StateInterface> out;
        for (size_t i = 0; i < info_.joints.size(); ++i)
        {
            out.emplace_back(info_.joints[i].name, hardware_interface::HW_IF_POSITION, &_hwPositionsRad[i]);
            out.emplace_back(info_.joints[i].name, hardware_interface::HW_IF_VELOCITY, &_hwVelocitiesRadPerSec[i]);
        }
        return out;
    }

    std::vector<hardware_interface::CommandInterface> RoverSystem::export_command_interfaces()
    {
        std::vector<hardware_interface::CommandInterface> out;
        for (size_t i = 0; i < info_.joints.size(); ++i)
        {
            out.emplace_back(info_.joints[i].name, hardware_interface::HW_IF_VELOCITY, &_hwCommandsRadPerSec[i]);
        }
        return out;
    }

    hardware_interface::CallbackReturn RoverSystem::on_configure(const rclcpp_lifecycle::State&)
    {
        _node = rclcpp::Node::make_shared("rover_hardware_interface");

        // Must match what arbitration requests, otherwise it receives nothing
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
        std::fill(_hwCommandsRadPerSec.begin(), _hwCommandsRadPerSec.end(), 0.0);
        std::fill(_hwVelocitiesRadPerSec.begin(), _hwVelocitiesRadPerSec.end(), 0.0);
        std::fill(_sentVelocitiesRadPerSec.begin(), _sentVelocitiesRadPerSec.end(), 0.0);
        return CallbackReturn::SUCCESS;
    }

    hardware_interface::CallbackReturn RoverSystem::on_deactivate(const rclcpp_lifecycle::State&)
    {
        std::fill(_hwCommandsRadPerSec.begin(), _hwCommandsRadPerSec.end(), 0.0);
        this->publishZero();
        return CallbackReturn::SUCCESS;
    }

    hardware_interface::return_type RoverSystem::read(const rclcpp::Time&, const rclcpp::Duration& period_)
    {
        // TODO: read the wheel positions and velocities from the CAN node, this loopback makes the odometry open-loop
        const double dtSec = period_.seconds();
        for (size_t i = 0; i < _sentVelocitiesRadPerSec.size(); ++i)
        {
            _hwVelocitiesRadPerSec[i] = _sentVelocitiesRadPerSec[i];
            _hwPositionsRad[i] += _sentVelocitiesRadPerSec[i] * dtSec;
        }
        return return_type::OK;
    }

    hardware_interface::return_type RoverSystem::write(const rclcpp::Time&, const rclcpp::Duration&)
    {
        if (!_pub_motorCmd)
        {
            std::fill(_sentVelocitiesRadPerSec.begin(), _sentVelocitiesRadPerSec.end(), 0.0);
            return return_type::OK;
        }

        if (!std::all_of(_hwCommandsRadPerSec.begin(),
                         _hwCommandsRadPerSec.end(),
                         [](double cmd_)
                         {
                             return std::isfinite(cmd_);
                         }))
        {
            this->publishZero();
            return return_type::OK;
        }

        std::vector<double> normalized(_hwCommandsRadPerSec.size());
        double fastest = 1.0;
        for (size_t i = 0; i < _hwCommandsRadPerSec.size(); ++i)
        {
            normalized[i] = _hwCommandsRadPerSec[i] * _wheelRadiusM / _maxSpeedMps;
            fastest = std::max(fastest, std::abs(normalized[i]));
        }

        // Scale every wheel by the same ratio to keep the turning radius
        rover_msgs::msg::PropulsionMotor msg;
        for (size_t i = 0; i < normalized.size(); ++i)
        {
            msg.target_speed[_motorIndex[i]] = static_cast<float>(normalized[i] / fastest);
            _sentVelocitiesRadPerSec[i] = _hwCommandsRadPerSec[i] / fastest;
        }
        _pub_motorCmd->publish(msg);
        return return_type::OK;
    }

    void RoverSystem::publishZero(void)
    {
        std::fill(_sentVelocitiesRadPerSec.begin(), _sentVelocitiesRadPerSec.end(), 0.0);
        if (_pub_motorCmd)
        {
            _pub_motorCmd->publish(rover_msgs::msg::PropulsionMotor());
        }
    }

}  // namespace rover_control

PLUGINLIB_EXPORT_CLASS(rover_control::RoverSystem, hardware_interface::SystemInterface)
