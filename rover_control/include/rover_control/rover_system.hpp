#pragma once

#include <array>
#include <string>
#include <vector>

#include <hardware_interface/handle.hpp>
#include <hardware_interface/hardware_info.hpp>
#include <hardware_interface/system_interface.hpp>
#include <hardware_interface/types/hardware_interface_return_values.hpp>
#include <hardware_interface/types/hardware_component_interface_params.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/state.hpp>
#include <rover_msgs/msg/propulsion_motor.hpp>

namespace rover_control
{

    class RoverSystem : public hardware_interface::SystemInterface
    {
      public:
        using CallbackReturn = hardware_interface::CallbackReturn;
        using return_type = hardware_interface::return_type;

        CallbackReturn on_init(const hardware_interface::HardwareComponentInterfaceParams& params_) override;
        std::vector<hardware_interface::StateInterface> export_state_interfaces() override;
        std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

        CallbackReturn on_configure(const rclcpp_lifecycle::State& previousState_) override;
        CallbackReturn on_cleanup(const rclcpp_lifecycle::State& previousState_) override;
        CallbackReturn on_activate(const rclcpp_lifecycle::State& previousState_) override;
        CallbackReturn on_deactivate(const rclcpp_lifecycle::State& previousState_) override;

        return_type read(const rclcpp::Time& time_, const rclcpp::Duration& period_) override;
        return_type write(const rclcpp::Time& time_, const rclcpp::Duration& period_) override;

      private:
        void publishZero();

        // Hardware parameters (set in the <ros2_control><hardware> block)
        double _wheelRadius{0.05};  // m
        double _maxSpeed{1.0};      // m/s that corresponds to a normalized target of 1.0
        std::string _commandTopic{"/rover/drive_train/wheels_cmd_telelop"};

        // Per joint (same order as info_.joints)
        std::vector<double> _hwCommands;    // rad/s
        std::vector<double> _hwPositions;   // rad
        std::vector<double> _hwVelocities;  // rad/s
        std::vector<int> _motorIndex;       // index into PropulsionMotor::target_speed

        rclcpp::Node::SharedPtr _node;
        rclcpp::Publisher<rover_msgs::msg::PropulsionMotor>::SharedPtr _pub_motorCmd;
    };

}  // namespace rover_control
