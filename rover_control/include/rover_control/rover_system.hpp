#pragma once

#include <chrono>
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
        static constexpr size_t WHEEL_COUNT = 4UL;
        // Keep equal to TELEOP_DEADLINE and TELEOP_LEASE_DURATION in rover_drive_train/src/arbitration.cpp
        static constexpr std::chrono::milliseconds COMMAND_DEADLINE{200};
        static constexpr std::chrono::milliseconds COMMAND_LEASE_DURATION{300};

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
        void publishZero(void);

        double _wheelRadiusM = 0.0;
        double _maxSpeedMps = 0.0;  // Sent as a target_speed of 1.0
        // TODO: wheels_cmd_request once arbitration is before ros2_control
        std::string _commandTopic = "/rover/drive_train/wheels_cmd_telelop";

        // Indexed like info_.joints
        std::vector<double> _hwCommandsRadPerSec;
        std::vector<double> _hwPositionsRad;
        std::vector<double> _hwVelocitiesRadPerSec;
        std::vector<double> _sentVelocitiesRadPerSec;
        std::vector<int> _motorIndex;

        rclcpp::Node::SharedPtr _node;
        rclcpp::Publisher<rover_msgs::msg::PropulsionMotor>::SharedPtr _pub_motorCmd;
    };

}  // namespace rover_control
