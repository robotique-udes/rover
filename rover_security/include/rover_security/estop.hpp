#ifndef ROVER_SECURITY_ESTOP_HPP
#define ROVER_SECURITY_ESTOP_HPP

#include <rclcpp/rclcpp.hpp>
#include <rover_msgs/msg/estop_state.hpp>
#include <rover_msgs/srv/estop_set.hpp>

#include <chrono>
#include <set>
#include <string>

class Estop : public rclcpp::Node
{
    static constexpr const char* TOPIC_ESTOP_STATE = "/rover/security/estop_state";
    static constexpr const char* SERVICE_ESTOP_SET = "/rover/security/estop_set";
    static constexpr const char* SOURCE_STARTUP = "startup";
    static constexpr const char* SOURCE_UNKNOWN = "unknown";
    static constexpr std::chrono::milliseconds PUBLISH_PERIOD = std::chrono::milliseconds(100);

  public:
    Estop();

  private:
    void CB_setEstop(const rover_msgs::srv::EstopSet::Request::ConstSharedPtr& request_,
                     const rover_msgs::srv::EstopSet::Response::SharedPtr& response_);
    bool release(const std::string& source_, bool force_);
    void publishState(void) const;
    std::string describeState(void) const;

    std::set<std::string> _engagedBy;

    rclcpp::Publisher<rover_msgs::msg::EstopState>::SharedPtr _pub_state;
    rclcpp::Service<rover_msgs::srv::EstopSet>::SharedPtr _srv_set;
    rclcpp::TimerBase::SharedPtr _timer_publish;
};

#endif  // ROVER_SECURITY_ESTOP_HPP
