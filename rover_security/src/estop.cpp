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

Estop::Estop():
    Node("estop")
{
    if (this->declare_parameter<bool>("engaged_at_startup", true))
    {
        _engagedBy.insert(SOURCE_STARTUP);
    }

    _pub_state = this->create_publisher<rover_msgs::msg::EstopState>(TOPIC_ESTOP_STATE, rclcpp::QoS(rclcpp::KeepLast(1)));
    _srv_set
        = this->create_service<rover_msgs::srv::EstopSet>(SERVICE_ESTOP_SET,
                                                          [this](const rover_msgs::srv::EstopSet::Request::SharedPtr& request_,
                                                                 const rover_msgs::srv::EstopSet::Response::SharedPtr& response_)
                                                          {
                                                              this->CB_setEstop(request_, response_);
                                                          });
    _timer_publish = this->create_wall_timer(PUBLISH_PERIOD,
                                             [this]()
                                             {
                                                 this->publishState();
                                             });

    RCLCPP_INFO(this->get_logger(), "%s", this->describeState().c_str());
}

void Estop::CB_setEstop(const rover_msgs::srv::EstopSet::Request::ConstSharedPtr& request_,
                        const rover_msgs::srv::EstopSet::Response::SharedPtr& response_)
{
    const std::string source = request_->source.empty() ? SOURCE_UNKNOWN : request_->source;

    if (request_->engaged)
    {
        _engagedBy.insert(source);
        response_->success = true;
    }
    else
    {
        response_->success = this->release(source, request_->force);
    }
    this->publishState();

    response_->message = this->describeState();
    RCLCPP_WARN(this->get_logger(),
                "%s from \"%s\"%s. %s",
                request_->engaged ? "Stop" : (request_->force ? "Forced release" : "Release"),
                source.c_str(),
                response_->success ? "" : " refused, it has no stop to release",
                response_->message.c_str());
}

bool Estop::release(const std::string& source_, bool force_)
{
    if (force_)
    {
        _engagedBy.clear();
        return true;
    }

    const bool wasReleased = _engagedBy.empty();
    const size_t nbReleased = _engagedBy.erase(source_) + _engagedBy.erase(SOURCE_STARTUP);
    return wasReleased || nbReleased > 0;
}

void Estop::publishState(void) const
{
    rover_msgs::msg::EstopState msg;
    msg.engaged_by.assign(_engagedBy.begin(), _engagedBy.end());
    _pub_state->publish(msg);
}

std::string Estop::describeState(void) const
{
    if (_engagedBy.empty())
    {
        return "E-stop released";
    }

    std::string sources;
    for (const std::string& source : _engagedBy)
    {
        sources += (sources.empty() ? "" : ", ") + source;
    }
    return "Stopped by: " + sources;
}

int main(int argc, char* argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<Estop>());
    rclcpp::shutdown();

    return 0;
}
