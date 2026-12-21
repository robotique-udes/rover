#include <rclcpp/rclcpp.hpp>
#include <rover_msgs/msg/camera_control.hpp>
#include <rover_msgs/msg/camera_control_list.hpp>

class CameraTestPub : public rclcpp::Node
{
    static constexpr size_t SIMULATED_CAM_ID = 3;
    static constexpr const char* TOPIC_PTZ_STATUS = "/rover/camera/PTZ_status";
    static constexpr const char* TOPIC_PTZ_CMD = "/rover/camera/PTZ_cmd/manager";

  public:
    CameraTestPub():
        Node("camera_test_pub")
    {
        _publisher = this->create_publisher<rover_msgs::msg::CameraControl>(TOPIC_PTZ_STATUS, 1);
        _subscriber = this->create_subscription<rover_msgs::msg::CameraControlList>(
            TOPIC_PTZ_CMD,
            1,
            [this](const rover_msgs::msg::CameraControlList& PTZcmd_)
            {
                this->CB_receivePTZcmd(PTZcmd_);
            });
    }

  private:
    void CB_receivePTZcmd(const rover_msgs::msg::CameraControlList& PTZcmd_)
    {
        for (const rover_msgs::msg::CameraControl& cameraControl : PTZcmd_.controls)
        {
            size_t id = cameraControl.id_cam;
            if (id != SIMULATED_CAM_ID)
            {
                return;
            }

            float targetYaw = cameraControl.yaw;

            if (targetYaw < currentYaw)
            {
                if (currentYaw - targetYaw < 0.15F)
                {
                    currentYaw -= 0.05F;
                }
                else
                {
                    currentYaw -= 0.1F;
                }
            }
            else if (targetYaw > currentYaw)
            {
                if (targetYaw - currentYaw < 0.15F)
                {
                    currentYaw += 0.05F;
                }
                else
                {
                    currentYaw += 0.1F;
                }
            }

            rover_msgs::msg::CameraControl statusMsg;
            statusMsg.id_cam = id;
            statusMsg.yaw = currentYaw;
            _publisher->publish(statusMsg);
        }
    }

    rclcpp::Publisher<rover_msgs::msg::CameraControl>::SharedPtr _publisher;
    rclcpp::Subscription<rover_msgs::msg::CameraControlList>::SharedPtr _subscriber;

    float currentYaw = 0;
};

int main(int argc, char* argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<CameraTestPub>());
    rclcpp::shutdown();
    return 0;
}
