#include "node_process.hpp"
#include "rtsp_test_server.hpp"

#include <gtest/gtest.h>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rover_msgs/msg/camera_control.hpp>
#include <rover_msgs/srv/panorama.hpp>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <numbers>

/**
 * @brief Images seen by a camera that pans in front of a scene drawn on a cylinder
 */
class PanningCamera
{
  public:
    static constexpr float MIDDLE_YAW = std::numbers::pi_v<float>;

    PanningCamera(void):
        _scene(SCENE_HEIGHT, SCENE_WIDTH, CV_8UC3, cv::Scalar::all(0)),
        _mapX(IMAGE_SIZE, CV_32F),
        _mapY(IMAGE_SIZE, CV_32F)
    {
        cv::RNG random(1);  // Same scene every time
        for (int i = 0; i < 8000; ++i)
        {
            const cv::Scalar color(random.uniform(0, 255), random.uniform(0, 255), random.uniform(0, 255));
            const cv::Point corner(random.uniform(0, SCENE_WIDTH), random.uniform(0, SCENE_HEIGHT));
            const cv::Size size(random.uniform(5, 60), random.uniform(5, 60));
            cv::rectangle(_scene, cv::Rect(corner, size), color, cv::FILLED);
        }

        for (int y = 0; y < IMAGE_SIZE.height; ++y)
        {
            for (int x = 0; x < IMAGE_SIZE.width; ++x)
            {
                const float offsetX = static_cast<float>(x) - static_cast<float>(IMAGE_SIZE.width) / 2.0F;
                const float offsetY = static_cast<float>(y) - static_cast<float>(IMAGE_SIZE.height) / 2.0F;
                _mapX.at<float>(y, x) = std::atan2(offsetX, FOCAL_LENGTH) * FOCAL_LENGTH + static_cast<float>(VIEW_WIDTH) / 2.0F;
                _mapY.at<float>(y, x)
                    = offsetY * FOCAL_LENGTH / std::hypot(offsetX, FOCAL_LENGTH) + static_cast<float>(SCENE_HEIGHT) / 2.0F;
            }
        }
    }

    cv::Mat getImage(float yaw_) const
    {
        const int offset = static_cast<int>(std::lround((yaw_ - MIDDLE_YAW) * FOCAL_LENGTH));
        const int left = std::clamp((SCENE_WIDTH - VIEW_WIDTH) / 2 + offset, 0, SCENE_WIDTH - VIEW_WIDTH);
        cv::Mat image;
        cv::remap(_scene.colRange(left, left + VIEW_WIDTH), image, _mapX, _mapY, cv::INTER_LINEAR);
        return image;
    }

    static cv::Size getSize(void)
    {
        return IMAGE_SIZE;
    }

  private:
    static inline const cv::Size IMAGE_SIZE{1280, 720};
    static constexpr float FOCAL_LENGTH = 1108.0F;  // px, field of view of 60 deg
    static constexpr int SCENE_WIDTH = 8000;
    static constexpr int SCENE_HEIGHT = 1000;
    static constexpr int VIEW_WIDTH = 1400;

    cv::Mat _scene;
    cv::Mat _mapX;
    cv::Mat _mapY;
};

class PanoramaTest : public ::testing::Test
{
  protected:
    static constexpr uint8_t CAMERA_ID = rover_msgs::msg::CameraControl::ID_CAM_ANTENNA;  // See stubs/camera_ids.cpp
    static constexpr float SERVO_SPEED = 0.76F;                                           // rad/s
    static constexpr std::chrono::milliseconds SERVO_PERIOD{10};

    PanoramaTest(void)
    {
        _sub_ptzCmd
            = _node->create_subscription<rover_msgs::msg::CameraControl>("/rover/camera/PTZ_cmd/panorama",
                                                                         5,
                                                                         [this](const rover_msgs::msg::CameraControl& msg_)
                                                                         {
                                                                             if (msg_.id_cam == CAMERA_ID)
                                                                             {
                                                                                 _goalYaw = msg_.yaw;
                                                                             }
                                                                         });
        _pub_ptzStatus = _node->create_publisher<rover_msgs::msg::CameraControl>("/rover/camera/PTZ_status", 5);
        _timer_servo = _node->create_wall_timer(SERVO_PERIOD,
                                                [this](void)
                                                {
                                                    this->moveServo();
                                                });
        _timer_ptzStatus = _node->create_wall_timer(std::chrono::milliseconds(200),
                                                    [this](void)
                                                    {
                                                        rover_msgs::msg::CameraControl msg;
                                                        msg.id_cam = CAMERA_ID;
                                                        msg.yaw = _yaw.load();
                                                        _pub_ptzStatus->publish(msg);
                                                    });
    }

    void moveServo(void)
    {
        const float maxStep = SERVO_SPEED * std::chrono::duration<float>(SERVO_PERIOD).count();
        const float yaw = _yaw.load() + std::clamp(_goalYaw - _yaw.load(), -maxStep, maxStep);
        _yaw.store(yaw);
        _minYaw = std::min(_minYaw, yaw);
        _maxYaw = std::max(_maxYaw, yaw);
    }

    PanningCamera _camera;
    std::atomic<float> _yaw{PanningCamera::MIDDLE_YAW};
    float _goalYaw = PanningCamera::MIDDLE_YAW;
    float _minYaw = PanningCamera::MIDDLE_YAW;
    float _maxYaw = PanningCamera::MIDDLE_YAW;

    RtspTestServer _cameras;
    NodeProcess _panorama{PANORAMA_EXECUTABLE};
    rclcpp::Node::SharedPtr _node = std::make_shared<rclcpp::Node>("test_panorama");
    rclcpp::Subscription<rover_msgs::msg::CameraControl>::SharedPtr _sub_ptzCmd;
    rclcpp::Publisher<rover_msgs::msg::CameraControl>::SharedPtr _pub_ptzStatus;
    rclcpp::TimerBase::SharedPtr _timer_servo;
    rclcpp::TimerBase::SharedPtr _timer_ptzStatus;
};

// Two in a row: the second one must work when the folder already exists
TEST_F(PanoramaTest, savesTwoPanoramasInARow)
{
    constexpr std::chrono::milliseconds SWEEP_DURATION{5'000};
    constexpr std::chrono::seconds RESPONSE_TIMEOUT{60};  // Stitching can be slow in CI
    constexpr float MIN_SWEEP = 1.0F;                     // rad, 5 s at 15 deg/s is 1.3 rad

    const std::string url = _cameras.addImageStream("/panning",
                                                    PanningCamera::getSize(),
                                                    25,
                                                    [this](void)
                                                    {
                                                        return _camera.getImage(_yaw.load());
                                                    });
    auto client = _node->create_client<rover_msgs::srv::Panorama>("/rover/video/panorama");
    ASSERT_TRUE(client->wait_for_service(std::chrono::seconds(20))) << "panorama did not start";

    for (int i = 1; i <= 2; ++i)
    {
        SCOPED_TRACE("Panorama " + std::to_string(i));
        _minYaw = _maxYaw = _yaw.load();

        auto request = std::make_shared<rover_msgs::srv::Panorama::Request>();
        request->camera_url = url;
        request->panorama_name = "test";
        request->base_path = "/session";
        request->duration = static_cast<uint16_t>(SWEEP_DURATION.count());
        auto future = client->async_send_request(request);
        const rclcpp::FutureReturnCode result
            = rclcpp::spin_until_future_complete(_node, future, SWEEP_DURATION + RESPONSE_TIMEOUT);

        EXPECT_GT(_maxYaw - _minYaw, MIN_SWEEP) << "The camera did not sweep";
        ASSERT_TRUE(_panorama.isRunning()) << "panorama crashed";
        ASSERT_EQ(result, rclcpp::FutureReturnCode::SUCCESS) << "No response from panorama";
        const rover_msgs::srv::Panorama::Response::SharedPtr response = future.get();
        ASSERT_TRUE(response->success) << response->status;

        // The status is "Panorama saved to: <path>"
        const cv::Mat image = cv::imread(response->status.substr(response->status.find('/')));
        ASSERT_FALSE(image.empty()) << response->status;
        EXPECT_GT(image.cols, PanningCamera::getSize().width) << "The panorama is not wider than one image";
    }
}

int main(int argc, char* argv[])
{
    ::testing::InitGoogleTest(&argc, argv);
    rclcpp::init(argc, argv);
    const int result = RUN_ALL_TESTS();
    rclcpp::shutdown();
    return result;
}
