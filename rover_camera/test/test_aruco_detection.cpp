#include "node_process.hpp"
#include "rtsp_test_server.hpp"

#include <gtest/gtest.h>
#include <opencv2/aruco.hpp>
#include <opencv2/imgproc.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rover_msgs/msg/aruco.hpp>
#include <rover_msgs/srv/aruco_detection.hpp>

#include <algorithm>
#include <chrono>

TEST(ArucoDetectionTest, detectsAMarkerInTheStream)
{
    static constexpr uint16_t MARKER_ID = 42U;
    constexpr std::chrono::seconds TIMEOUT{20};

    cv::Mat marker;
    cv::aruco::drawMarker(cv::aruco::getPredefinedDictionary(cv::aruco::DICT_4X4_250), MARKER_ID, 200, marker);
    cv::Mat image(480, 640, CV_8UC3, cv::Scalar::all(255));
    cv::Mat markerArea = image(cv::Rect(220, 140, marker.cols, marker.rows));
    cv::cvtColor(marker, markerArea, cv::COLOR_GRAY2BGR);

    RtspTestServer cameras;
    const std::string url = cameras.addImageStream("/marker",
                                                   image.size(),
                                                   25,
                                                   [image](void)
                                                   {
                                                       return image;
                                                   });

    NodeProcess arucoDetection(ARUCO_DETECTION_EXECUTABLE);
    auto node = std::make_shared<rclcpp::Node>("test_aruco_detection");

    bool detected = false;
    auto subscription = node->create_subscription<rover_msgs::msg::Aruco>(
        "/rover/cameras/aruco_detected",
        10,
        [&detected, &url](const rover_msgs::msg::Aruco& msg_)
        {
            detected = msg_.valid && msg_.cam_url == url && std::ranges::find(msg_.id, MARKER_ID) != msg_.id.end();
        });

    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);

    auto client = node->create_client<rover_msgs::srv::ArucoDetection>("/rover/cameras/aruco_detection_management");
    ASSERT_TRUE(client->wait_for_service(TIMEOUT)) << "aruco_detection did not start";
    auto request = std::make_shared<rover_msgs::srv::ArucoDetection::Request>();
    request->command = rover_msgs::srv::ArucoDetection::Request::START;
    request->camera_url = url;
    auto future = client->async_send_request(request);
    ASSERT_EQ(executor.spin_until_future_complete(future, TIMEOUT), rclcpp::FutureReturnCode::SUCCESS);
    ASSERT_TRUE(future.get()->success);

    const auto timeout = std::chrono::steady_clock::now() + TIMEOUT;
    while (!detected && std::chrono::steady_clock::now() < timeout)
    {
        executor.spin_once(std::chrono::milliseconds(100));
    }
    EXPECT_TRUE(detected) << "Marker " << MARKER_ID << " was not detected";
    EXPECT_TRUE(arucoDetection.isRunning()) << "aruco_detection crashed";
}

int main(int argc, char* argv[])
{
    ::testing::InitGoogleTest(&argc, argv);
    rclcpp::init(argc, argv);
    const int result = RUN_ALL_TESTS();
    rclcpp::shutdown();
    return result;
}
