#include "node_process.hpp"
#include "rtsp_test_server.hpp"

#include <gtest/gtest.h>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/videoio.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rover_msgs/srv/camera_control.hpp>

#include <chrono>
#include <optional>
#include <thread>

using CameraControl = rover_msgs::srv::CameraControl;
using Clock = std::chrono::steady_clock;

class MediaServerTest : public ::testing::Test
{
  protected:
    static constexpr std::chrono::seconds SERVICE_TIMEOUT{20};

    void SetUp(void) override
    {
        ASSERT_TRUE(_client->wait_for_service(SERVICE_TIMEOUT)) << "media_server did not start";
    }

    CameraControl::Response callService(const std::string& url_, const std::string& name_, uint8_t command_)
    {
        auto request = std::make_shared<CameraControl::Request>();
        request->camera_url = url_;
        request->capture_name = name_;
        request->base_path = "/session";
        request->command = command_;

        auto future = _client->async_send_request(request);
        if (rclcpp::spin_until_future_complete(_node, future, SERVICE_TIMEOUT) != rclcpp::FutureReturnCode::SUCCESS)
        {
            CameraControl::Response response;
            response.success = false;
            response.status = "No response from media_server";
            return response;
        }
        return *future.get();
    }

    std::optional<std::filesystem::path> findFile(const std::string& folder_, const std::string& ending_) const
    {
        const std::filesystem::path folder = _mediaServer.getHome() / "session" / folder_;
        if (std::filesystem::exists(folder))
        {
            for (const auto& file : std::filesystem::directory_iterator(folder))
            {
                if (file.path().string().ends_with(ending_))
                {
                    return file.path();
                }
            }
        }
        return std::nullopt;
    }

    /**
     * @return Playback duration of a recording in seconds, 0 if it can't be read
     */
    double getDuration(const std::string& ending_) const
    {
        const std::optional<std::filesystem::path> file = this->findFile("recordings", ending_);
        if (!file)
        {
            return 0.0;
        }
        cv::VideoCapture video(file->string());
        const double fps = video.get(cv::CAP_PROP_FPS);
        return fps > 0.0 ? video.get(cv::CAP_PROP_FRAME_COUNT) / fps : 0.0;
    }

    RtspTestServer _cameras;
    NodeProcess _mediaServer{MEDIA_SERVER_EXECUTABLE};
    rclcpp::Node::SharedPtr _node = std::make_shared<rclcpp::Node>("test_media_server");
    rclcpp::Client<CameraControl>::SharedPtr _client = _node->create_client<CameraControl>("/rover/cameras/media_server_control");
};

TEST_F(MediaServerTest, screenshotShowsTheCameraImage)
{
    const std::string url = _cameras.addPatternStream("/blue", {.name = "blue"});

    const CameraControl::Response response = this->callService(url, "blue", CameraControl::Request::TAKE_PICTURE);
    ASSERT_TRUE(response.success) << response.status;

    const cv::Mat image = cv::imread(this->findFile("screenshots", "_blue.png").value_or("").string());
    ASSERT_EQ(image.size(), cv::Size(640, 360));

    const cv::Scalar color = cv::mean(image);  // BGR
    EXPECT_GT(color[0], 200.0);
    EXPECT_LT(color[1], 50.0);
    EXPECT_LT(color[2], 50.0);
}

// The duration of a recording must match the time recorded, even when a camera sends fewer frames than it announces
TEST_F(MediaServerTest, recordingsPlayInRealTime)
{
    constexpr std::chrono::seconds RECORDING_DURATION{24};
    constexpr double SHORT_CLIP_DURATION_S = 20.0;  // RECORDING_INTERVAL_SHORT_S
    constexpr double TOLERANCE = 0.1;

    struct sRecording
    {
        std::string name;
        RtspTestServer::sPattern pattern;
        std::string url;
        Clock::time_point start;
        double recordedS = 0.0;
    };
    std::vector<sRecording> recordings = {
        {.name = "sends30_announces30", .pattern = {.name = "ball", .realFps = 30, .announcedFps = 30}, .url = "", .start = {}},
        {.name = "sends15_announces30", .pattern = {.name = "ball", .realFps = 15, .announcedFps = 30}, .url = "", .start = {}},
        {.name = "sends25_announces50", .pattern = {.name = "ball", .realFps = 25, .announcedFps = 50}, .url = "", .start = {}},
    };

    for (sRecording& recording : recordings)
    {
        SCOPED_TRACE(recording.name);
        recording.url = _cameras.addPatternStream("/" + recording.name, recording.pattern);
        const CameraControl::Response response
            = this->callService(recording.url, recording.name, CameraControl::Request::START_RECORDING);
        ASSERT_TRUE(response.success) << response.status;

        // The service answers before the stream is opened, the recording starts when its file is created
        const Clock::time_point timeout = Clock::now() + SERVICE_TIMEOUT;
        while (!this->findFile("recordings", recording.name + "_long_1.avi"))
        {
            ASSERT_LT(Clock::now(), timeout) << "Recording did not start";
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
        recording.start = Clock::now();
    }

    std::this_thread::sleep_for(RECORDING_DURATION);

    for (sRecording& recording : recordings)
    {
        const CameraControl::Response response
            = this->callService(recording.url, recording.name, CameraControl::Request::STOP_RECORDING);
        recording.recordedS = std::chrono::duration<double>(Clock::now() - recording.start).count();
        EXPECT_TRUE(response.success) << recording.name << ": " << response.status;
    }

    for (const sRecording& recording : recordings)
    {
        SCOPED_TRACE(recording.name);
        EXPECT_NEAR(this->getDuration(recording.name + "_long_1.avi"), recording.recordedS, recording.recordedS * TOLERANCE);
        EXPECT_NEAR(this->getDuration(recording.name + "_short_1.avi"), SHORT_CLIP_DURATION_S, SHORT_CLIP_DURATION_S * TOLERANCE);
        EXPECT_GT(this->getDuration(recording.name + "_short_2.avi"), 0.0) << "No second clip after the first 20 s";
    }
    EXPECT_TRUE(_mediaServer.isRunning()) << "media_server crashed";
}

int main(int argc, char* argv[])
{
    ::testing::InitGoogleTest(&argc, argv);
    rclcpp::init(argc, argv);
    const int result = RUN_ALL_TESTS();
    rclcpp::shutdown();
    return result;
}
