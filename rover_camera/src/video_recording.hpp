#ifndef __VIDEO__RECORDING__HPP__
#define __VIDEO__RECORDING__HPP__

#include "rclcpp/rclcpp.hpp"
#include "rover_lib2/helpers/macros.hpp"

#include "opencv2/core.hpp"
#include "opencv2/highgui.hpp"
#include "opencv2/imgcodecs.hpp"

#include <atomic>
#include <chrono>
#include <sstream>
#include <thread>
#include <unordered_map>
#include <unordered_set>
#include <vector>

/**
 * @brief Each Recording objects handle 1 camera stream \n
 * @brief They must be initialized with startRecording()
 * @attention Cameral URL must be RTSP stream for GStreamer pipeline
 */
class Recording
{
  private:
    static constexpr uint8_t RECORDING_INTERVAL_SHORT_S = 20U;   // in seconds
    static constexpr uint16_t RECORDING_INTERVAL_LONG_S = 900U;  // in seconds (15 minutes)
    static constexpr int CODEC_MJPG = ('M') | ('J' << 8) | ('P' << 16) | ('G' << 24);
    static constexpr uint16_t PIPELINE_OPENING_TIMEOUT_MS = 2'000U;
    static constexpr double RECORDING_FPS = 15.0;  // Frame rate of the files, independent of the camera

  public:
    Recording() = delete;

    Recording(std::string videoFolderPath_in,
              std::string filename_in,
              std::string URL_in,
              rclcpp::Logger logger,
              std::function<void(std::string)> RequestShutdown);

    Recording(Recording&& other) noexcept;

    Recording& operator=(Recording&& other) noexcept;

    ~Recording(void);

    bool startRecording(void);
    bool recordFrame(void);

    std::string getURL(void) const;
    std::string getFilename(void) const;
    cv::Mat getFrame(void) const;
    double getFPS(void) const;

  private:
    void recordingThreadFunction(void);
    void writeFrame(cv::VideoWriter& writer_, std::chrono::steady_clock::time_point startTime_, uint64_t& framesWritten_);

    std::function<void(std::string)> _requestShutdown;

    std::thread _recordingThread;
    std::atomic<bool> _stopRecording{false};

    // camera variables
    std::string _camURL;
    std::string _pipeline;
    std::string _filename;
    std::string _videoFolderPath;

    std::vector<std::string> _files;

    uint8_t _recordingNumberShort = 1;
    uint8_t _recordingNumberLong = 1;
    std::chrono::steady_clock::time_point _shortStartTime;
    std::chrono::steady_clock::time_point _longStartTime;
    uint64_t _framesWrittenShort = 0U;
    uint64_t _framesWrittenLong = 0U;

    int _frameWidth;
    int _frameHeight;
    double _fps = RECORDING_FPS;

    // ros logger
    rclcpp::Logger rLogger;  // allows Recording objects to send logs from ROS nodes

    // cv variables
    cv::VideoCapture _cap;
    cv::VideoWriter _video_writer_short;
    cv::VideoWriter _video_writer_long;
    cv::Mat _frame;
};

#endif