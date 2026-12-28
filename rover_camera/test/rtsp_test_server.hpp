#ifndef RTSP_TEST_SERVER_HPP
#define RTSP_TEST_SERVER_HPP

#include <gst/rtsp-server/rtsp-server.h>

#include <atomic>
#include <functional>
#include <memory>
#include <mutex>
#include <opencv2/core.hpp>
#include <string>
#include <thread>
#include <vector>

/**
 * @brief Stands in for the IP cameras: serves H264 streams over RTSP on a free local port
 */
class RtspTestServer
{
  public:
    struct sPattern
    {
        std::string name;       // Pattern of videotestsrc
        int realFps = 30;       // Frames really sent every second
        int announcedFps = 30;  // Frame rate written in the H264 stream, must be >= realFps
    };

    RtspTestServer(void);
    ~RtspTestServer(void);

    RtspTestServer(const RtspTestServer&) = delete;
    RtspTestServer& operator=(const RtspTestServer&) = delete;

    /**
     * @brief Add a 640x360 stream showing a GStreamer test pattern
     *
     * @param path_ Path of the stream, starting with '/'
     * @return URL of the stream
     */
    std::string addPatternStream(const std::string& path_, const sPattern& pattern_);

    /**
     * @brief Add a stream showing the images returned by a function
     *
     * @param path_ Path of the stream, starting with '/'
     * @param getImage_ Called from another thread for each frame, must return a BGR image of size size_
     * @return URL of the stream
     */
    std::string addImageStream(const std::string& path_, cv::Size size_, int fps_, std::function<cv::Mat(void)> getImage_);

  private:
    struct sImageStream
    {
        std::mutex mutex;
        GstElement* source = nullptr;  // appsrc of the last client, protected by mutex
        std::jthread thread;
    };

    std::string addStream(const std::string& path_, GstRTSPMediaFactory* factory_);

    GMainContext* _context = nullptr;
    GMainLoop* _loop = nullptr;
    GstRTSPServer* _server = nullptr;
    std::vector<std::unique_ptr<sImageStream>> _imageStreams;
    std::thread _thread;
};

#endif  // RTSP_TEST_SERVER_HPP
