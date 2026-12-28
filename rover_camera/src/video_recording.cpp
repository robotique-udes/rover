#include "video_recording.hpp"

/**
 * @brief Construct a new Recording:: Recording object
 *
 * @param videoFolderPath_in Path to the video folder
 * @param filename_in Desired file name
 * @param URL_in Target URL
 * @param logger CameraNode logger
 * @param RequestShutdown callback function
 * @attention URL must be to a RTSP stream for GStreamer pipeline
 */
Recording::Recording(std::string videoFolderPath_in,
                     std::string filename_in,
                     std::string URL_in,
                     rclcpp::Logger logger,
                     std::function<void(std::string)> RequestShutdown):
    _requestShutdown{std::move(RequestShutdown)},
    _camURL{std::move(URL_in)},
    _filename{std::move(filename_in)},
    _videoFolderPath{std::move(videoFolderPath_in)},
    rLogger{std::move(logger)}
{
}

/**
 * @brief Construct a new Recording:: Recording object using move
 * @brief Used when emplacing temporary objects into a hashmap
 *
 * @param other Recording object
 */
Recording::Recording(Recording&& other) noexcept:
    _requestShutdown(std::move(other._requestShutdown)),
    _recordingThread(std::move(other._recordingThread)),
    _camURL(std::move(other._camURL)),
    _pipeline(std::move(other._pipeline)),
    _filename(std::move(other._filename)),
    _videoFolderPath(std::move(other._videoFolderPath)),
    _files(std::move(other._files)),
    _recordingNumberShort(other._recordingNumberShort),
    _shortStartTime(other._shortStartTime),
    _longStartTime(other._longStartTime),
    _framesWrittenShort(other._framesWrittenShort),
    _framesWrittenLong(other._framesWrittenLong),
    _frameWidth(other._frameWidth),
    _frameHeight(other._frameHeight),
    _fps(other._fps),
    rLogger(other.rLogger),                                     // NOLINT(performance-move-constructor-init)
    _cap(std::move(other._cap)),                                // NOLINT(performance-move-const-arg)
    _video_writer_short(std::move(other._video_writer_short)),  // NOLINT(performance-move-const-arg)
    _video_writer_long(std::move(other._video_writer_long)),    // NOLINT(performance-move-const-arg)
    _frame(std::move(other._frame))
{
    _stopRecording.store(other._stopRecording.load());  // cannot move atomic
}

/**
 * @brief Move operator for the recording class
 *
 * @param other Recording object
 * @return Recording&
 */
Recording& Recording::operator=(Recording&& other) noexcept
{  // move operator just to be safe
    if (this != &other)
    {  // Prevent self-assignment

        // Move resources
        _requestShutdown = std::move(other._requestShutdown);
        _recordingThread = std::move(other._recordingThread);
        _stopRecording.store(other._stopRecording.load(std::memory_order_acquire), std::memory_order_release);

        _camURL = std::move(other._camURL);
        _pipeline = std::move(other._pipeline);
        _filename = std::move(other._filename);
        _videoFolderPath = std::move(other._videoFolderPath);
        _files = std::move(other._files);
        _recordingNumberShort = other._recordingNumberShort;
        _shortStartTime = other._shortStartTime;
        _longStartTime = other._longStartTime;
        _framesWrittenShort = other._framesWrittenShort;
        _framesWrittenLong = other._framesWrittenLong;
        _frameWidth = other._frameWidth;
        _frameHeight = other._frameHeight;
        _fps = other._fps;
        rLogger = other.rLogger;

        _video_writer_long = std::move(other._video_writer_long);    // NOLINT(performance-move-const-arg)
        _cap = std::move(other._cap);                                // NOLINT(performance-move-const-arg)
        _video_writer_short = std::move(other._video_writer_short);  // NOLINT(performance-move-const-arg)
        _frame = std::move(other._frame);
    }
    return *this;
}

/**
 * @brief Destroy the Recording:: Recording object.
 * @brief Handle the release of CV objects
 *
 */
Recording::~Recording(void)
{
    _stopRecording.store(true);

    if (_recordingThread.joinable())
    {
        _recordingThread.join();
        RCLCPP_INFO(rLogger, "Recording stopped.");
    }
    // Release resources
    _cap.release();
    _video_writer_short.release();
    _video_writer_long.release();
}

std::string Recording::getURL(void) const
{
    return _camURL;
}

/**
 * @brief Return filename for error logging
 *
 * @return std::string
 */
std::string Recording::getFilename(void) const
{
    return _filename;
}

cv::Mat Recording::getFrame(void) const
{
    return _frame;
}

double Recording::getFPS(void) const
{
    return _fps;
}

/**
 * @brief initialize all CV variables
 *
 * @return true if all CV variables are initialized correctly.
 * @return false if there's any error
 */
bool Recording::startRecording(void)
{
    // Getting the directory for the recording
    std::string filepath_short = _videoFolderPath + "/" + _filename;
    filepath_short.insert(filepath_short.length() - 4,
                          "_short_" + std::to_string(_recordingNumberShort++));  // add recording number before .avi
    _files.push_back(filepath_short);                                            // add file to list of recordings

    std::string filepath_long = _videoFolderPath + "/" + _filename;
    filepath_long.insert(filepath_long.length() - 4,
                         "_long_" + std::to_string(_recordingNumberLong++));  // add recording number before .avi

    _pipeline = "rtspsrc location=\"" + _camURL
                + "\" latency=0 ! "
                  "decodebin ! videoconvert ! "
                  "appsink sync=false drop=true max-buffers=1";

    std::future<bool> opened = std::async(std::launch::async,
                                          [this]()
                                          {
                                              _cap.open(_pipeline, cv::CAP_GSTREAMER);
                                              return _cap.isOpened();
                                          });
    if (opened.wait_for(std::chrono::milliseconds(PIPELINE_OPENING_TIMEOUT_MS)) == std::future_status::ready)
    {
        if (!opened.get())
        {
            RCLCPP_ERROR(rLogger, "Failed to open camera stream.");
            return false;
        }
    }
    else
    {
        RCLCPP_ERROR(rLogger, "Timeout while opening camera stream.");
        return false;
    }

    // Get frame width and height

    _frameWidth = static_cast<int>(std::round(_cap.get(cv::CAP_PROP_FRAME_WIDTH)));
    _frameHeight = static_cast<int>(std::round(_cap.get(cv::CAP_PROP_FRAME_HEIGHT)));

    // The frame rate announced by the camera can't be trusted to write the files (see writeFrame()), only log it
    RCLCPP_DEBUG(rLogger, "Camera announces %f fps, recording at %f fps", _cap.get(cv::CAP_PROP_FPS), _fps);

    // Define the codec and create a VideoWriter object
    /* More information on OpenCV --> https://docs.opencv.org/4.x/dd/d9e/classcv_1_1VideoWriter.html */

    _video_writer_short.open(filepath_short, CODEC_MJPG, _fps, cv::Size(_frameWidth, _frameHeight));

    if (!_video_writer_short.isOpened())
    {
        RCLCPP_ERROR(rLogger, "Error: Could not open the output video file for writing short video!");
        return false;
    }

    _video_writer_long = cv::VideoWriter(filepath_long, CODEC_MJPG, _fps, cv::Size(_frameWidth, _frameHeight));

    if (!_video_writer_long.isOpened())
    {
        RCLCPP_ERROR(rLogger, "Error: Could not open the output video file for writing long video!");
        return false;
    }

    _shortStartTime = std::chrono::steady_clock::now();
    _longStartTime = _shortStartTime;
    _recordingThread = std::thread(
        [this](void)
        {
            recordingThreadFunction();
        });

    RCLCPP_INFO(rLogger, "Recording started for stream %s", _camURL.c_str());

    return true;
}

/**
 * @brief This function records 1 frame and writes in the short and the long video
 *
 * @return true if the read-write is a success.
 * @return false if there's any error
 */
bool Recording::recordFrame(void)
{
    if (!_cap.isOpened())
    {
        if (!_stopRecording.load())
        {
            RCLCPP_ERROR(rLogger, "Error: cap is closed");
        }
        return false;
    }

    _cap >> _frame;
    if (_frame.empty())
    {
        if (!_stopRecording.load())
        {
            RCLCPP_ERROR(rLogger, "Error: Blank frame grabbed!");
        }
        return false;
    }

    if (!_video_writer_short.isOpened() || !_video_writer_long.isOpened())
    {
        if (!_stopRecording.load())
            RCLCPP_ERROR(rLogger, "Error: video writer is closed");
        return false;
    }
    // Write frame to the output video file
    this->writeFrame(_video_writer_short, _shortStartTime, _framesWrittenShort);
    this->writeFrame(_video_writer_long, _longStartTime, _framesWrittenLong);

    // Show the frame
    // cv::imshow("IP Camera Stream", this->_frame);

    if (std::chrono::steady_clock::now() - _shortStartTime
        >= std::chrono::seconds(RECORDING_INTERVAL_SHORT_S))  // save every RECORDING_INTERVAL_SHORT_S seconds
    {
        std::string filepath_short = _videoFolderPath + "/" + _filename;
        filepath_short.insert(filepath_short.length() - 4, "_short_" + std::to_string(_recordingNumberShort++));
        _files.push_back(filepath_short);
        _video_writer_short.release();

        _video_writer_short.open(filepath_short, CODEC_MJPG, _fps, cv::Size(_frameWidth, _frameHeight));

        if (!_video_writer_short.isOpened())
        {
            RCLCPP_ERROR(rLogger, "Error: Could not open the output video file for writing!");
            return false;
        }

        _shortStartTime = std::chrono::steady_clock::now();
        _framesWrittenShort = 0U;
    }

    if (std::chrono::steady_clock::now() - _longStartTime
        >= std::chrono::seconds(RECORDING_INTERVAL_LONG_S))  // save every RECORDING_INTERVAL_LONG_S seconds
    {
        std::string filepath_long = _videoFolderPath + "/" + _filename;
        filepath_long.insert(filepath_long.length() - 4, "_long_" + std::to_string(_recordingNumberLong++));
        _video_writer_long.release();

        _video_writer_long.open(filepath_long, CODEC_MJPG, _fps, cv::Size(_frameWidth, _frameHeight));

        if (!_video_writer_long.isOpened())
        {
            RCLCPP_ERROR(rLogger, "Error: Could not open the output video file for writing!");
            return false;
        }

        _longStartTime = std::chrono::steady_clock::now();
        _framesWrittenLong = 0U;
    }

    return true;
}

/**
 * @brief Write the current frame as many times as needed (possibly 0) for the file to last as long as the real time elapsed.
 * @brief AVI files have a fixed frame rate: writing each received frame once makes the video play too fast as soon as frames are
 * missing (camera slower than announced, network losses or frames dropped by appsink)
 *
 * @param writer_ Video file to write to
 * @param startTime_ Time at which the file was started
 * @param framesWritten_ Number of frames in the file, updated by this function
 */
void Recording::writeFrame(cv::VideoWriter& writer_, std::chrono::steady_clock::time_point startTime_, uint64_t& framesWritten_)
{
    const std::chrono::duration<double> elapsed = std::chrono::steady_clock::now() - startTime_;
    const uint64_t framesExpected = static_cast<uint64_t>(elapsed.count() * _fps) + 1U;

    for (; framesWritten_ < framesExpected && !_stopRecording.load(); framesWritten_++)
    {
        writer_.write(_frame);
    }
}

/**
 * @brief this function records frame in a separate thread
 * @exception When record frame returns 0, use shutdown callback function
 */
void Recording::recordingThreadFunction(void)
{
    while (!_stopRecording.load())
    {
        if (!this->recordFrame() && !_stopRecording.load())  // if error execept on last loop
        {
            RCLCPP_WARN(rLogger, "Requesting shutdown for %s", _camURL.c_str());
            _requestShutdown(_camURL);
            _stopRecording.store(true);
        }
    }
    return;
}