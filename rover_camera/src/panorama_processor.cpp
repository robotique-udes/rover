#include "panorama_processor.hpp"

#include <sys/stat.h>
#include <rover_lib2/helpers/folders.hpp>
#include <rover_lib2/helpers/date.hpp>
#include <rover_lib2/helpers/macros.hpp>
#include <rover_lib2/helpers/constants.hpp>
#include <rover_lib2/helpers/chrono.hpp>
#include <rover_lib2/helpers/time.hpp>

const cv::Scalar PanoramaProcessor::TEXT_COLOR = cv::Scalar(34, 139, 34);
const rclcpp::Logger PanoramaProcessor::LOGGER = rclcpp::get_logger("PanoramaManager");

PanoramaProcessor::PanoramaProcessor(std::weak_ptr<rclcpp::Node> node_,
                                     Constants::CameraInfo::eCamNames id_,
                                     std::shared_ptr<CameraInterface> cameraInterface_):
    _node(std::move(node_)),
    _id(id_),
    _cameraInterface(std::move(cameraInterface_))
{
}

PanoramaProcessor::~PanoramaProcessor()
{
    if (this->isBusy())
    {
        std::unique_lock dummyLock(_dummyMutex);
        if (!_panoramaDone.wait_for(dummyLock,
                                    SHUTDOWN_LIMIT_MS,
                                    [this](void)
                                    {
                                        return !this->isBusy();
                                    }))
        {
            RCLCPP_WARN(LOGGER, "Shutdown limit reached, forcing shutdown");
        }
    }
}

void PanoramaProcessor::execute(const rover_msgs::srv::Panorama::Request& request_,
                                rover_msgs::srv::Panorama::Response& response_,
                                Constants::CameraInfo::eCamNames id_,
                                sCoordinate coordinates_)
{
    if (this->isBusy())
    {
        response_.success = false;
        response_.status = "Another panorama is already in progress for this camera";
        return;
    }

    _busy.store(true);

    this->enableCameraPower(id_);
    this->handlePanoramaRequest(request_, response_, id_, coordinates_);
    this->disableCameraPower(id_);

    if (_cameraInterface)
    {
        _cameraInterface->release(id_);
    }

    _busy.store(false);
    _panoramaDone.notify_one();
}

bool PanoramaProcessor::isBusy(void)
{
    return _busy.load();
}

void PanoramaProcessor::handlePanoramaRequest(const rover_msgs::srv::Panorama::Request& request_,
                                              rover_msgs::srv::Panorama::Response& response_,
                                              Constants::CameraInfo::eCamNames id_,
                                              sCoordinate coordinates_)
{
    response_.success = false;
    if (!this->validateRequest(request_, response_))
    {
        return;
    }
    std::chrono::milliseconds duration = std::chrono::milliseconds(request_.duration);
    sSweep sweep = this->moveToStart(duration, id_);

    std::vector<cv::Mat> frames;
    if (!this->captureFrames(request_, response_, id_, sweep, frames))
    {
        return;
    }

    std::optional<cv::Mat> pano = this->stitchFrames(frames, response_);
    if (!pano)
    {
        return;
    }

    std::optional<cv::Mat> panoRect = this->warpCorrection(*pano, response_);
    if (!panoRect)
    {
        return;
    }

    this->annotatePanorama(*panoRect, request_.panorama_name, coordinates_);

    std::string filename;
    if (!this->prepareOutputPath(request_, response_, filename))
    {
        return;
    }

    if (!this->savePanorama(response_, filename, *panoRect))
    {
        return;
    }

    RCLCPP_DEBUG(LOGGER, "Panorama saved to %s", filename.c_str());
    response_.status = "Panorama saved to: " + filename;
    response_.success = true;
}

std::optional<cv::Mat> PanoramaProcessor::warpCorrection(const cv::Mat& pano, rover_msgs::srv::Panorama::Response& response_)
{
    if (pano.empty())
    {
        RCLCPP_ERROR(LOGGER, "Empty image was received for cropping");
        response_.status = "Warp correction failed, panorama image is empty.";
        return std::nullopt;
    }

    const int width = pano.cols;
    const int height = pano.rows;

    const int marginX = static_cast<int>(static_cast<float>(width) * CROP_PERCENT);
    const int marginY = static_cast<int>(static_cast<float>(height) * CROP_PERCENT);

    const int cropWidth = std::max(1, width - 2 * marginX);
    const int cropHeight = std::max(1, height - 2 * marginY);

    if (cropWidth <= 0 || cropHeight <= 0)
    {
        RCLCPP_ERROR(LOGGER, "Invalid dimensions for cropping.");
        response_.status = "Warp correction failed, panorama image dimensions are invalid.";
        return std::nullopt;
    }

    cv::Rect roi(marginX, marginY, cropWidth, cropHeight);
    return pano(roi).clone();
}

std::optional<cv::Mat> PanoramaProcessor::stitchFrames(std::vector<cv::Mat>& frames_,
                                                       rover_msgs::srv::Panorama::Response& response_)
{
    if (frames_.size() < 2)
    {
        RCLCPP_WARN(LOGGER, "Not enough images for stitching (need at least 2)");
        response_.status = "Stitching failed, not enough images were captured (min 2).";
        return std::nullopt;
    }

    // Blocks until done: cv::Stitcher can't be cancelled, the duration is bounded by the number of frames (see FRAME_PERIOD_MS)
    cv::Mat pano;
    cv::Stitcher::Status status = cv::Stitcher::ERR_NEED_MORE_IMGS;
    try
    {
        status = cv::Stitcher::create(cv::Stitcher::PANORAMA)->stitch(frames_, pano);
    }
    catch (const cv::Exception& e)
    {
        RCLCPP_ERROR(LOGGER, "OpenCV exception during stitching: %s", e.what());
        response_.status = std::string("OpenCV exception during stitching: ") + e.what();
        return std::nullopt;
    }

    if (status != cv::Stitcher::OK)
    {
        RCLCPP_ERROR(LOGGER, "Stitching failed. Error code: %d", static_cast<int>(status));
        response_.status = "Stitching failed, error code: " + std::to_string(static_cast<int>(status));
        return std::nullopt;
    }

    return pano;
}

std::optional<std::string> PanoramaProcessor::getFolderPath(const std::string& basePath_)
{
    std::optional<std::string> home = Folders::getHome();
    if (!home)
    {
        return std::nullopt;
    }

    std::string folderPath = *home + basePath_ + PATH_FOR_PANORAMA;
    return folderPath;
}

bool PanoramaProcessor::validateRequest(const rover_msgs::srv::Panorama::Request& request_,
                                        rover_msgs::srv::Panorama::Response& response_)
{
    if (request_.duration <= 0)
    {
        RCLCPP_ERROR(LOGGER, "Requested duration is zero or negative, aborting panorama.");
        response_.status = "Requested duration is zero or negative.";
        return false;
    }
    if (request_.camera_url.rfind("rtsp://", 0) != 0)
    {
        RCLCPP_ERROR(LOGGER, "Camera URL does not start with rtsp://, aborting panorama.");
        response_.status = "Camera URL must start with rtsp:// because pipeline is rtsp specific";
        return false;
    }
    return true;
}

bool PanoramaProcessor::captureFrames(const rover_msgs::srv::Panorama::Request& request_,
                                      rover_msgs::srv::Panorama::Response& response_,
                                      Constants::CameraInfo::eCamNames id_,
                                      sSweep sweep_,
                                      std::vector<cv::Mat>& frames_)
{
    std::string pipeline = "rtspsrc location=\"" + request_.camera_url + PIPELINE;
    cv::VideoCapture cap(pipeline, cv::CAP_GSTREAMER);

    if (!cap.isOpened())
    {
        RCLCPP_ERROR(LOGGER, "Failed to open camera");
        response_.status = "Failed to open camera stream (cap)";
        return false;
    }
    RCLCPP_DEBUG(LOGGER, "Starting frame capture for camera: %s", request_.camera_url.c_str());

    cv::Mat frame;
    uint8_t invalidFramesCounter = 0U;
    Chrono<uint64_t, Time::millis> chrono;
    uint64_t nextFrameTime = 0UL;
    for (uint64_t elapsed = 0UL; elapsed < static_cast<uint64_t>(request_.duration); elapsed = chrono.getTime())
    {
        // Sweep by moving the target, the PTZ config is sent too slowly (0.5 Hz) to control the speed of the sweep
        this->setPanCmd(id_, sweep_.startAngle + sweep_.speed * static_cast<float>(elapsed) / 1000.0F);

        // Always read so that the next frame kept is recent
        cap >> frame;
        if (!frame.empty())
        {
            if (elapsed >= nextFrameTime)
            {
                frames_.push_back(frame.clone());
                nextFrameTime = elapsed + FRAME_PERIOD_MS;
            }
        }
        else
        {
            RCLCPP_ERROR(LOGGER, "Blank frame grabbed");
            invalidFramesCounter++;
            if (invalidFramesCounter >= MAX_INVALID_FRAMES)
            {
                RCLCPP_ERROR(LOGGER, "Too many blank frame grabbed, stopping capture");
                break;
            }
        }
    }
    cap.release();
    return true;
}

void PanoramaProcessor::annotatePanorama(cv::Mat& pano_, const std::string& name_, sCoordinate coordinates_)
{
    std::string gpsCoord
        = "latitude: " + std::to_string(coordinates_.latitude) + ", longitude: " + std::to_string(coordinates_.longitude);
    std::string text = name_.empty() ? Date::getCurrentTime() : name_ + " " + Date::getCurrentTime();

    cv::Size dimensions = pano_.size();
    int height = dimensions.height;
    cv::putText(pano_, gpsCoord, cv::Point(10, height - 20), cv::FONT_HERSHEY_SIMPLEX, FONT_SCALE, TEXT_COLOR, TEXT_THICKNESS);
    cv::putText(pano_, text, cv::Point(10, height), cv::FONT_HERSHEY_SIMPLEX, FONT_SCALE, TEXT_COLOR, TEXT_THICKNESS);
}

bool PanoramaProcessor::prepareOutputPath(const rover_msgs::srv::Panorama::Request& request_,
                                          rover_msgs::srv::Panorama::Response& response_,
                                          std::string& filename_)
{
    std::optional<std::string> pathFolderOptional = this->getFolderPath(request_.base_path);
    if (!pathFolderOptional)
    {
        RCLCPP_ERROR(LOGGER, "Failed to find home environment when capturing panorama on camera %s", request_.camera_url.c_str());
        response_.success = false;
        response_.status = "Failed to find home environment for saving screenshot on camera: " + request_.camera_url;
        return false;
    }
    std::string pathFolder = *pathFolderOptional;
    // createFolder() also returns false when the folder already exists
    if (!Folders::folderExists(pathFolder) && !Folders::createFolder(pathFolder))
    {
        RCLCPP_ERROR(LOGGER,
                     "Failed to create panorama folder at %s for camera: %s",
                     pathFolder.c_str(),
                     request_.camera_url.c_str());
        response_.success = false;
        response_.status = "Failed to create panorama folder at " + pathFolder + " for camera: " + request_.camera_url;
        return false;
    }

    std::string resultName = PANORAMA_FILE_NAME + Date::getCurrentTime() + ".jpg";
    filename_ = pathFolder + "/" + resultName;
    return true;
}

bool PanoramaProcessor::savePanorama(rover_msgs::srv::Panorama::Response& response_,
                                     const std::string& filename_,
                                     const cv::Mat& pano_)
{
    try
    {
        if (!cv::imwrite(filename_, pano_))
        {
            RCLCPP_ERROR(LOGGER, "Failed to save panorama image to file: %s", filename_.c_str());
            response_.success = false;
            response_.status = "Failed to save panorama image to file: " + filename_;
            return false;
        }
    }
    catch (const cv::Exception& e)
    {
        RCLCPP_ERROR(LOGGER, "OpenCV exception during imwrite: %s", e.what());
        response_.success = false;
        response_.status = std::string("OpenCV exception during imwrite: ") + e.what();
        return false;
    }
    return true;
}

sSweep PanoramaProcessor::moveToStart(std::chrono::milliseconds duration_, Constants::CameraInfo::eCamNames id_)
{
    const float durationS = static_cast<float>(duration_.count()) / 1000.0F;
    const float totalPanDeg = std::min(durationS * MAX_ROTATION_SPEED_PANORAMA, MAX_PAN_ANGLE);

    sSweep sweep{};
    sweep.startAngle = degToRad(MIDDLE_PAN_ANGLE - totalPanDeg / 2.0F);
    sweep.speed = degToRad(totalPanDeg / durationS);

    // Must be set before the first PTZ command: CameraInterface publishes both as soon as one is set, and an empty config stops
    // the main camera (id 0, max speed 0)
    this->configPtz(id_, PTZ_MAX_SPEED);
    this->setPanCmd(id_, sweep.startAngle);
    this->waitForAngle(id_, sweep.startAngle);

    return sweep;
}

void PanoramaProcessor::setPanCmd(Constants::CameraInfo::eCamNames id_, float angle_)
{
    if (!_cameraInterface)
    {
        return;
    }

    rover_msgs::msg::CameraControl ptzMsg;
    ptzMsg.pitch = 0.0F;
    ptzMsg.power_on = true;
    ptzMsg.yaw = angle_;
    ptzMsg.id_cam = std::to_underlying(id_);
    _cameraInterface->setPTZCmd(ptzMsg, id_);
}

void PanoramaProcessor::waitForAngle(Constants::CameraInfo::eCamNames id_, float angle_)
{
    // Shared with the subscription callback, which can still be running on another thread when this function returns
    struct sAngleReached
    {
        std::promise<void> promise;
        std::atomic<bool> isSet{false};
    };
    std::shared_ptr<sAngleReached> angleReached = std::make_shared<sAngleReached>();
    std::future<void> angleReachedFuture = angleReached->promise.get_future();

    if (rclcpp::Node::SharedPtr lockedNode = _node.lock())
    {
        rclcpp::Subscription<rover_msgs::msg::CameraControl>::SharedPtr sub_ptzStatusTemp
            = lockedNode->create_subscription<rover_msgs::msg::CameraControl>(
                TOPIC_CAMERA_PTZ_STATUS,
                QOS_DEFAULT,
                [id_, angle_, angleReached](const rover_msgs::msg::CameraControl& msg_)
                {
                    if (msg_.id_cam == std::to_underlying(id_) && std::fabs(msg_.yaw - angle_) < POSITION_TOLERANCE
                        && !angleReached->isSet.exchange(true))
                    {
                        angleReached->promise.set_value();
                    }
                });

        if (angleReachedFuture.wait_for(ANGLE_WAIT_TIMEOUT_MS) == std::future_status::timeout)
        {
            RCLCPP_INFO(LOGGER, "Desired start angle for panorama wasn't reached in time, starting panorama anyway");
        }
    }
}

void PanoramaProcessor::configPtz(Constants::CameraInfo::eCamNames id_, float rotationSpeed_)
{
    rover_msgs::msg::CameraConfig configMsg;
    configMsg.tilt_max_speed = rotationSpeed_;
    configMsg.pan_max_position = degToRad(MAX_PAN_ANGLE);
    configMsg.pan_min_position = 0.0F;
    configMsg.pan_max_speed = rotationSpeed_;
    configMsg.tilt_max_position = degToRad(MAX_PAN_ANGLE);
    configMsg.tilt_min_position = 0.0F;
    configMsg.id_cam = std::to_underlying(id_);

    if (_cameraInterface)
    {
        _cameraInterface->setPTZConfig(configMsg, id_);
    }
}

void PanoramaProcessor::enableCameraPower(Constants::CameraInfo::eCamNames id_)
{
    rover_msgs::msg::CameraControl msg;
    msg.id_cam = std::to_underlying(id_);
    msg.power_on = true;

    if (_cameraInterface)
    {
        _cameraInterface->setPowerCmd(msg, id_);
    }
}

void PanoramaProcessor::disableCameraPower(Constants::CameraInfo::eCamNames id_)
{
    rover_msgs::msg::CameraControl msg;
    msg.id_cam = std::to_underlying(id_);
    msg.power_on = false;
    if (_cameraInterface)
    {
        _cameraInterface->setPowerCmd(msg, id_);
    }
}