#include "panorama_manager.hpp"

PanoramaManager::PanoramaManager():
    Node("PanoramaManager")
{
    _cbGroup_panorama = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    _srv_panorama = this->create_service<rover_msgs::srv::Panorama>(
        PANORAMA_SERVICE_NAME,
        [this](const rover_msgs::srv::Panorama::Request::SharedPtr& request_,
               const rover_msgs::srv::Panorama::Response::SharedPtr& response_)
        {
            this->CB_srvPanorama(*request_, *response_);
        },
        rclcpp::ServicesQoS(),
        _cbGroup_panorama);

    _sub_gps = this->create_subscription<rover_msgs::msg::Gps>(TOPIC_GPS_NAME,
                                                               QOS_DEFAULT,
                                                               [this](const rover_msgs::msg::Gps& gpsMsg_)
                                                               {
                                                                   this->setGpsPosition(gpsMsg_);
                                                               });
}

void PanoramaManager::CB_srvPanorama(const rover_msgs::srv::Panorama::Request& request_,
                                     rover_msgs::srv::Panorama::Response& response_)
{
    std::optional<Constants::CameraInfo::eCamNames> idCam = Constants::CameraInfo::getIdFromURL(request_.camera_url);
    if (!idCam)
    {
        response_.success = false;
        response_.status = "Invalid camera URL";
        return;
    }

    sCoordinate coordinates;
    {
        std::lock_guard<std::mutex> lock(_gpsMutex);
        coordinates = _sGpsCoordinates;
    }

    _panoramaProcessors[std::to_underlying(*idCam)]->execute(request_, response_, *idCam, coordinates);
}

void PanoramaManager::setGpsPosition(const rover_msgs::msg::Gps& gpsMsg_)
{
    std::lock_guard<std::mutex> lock(_gpsMutex);
    _sGpsCoordinates.latitude = gpsMsg_.latitude;
    _sGpsCoordinates.longitude = gpsMsg_.longitude;
}

void PanoramaManager::initPanoramaProcessor(void)
{
    for (size_t id = 0; id < std::to_underlying(Constants::CameraInfo::eCamNames::eLast); ++id)
    {
        _panoramaProcessors[id] = std::make_unique<PanoramaProcessor>(this->shared_from_this(),
                                                                      static_cast<Constants::CameraInfo::eCamNames>(id),
                                                                      _cameraInterface);
    }
}

void PanoramaManager::initCameraInterface(void)
{
    _cameraInterface = std::make_shared<CameraInterface>(this->shared_from_this(),
                                                         TOPIC_CAMERA_PTZ_CMD_PANORAMA,
                                                         TOPIC_CAMERA_CONFIG_PANORAMA,
                                                         TOPIC_CAMERA_POWER_PANORAMA);
}

int main(int argc, char* argv[])
{
    rclcpp::init(argc, argv);
    std::shared_ptr<PanoramaManager> node = std::make_shared<PanoramaManager>();
    node->initCameraInterface();
    node->initPanoramaProcessor();
    rclcpp::executors::MultiThreadedExecutor executor;
    executor.add_node(node);
    executor.spin();
    rclcpp::shutdown();
    return 0;
}
