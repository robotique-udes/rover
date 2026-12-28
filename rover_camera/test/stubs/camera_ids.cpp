// Replaces constants.cpp of rover_lib in panorama_test_node: the addresses of the real cameras don't exist in CI
#include <rover_lib2/helpers/constants.hpp>

namespace Constants::CameraInfo
{
    std::optional<eCamNames> getIdFromURL(const std::string& url_)
    {
        return url_.starts_with("rtsp://127.0.0.1:") ? std::optional(eCamNames::ANTENNA) : std::nullopt;
    }
}  // namespace Constants::CameraInfo
