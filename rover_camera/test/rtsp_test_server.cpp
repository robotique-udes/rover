#include "rtsp_test_server.hpp"

#include <gst/app/gstappsrc.h>

#include <chrono>
#include <stdexcept>
#include <utility>

namespace
{
    constexpr const char* ENCODER = "x264enc tune=zerolatency speed-preset=ultrafast bitrate=6000 key-int-max=15 ! "
                                    "rtph264pay name=pay0 pt=96 config-interval=1 )";

    struct sFrameDropper
    {
        int realFps;
        int announcedFps;
        int64_t frameCount = 0;
    };

    GstPadProbeReturn dropFrame(GstPad* /*pad_*/, GstPadProbeInfo* /*info_*/, gpointer dropper_)
    {
        auto* dropper = static_cast<sFrameDropper*>(dropper_);
        const int64_t sentBefore = dropper->frameCount * dropper->realFps / dropper->announcedFps;
        dropper->frameCount++;
        const int64_t sentAfter = dropper->frameCount * dropper->realFps / dropper->announcedFps;
        return sentAfter > sentBefore ? GST_PAD_PROBE_OK : GST_PAD_PROBE_DROP;
    }

    void deleteDropper(gpointer dropper_)
    {
        delete static_cast<sFrameDropper*>(dropper_);
    }

    void deletePattern(gpointer pattern_, GClosure* /*closure_*/)
    {
        delete static_cast<RtspTestServer::sPattern*>(pattern_);
    }

    GstElement* getElement(GstRTSPMedia* media_, const char* name_)
    {
        GstElement* bin = gst_rtsp_media_get_element(media_);
        GstElement* element = gst_bin_get_by_name_recurse_up(GST_BIN(bin), name_);
        gst_object_unref(bin);
        return element;
    }

    // Frames are dropped before the encoder, which still announces the frame rate of the caps
    void configurePatternMedia(GstRTSPMediaFactory* /*factory_*/, GstRTSPMedia* media_, gpointer pattern_)
    {
        const auto* pattern = static_cast<RtspTestServer::sPattern*>(pattern_);
        GstElement* source = getElement(media_, "source");
        GstPad* pad = gst_element_get_static_pad(source, "src");
        gst_pad_add_probe(pad,
                          GST_PAD_PROBE_TYPE_BUFFER,
                          dropFrame,
                          new sFrameDropper{pattern->realFps, pattern->announcedFps},
                          deleteDropper);
        gst_object_unref(pad);
        gst_object_unref(source);
    }
}  // namespace

RtspTestServer::RtspTestServer(void)
{
    gst_init(nullptr, nullptr);

    _context = g_main_context_new();
    _loop = g_main_loop_new(_context, FALSE);
    _server = gst_rtsp_server_new();
    gst_rtsp_server_set_address(_server, "127.0.0.1");
    gst_rtsp_server_set_service(_server, "0");  // Any free port
    if (gst_rtsp_server_attach(_server, _context) == 0U)
    {
        throw std::runtime_error("Could not start the RTSP test server");
    }

    _thread = std::thread(
        [this](void)
        {
            g_main_loop_run(_loop);
        });
}

RtspTestServer::~RtspTestServer(void)
{
    for (const std::unique_ptr<sImageStream>& stream : _imageStreams)
    {
        stream->thread.request_stop();
        stream->thread.join();
    }

    gst_rtsp_server_client_filter(
        _server,
        [](GstRTSPServer* /*server_*/, GstRTSPClient* /*client_*/, gpointer /*data_*/)
        {
            return GST_RTSP_FILTER_REMOVE;
        },
        nullptr);
    g_main_loop_quit(_loop);
    _thread.join();

    for (const std::unique_ptr<sImageStream>& stream : _imageStreams)
    {
        gst_clear_object(&stream->source);
    }
    g_object_unref(_server);
    g_main_loop_unref(_loop);
    g_main_context_unref(_context);
}

std::string RtspTestServer::addPatternStream(const std::string& path_, const sPattern& pattern_)
{
    const std::string pipeline = "( videotestsrc name=source is-live=true pattern=" + pattern_.name
                                 + " ! video/x-raw,format=I420,width=640,height=360,framerate="
                                 + std::to_string(pattern_.announcedFps) + "/1 ! " + ENCODER;

    GstRTSPMediaFactory* factory = gst_rtsp_media_factory_new();
    gst_rtsp_media_factory_set_launch(factory, pipeline.c_str());
    g_signal_connect_data(factory,
                          "media-configure",
                          G_CALLBACK(configurePatternMedia),
                          new sPattern(pattern_),
                          deletePattern,
                          static_cast<GConnectFlags>(0));
    return this->addStream(path_, factory);
}

std::string RtspTestServer::addImageStream(const std::string& path_,
                                           cv::Size size_,
                                           int fps_,
                                           std::function<cv::Mat(void)> getImage_)
{
    const std::string pipeline = "( appsrc name=source is-live=true do-timestamp=true format=time "
                                 "caps=video/x-raw,format=BGR,width="
                                 + std::to_string(size_.width) + ",height=" + std::to_string(size_.height) + ",framerate="
                                 + std::to_string(fps_) + "/1 ! videoconvert ! video/x-raw,format=I420 ! " + ENCODER;

    sImageStream* stream = _imageStreams.emplace_back(std::make_unique<sImageStream>()).get();

    GstRTSPMediaFactory* factory = gst_rtsp_media_factory_new();
    gst_rtsp_media_factory_set_launch(factory, pipeline.c_str());
    g_signal_connect(factory,
                     "media-configure",
                     G_CALLBACK(+[](GstRTSPMediaFactory* /*factory_*/, GstRTSPMedia* media_, gpointer stream_)
                                {
                                    auto* configuredStream = static_cast<sImageStream*>(stream_);
                                    std::lock_guard<std::mutex> lock(configuredStream->mutex);
                                    gst_clear_object(&configuredStream->source);
                                    configuredStream->source = getElement(media_, "source");
                                }),
                     stream);

    stream->thread = std::jthread(
        [stream, fps_, getImage = std::move(getImage_)](const std::stop_token& stopToken_)
        {
            const auto period = std::chrono::microseconds(1'000'000 / fps_);
            auto nextFrame = std::chrono::steady_clock::now();
            while (!stopToken_.stop_requested())
            {
                nextFrame += period;
                std::this_thread::sleep_until(nextFrame);

                std::lock_guard<std::mutex> lock(stream->mutex);
                if (stream->source == nullptr)
                {
                    continue;
                }
                const cv::Mat image = getImage();
                const size_t size = image.total() * image.elemSize();
                GstBuffer* buffer = gst_buffer_new_allocate(nullptr, size, nullptr);
                gst_buffer_fill(buffer, 0, image.data, size);
                gst_app_src_push_buffer(GST_APP_SRC(stream->source), buffer);
            }
        });

    return this->addStream(path_, factory);
}

std::string RtspTestServer::addStream(const std::string& path_, GstRTSPMediaFactory* factory_)
{
    gst_rtsp_media_factory_set_shared(factory_, TRUE);
    GstRTSPMountPoints* mountPoints = gst_rtsp_server_get_mount_points(_server);
    gst_rtsp_mount_points_add_factory(mountPoints, path_.c_str(), factory_);
    g_object_unref(mountPoints);

    return "rtsp://127.0.0.1:" + std::to_string(gst_rtsp_server_get_bound_port(_server)) + path_;
}
