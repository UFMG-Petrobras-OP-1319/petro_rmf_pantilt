// Image publisher node for HIKVISION network cameras (IP camera / RTSP).
//
// Note: this node does not use the MVS SDK. HIKVISION network cameras speak RTSP/ONVIF
// and are not GigE Vision devices, so MV_CC_EnumDevices can never enumerate them.
// Use the hk_camera node for industrial cameras (MV-CS / MV-CA and similar).

#include <algorithm>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>

#include "curl/curl.h"
#include "opencv2/opencv.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/msg/compressed_image.hpp"
#include "hk_camera_interfaces/srv/take_photo.hpp"
#include <cv_bridge/cv_bridge.hpp>
#include <image_transport/image_transport.hpp>

namespace
{
// Number of consecutive failures after which the lockout hint is logged once
constexpr int kFailuresBeforeHint = 3;

// Sentinel meaning "publish the frame as it arrives"; the others are cv::flip codes
constexpr int kNoFlip = -2;

// Translate the flip_mode parameter into the code cv::flip expects
int flip_code_from(const std::string &mode)
{
    if (mode == "none" || mode.empty())
    {
        return kNoFlip;
    }
    if (mode == "horizontal")
    {
        return 1;
    }
    if (mode == "vertical")
    {
        return 0;
    }
    // "180" works from a YAML file, where it is quoted. On the command line
    // -p flip_mode:=180 is parsed as an integer and the node rejects it, so
    // rotate_180 is the spelling that works everywhere.
    if (mode == "rotate_180" || mode == "180" || mode == "both")
    {
        return -1;
    }
    return kNoFlip;
}

// Percent-encode special characters in the user name / password, otherwise the URL is parsed wrong
std::string url_encode(const std::string &value)
{
    static const char *hex = "0123456789ABCDEF";
    std::string out;
    for (unsigned char c : value)
    {
        if (isalnum(c) || c == '-' || c == '_' || c == '.' || c == '~')
        {
            out += static_cast<char>(c);
        }
        else
        {
            out += '%';
            out += hex[c >> 4];
            out += hex[c & 0x0F];
        }
    }
    return out;
}

// Never print the plaintext password in the logs
std::string mask_password(const std::string &url)
{
    const auto at = url.rfind('@');
    const auto scheme = url.find("://");
    if (at == std::string::npos || scheme == std::string::npos)
    {
        return url;
    }
    const auto colon = url.find(':', scheme + 3);
    if (colon == std::string::npos || colon > at)
    {
        return url;
    }
    return url.substr(0, colon + 1) + "****" + url.substr(at);
}

size_t collect_bytes(char *ptr, size_t size, size_t nmemb, void *userdata)
{
    auto *body = static_cast<std::vector<uchar> *>(userdata);
    body->insert(body->end(), ptr, ptr + size * nmemb);
    return size * nmemb;
}

bool has_jpeg_extension(const std::string &path)
{
    const auto dot = path.rfind('.');
    if (dot == std::string::npos)
    {
        return false;
    }
    std::string ext = path.substr(dot + 1);
    std::transform(ext.begin(), ext.end(), ext.begin(), ::tolower);
    return ext == "jpg" || ext == "jpeg";
}
} // namespace

class RtspCameraNode : public rclcpp::Node
{
public:
    RtspCameraNode()
        : Node("hk_camera_rtsp")
    {
        host_ = declare_parameter<std::string>("host", "192.168.1.64");
        port_ = declare_parameter<int>("port", 554);
        username_ = declare_parameter<std::string>("username", "admin");
        password_ = declare_parameter<std::string>("password", "");
        // 101 = main stream (high resolution), 102 = sub stream (lower resolution, less latency)
        channel_ = declare_parameter<int>("channel", 101);
        // When a full URL is given, the host/username/... parameters above are ignored
        rtsp_url_ = declare_parameter<std::string>("rtsp_url", "");
        frame_id_ = declare_parameter<std::string>("frame_id", "hk_camera");
        // Rotate or mirror every frame before publishing, for a camera that is not
        // mounted upright: "none", "horizontal", "vertical", or "rotate_180" for an
        // upside-down mount. Doing this on the camera instead costs no CPU here.
        flip_mode_ = declare_parameter<std::string>("flip_mode", "none");
        flip_code_ = flip_code_from(flip_mode_);
        if (flip_code_ == kNoFlip && flip_mode_ != "none" && !flip_mode_.empty())
        {
            RCLCPP_WARN(get_logger(),
                        "Unknown flip_mode '%s'; expected none, horizontal, vertical or rotate_180. "
                        "Publishing frames unchanged.",
                        flip_mode_.c_str());
        }
        else if (flip_code_ != kNoFlip)
        {
            RCLCPP_INFO(get_logger(), "Flipping every frame: %s", flip_mode_.c_str());
        }
        use_tcp_ = declare_parameter<bool>("use_tcp", true);
        reconnect_delay_s_ = declare_parameter<double>("reconnect_delay", 3.0);
        // Upper bound for the backoff below. Retrying a rejected login every few seconds
        // keeps a camera lockout alive instead of letting it expire, so the wait grows.
        max_reconnect_delay_s_ = declare_parameter<double>("max_reconnect_delay", 60.0);
        // 0 means publish at full speed, following the camera's own frame rate
        publish_rate_ = declare_parameter<double>("publish_rate", 0.0);
        // Scale every frame to output_width x output_height before publishing (after the
        // flip). 0 for either keeps the stream's own size. The camera substream only
        // offers 352x240, 640x480 and 704x480, so any other size is made here.
        output_width_ = declare_parameter<int>("output_width", 0);
        output_height_ = declare_parameter<int>("output_height", 0);
        // false: publish only <topic>/compressed (JPEG encoded here) and never the raw
        // image, which at 640x480 bgr8 and 5 Hz is ~4.6 MB/s over Wi-Fi/Zenoh.
        // take_photo still saves the decoded, uncompressed frame either way.
        publish_raw_ = declare_parameter<bool>("publish_raw", true);
        jpeg_quality_ = std::clamp(static_cast<int>(declare_parameter<int>("jpeg_quality", 80)), 1, 100);
        if (output_width_ > 0 && output_height_ > 0)
        {
            RCLCPP_INFO(get_logger(), "Resizing every frame to %dx%d", output_width_, output_height_);
        }
        // Where take_photo gets its picture. "stream": the newest decoded RTSP frame
        // (published resolution). "isapi": a JPEG snapshot the camera takes at the moment
        // of the request (GET /ISAPI/Streaming/channels/<photo_channel>/picture), full
        // resolution on the main stream 101 and independent of the RTSP pipeline.
        photo_source_ = declare_parameter<std::string>("photo_source", "stream");
        if (photo_source_ != "stream" && photo_source_ != "isapi")
        {
            throw std::invalid_argument("photo_source must be stream or isapi");
        }
        photo_channel_ = declare_parameter<int>("photo_channel", 101);
        http_port_ = declare_parameter<int>("http_port", 80);
        photo_timeout_ = declare_parameter<double>("photo_timeout", 5.0);
        // On an ISAPI failure, save the newest stream frame instead of failing the photo
        photo_fallback_to_stream_ = declare_parameter<bool>("photo_fallback_to_stream", true);
        if (photo_source_ == "isapi")
        {
            curl_global_init(CURL_GLOBAL_DEFAULT);
            RCLCPP_INFO(get_logger(), "take_photo uses ISAPI snapshots of channel %d%s",
                        photo_channel_,
                        photo_fallback_to_stream_ ? " (stream frame on failure)" : "");
        }

        if (rtsp_url_.empty())
        {
            rtsp_url_ = "rtsp://" + url_encode(username_) + ":" + url_encode(password_) +
                        "@" + host_ + ":" + std::to_string(port_) +
                        "/Streaming/Channels/" + std::to_string(channel_);
        }

        // FFMPEG defaults to UDP, which tears the image on packet loss; TCP is more stable
        setenv("OPENCV_FFMPEG_CAPTURE_OPTIONS",
               use_tcp_ ? "rtsp_transport;tcp" : "rtsp_transport;udp", 1);

        if (publish_raw_)
        {
            publisher_ = image_transport::create_publisher(this, "hk_camera/rgb");
        }
        else
        {
            // Same name image_transport would use: resolve (and remap) the base topic,
            // then append /compressed, so remapping hk_camera/rgb still moves it.
            const std::string compressed_topic =
                get_node_topics_interface()->resolve_topic_name("hk_camera/rgb") + "/compressed";
            compressed_publisher_ =
                create_publisher<sensor_msgs::msg::CompressedImage>(compressed_topic, rclcpp::QoS(5));
            RCLCPP_INFO(get_logger(), "Publishing only %s (JPEG quality %d), no raw image",
                        compressed_topic.c_str(), jpeg_quality_);
        }

        // Writes the most recent published frame to disk on demand. The frame is already
        // decoded and flipped here, so a photo costs no extra connection to the camera and
        // matches exactly what hk_camera/rgb showed.
        photo_service_ = create_service<hk_camera_interfaces::srv::TakePhoto>(
            "~/take_photo",
            std::bind(&RtspCameraNode::handle_take_photo, this,
                      std::placeholders::_1, std::placeholders::_2));

        if (publish_rate_ > 0.0)
        {
            publish_period_ = std::chrono::duration<double>(1.0 / publish_rate_);
        }

        RCLCPP_INFO(get_logger(), "RTSP URL: %s", mask_password(rtsp_url_).c_str());
        if (password_.empty())
        {
            RCLCPP_WARN(get_logger(),
                        "The password parameter is empty. HIKVISION network cameras require "
                        "Digest auth, so the connection will fail. Start with password:=<password>.");
        }
    }

    // Blocking main loop: connect -> stream -> reconnect on failure
    void spin()
    {
        cv_bridge::CvImage frame;
        frame.encoding = sensor_msgs::image_encodings::BGR8;
        frame.header.frame_id = frame_id_;

        while (rclcpp::ok())
        {
            if (!capture_.isOpened() && !connect())
            {
                sleep_for_reconnect();
                continue;
            }

            // Read every frame the camera sends, even the ones not published: frames
            // left unread queue up in FFmpeg and the socket, and every later image (and
            // take_photo) would then show the scene seconds late.
            if (!capture_.grab())
            {
                RCLCPP_WARN(get_logger(), "Failed to read a frame, reconnecting...");
                capture_.release();
                last_frame_.release();
                sleep_for_reconnect();
                continue;
            }
            const auto grabbed_at = std::chrono::steady_clock::now();
            if (publish_period_.count() > 0.0 && grabbed_at < next_publish_)
            {
                rclcpp::spin_some(get_node_base_interface());
                continue;
            }
            next_publish_ = std::max(next_publish_ + std::chrono::duration_cast<
                                         std::chrono::steady_clock::duration>(publish_period_),
                                     grabbed_at);

            cv::Mat image;
            if (!capture_.retrieve(image) || image.empty())
            {
                RCLCPP_WARN(get_logger(), "Failed to read a frame, reconnecting...");
                capture_.release();
                // Drop the cached frame so take_photo reports the outage instead of
                // quietly writing a picture from before the stream died
                last_frame_.release();
                sleep_for_reconnect();
                continue;
            }

            if (flip_code_ == kNoFlip)
            {
                frame.image = image;
            }
            else
            {
                // Not done in place: cv::flip does not support aliasing src and dst
                cv::flip(image, flipped_, flip_code_);
                frame.image = flipped_;
            }
            if (output_width_ > 0 && output_height_ > 0 &&
                (frame.image.cols != output_width_ || frame.image.rows != output_height_))
            {
                // INTER_AREA: least aliasing when shrinking; separate buffer, no aliasing
                cv::resize(frame.image, resized_, cv::Size(output_width_, output_height_), 0, 0,
                           cv::INTER_AREA);
                frame.image = resized_;
            }
            frame.header.stamp = now();
            if (publish_raw_)
            {
                publisher_.publish(frame.toImageMsg());
            }
            else if (compressed_publisher_->get_subscription_count() > 0)
            {
                // Encode only while someone listens; take_photo needs no subscriber
                auto msg = std::make_unique<sensor_msgs::msg::CompressedImage>();
                msg->header = frame.header;
                msg->format = "bgr8; jpeg compressed bgr8";
                cv::imencode(".jpg", frame.image, msg->data,
                             {cv::IMWRITE_JPEG_QUALITY, jpeg_quality_});
                compressed_publisher_->publish(std::move(msg));
            }

            // Owned copy: frame.image aliases the capture buffer, flipped_ or resized_, and
            // both are overwritten by the next iteration. The service callback runs on this
            // same thread (inside spin_some, below), so no lock is needed.
            frame.image.copyTo(last_frame_);
            last_frame_stamp_ = frame.header.stamp;

            rclcpp::spin_some(get_node_base_interface());
        }
        capture_.release();
    }

private:
    bool connect()
    {
        RCLCPP_INFO(get_logger(), "Connecting to %s ...", mask_password(rtsp_url_).c_str());
        capture_.open(rtsp_url_, cv::CAP_FFMPEG);
        if (!capture_.isOpened())
        {
            RCLCPP_ERROR(get_logger(),
                         "Connection failed. Check the user name / password, that the camera is "
                         "reachable, and that the channel exists.");
            return false;
        }
        // Keep only the newest frame so latency does not pile up
        capture_.set(cv::CAP_PROP_BUFFERSIZE, 1);
        consecutive_failures_ = 0;
        RCLCPP_INFO(get_logger(), "Connected: %.0fx%.0f @ %.1f fps",
                    capture_.get(cv::CAP_PROP_FRAME_WIDTH),
                    capture_.get(cv::CAP_PROP_FRAME_HEIGHT),
                    capture_.get(cv::CAP_PROP_FPS));
        return true;
    }

    // Wait before the next attempt, backing off exponentially while failures continue.
    // A fixed short interval is actively harmful when the credentials are wrong: HIKVISION
    // cameras lock the client out after a few failed logins, and every further attempt
    // renews that lock, so a brief mistake turns into a permanent lockout.
    void sleep_for_reconnect()
    {
        if (!rclcpp::ok())
        {
            return;
        }

        const double delay = std::min(reconnect_delay_s_ * std::pow(2.0, consecutive_failures_),
                                      max_reconnect_delay_s_);
        ++consecutive_failures_;

        if (consecutive_failures_ == kFailuresBeforeHint)
        {
            RCLCPP_WARN(get_logger(),
                        "%d connection attempts failed in a row. If this is an authentication "
                        "error, the camera has probably locked this host out; check with "
                        "curl --digest -u <user>:<password> http://%s/ISAPI/Security/userCheck "
                        "and stop this node while the lock lasts.",
                        consecutive_failures_, host_.c_str());
        }

        RCLCPP_INFO(get_logger(), "Retrying in %.1fs ...", delay);
        // Slice the wait so service calls are still answered while the stream is down.
        // The backoff reaches a minute, and a take_photo client should be told the stream
        // is gone rather than blocking until the camera comes back.
        const auto deadline = std::chrono::steady_clock::now() +
                              std::chrono::milliseconds(static_cast<int>(delay * 1000));
        while (rclcpp::ok() && std::chrono::steady_clock::now() < deadline)
        {
            rclcpp::spin_some(get_node_base_interface());
            rclcpp::sleep_for(std::chrono::milliseconds(100));
        }
    }

    void handle_take_photo(
        const std::shared_ptr<hk_camera_interfaces::srv::TakePhoto::Request> request,
        std::shared_ptr<hk_camera_interfaces::srv::TakePhoto::Response> response)
    {
        const std::string &path = request->save_path;

        if (path.empty())
        {
            response->success = false;
            response->message = "save_path is empty.";
            RCLCPP_ERROR(get_logger(), "%s", response->message.c_str());
            return;
        }

        if (photo_source_ == "isapi")
        {
            std::string error;
            if (take_isapi_photo(path, *response, error))
            {
                return;
            }
            if (!photo_fallback_to_stream_)
            {
                response->success = false;
                response->message = "ISAPI snapshot failed: " + error;
                RCLCPP_ERROR(get_logger(), "take_photo failed: %s", response->message.c_str());
                return;
            }
            RCLCPP_WARN(get_logger(), "ISAPI snapshot failed (%s); saving the stream frame",
                        error.c_str());
        }

        if (last_frame_.empty())
        {
            response->success = false;
            response->message = capture_.isOpened()
                                    ? "No frame received from the camera yet."
                                    : "The camera stream is disconnected.";
            RCLCPP_ERROR(get_logger(), "take_photo failed: %s", response->message.c_str());
            return;
        }

        // imwrite returns false for an unwritable path and throws for an extension it has
        // no encoder for, so both have to be handled to avoid reporting a success that
        // left nothing on disk
        bool written = false;
        try
        {
            written = cv::imwrite(path, last_frame_);
        }
        catch (const cv::Exception &e)
        {
            response->success = false;
            response->message = "Could not encode the image for '" + path + "': " + e.what();
            RCLCPP_ERROR(get_logger(), "take_photo failed: %s", response->message.c_str());
            return;
        }

        if (!written)
        {
            response->success = false;
            response->message = "Could not write '" + path +
                                "'. Check that the directory exists and is writable.";
            RCLCPP_ERROR(get_logger(), "take_photo failed: %s", response->message.c_str());
            return;
        }

        response->success = true;
        response->message = "Image saved to " + path;
        response->stamp = last_frame_stamp_;
        RCLCPP_INFO(get_logger(), "Photo (%dx%d, captured at %.3fs) saved to %s",
                    last_frame_.cols, last_frame_.rows,
                    rclcpp::Time(last_frame_stamp_).seconds(), path.c_str());
    }

    // Ask the camera for a fresh JPEG and save it. Returns false with the reason in
    // error, leaving response untouched, so the caller can fall back to the stream.
    bool take_isapi_photo(const std::string &path,
                          hk_camera_interfaces::srv::TakePhoto::Response &response,
                          std::string &error)
    {
        const std::string url = "http://" + host_ + ":" + std::to_string(http_port_) +
                                "/ISAPI/Streaming/channels/" + std::to_string(photo_channel_) +
                                "/picture";
        CURL *curl = curl_easy_init();
        if (curl == nullptr)
        {
            error = "curl initialization failed";
            return false;
        }
        std::vector<uchar> body;
        const auto requested = now();
        curl_easy_setopt(curl, CURLOPT_URL, url.c_str());
        curl_easy_setopt(curl, CURLOPT_HTTPGET, 1L);
        curl_easy_setopt(curl, CURLOPT_HTTPAUTH, CURLAUTH_ANY);
        curl_easy_setopt(curl, CURLOPT_USERNAME, username_.c_str());
        curl_easy_setopt(curl, CURLOPT_PASSWORD, password_.c_str());
        curl_easy_setopt(curl, CURLOPT_TIMEOUT_MS, static_cast<long>(photo_timeout_ * 1000));
        curl_easy_setopt(curl, CURLOPT_WRITEFUNCTION, collect_bytes);
        curl_easy_setopt(curl, CURLOPT_WRITEDATA, &body);
        const CURLcode code = curl_easy_perform(curl);
        long status = 0;
        curl_easy_getinfo(curl, CURLINFO_RESPONSE_CODE, &status);
        curl_easy_cleanup(curl);
        if (code != CURLE_OK)
        {
            error = curl_easy_strerror(code);
            return false;
        }
        if (status != 200 || body.size() < 4 || body[0] != 0xFF || body[1] != 0xD8)
        {
            error = "HTTP " + std::to_string(status) + ", " + std::to_string(body.size()) +
                    " bytes, not a JPEG";
            return false;
        }

        cv::Mat image = cv::imdecode(body, cv::IMREAD_COLOR);
        if (image.empty())
        {
            error = "the camera JPEG could not be decoded";
            return false;
        }
        bool written = false;
        try
        {
            if (flip_code_ == kNoFlip && has_jpeg_extension(path))
            {
                // Keep the camera's own JPEG: no second compression
                FILE *file = std::fopen(path.c_str(), "wb");
                if (file != nullptr)
                {
                    written = std::fwrite(body.data(), 1, body.size(), file) == body.size();
                    written = (std::fclose(file) == 0) && written;
                }
            }
            else
            {
                if (flip_code_ != kNoFlip)
                {
                    cv::Mat flipped;
                    cv::flip(image, flipped, flip_code_);
                    image = flipped;
                }
                written = cv::imwrite(path, image);
            }
        }
        catch (const cv::Exception &e)
        {
            error = std::string("could not encode the image: ") + e.what();
            return false;
        }
        if (!written)
        {
            error = "could not write '" + path + "'";
            return false;
        }
        response.success = true;
        response.message = "Image saved to " + path;
        response.stamp = requested;
        RCLCPP_INFO(get_logger(), "Photo (ISAPI snapshot %dx%d, requested at %.3fs) saved to %s",
                    image.cols, image.rows, requested.seconds(), path.c_str());
        return true;
    }

    std::string host_;
    int port_;
    std::string username_;
    std::string password_;
    int channel_;
    std::string rtsp_url_;
    std::string frame_id_;
    std::string flip_mode_;
    int flip_code_{kNoFlip};
    bool use_tcp_;
    double reconnect_delay_s_;
    double max_reconnect_delay_s_;
    double publish_rate_;
    int output_width_{0};
    int output_height_{0};
    bool publish_raw_{true};
    int jpeg_quality_{80};
    int consecutive_failures_{0};

    cv::VideoCapture capture_;
    cv::Mat flipped_;
    cv::Mat resized_;
    // Most recently published frame, kept for the take_photo service. Empty until the
    // first frame arrives and released again whenever the stream drops.
    cv::Mat last_frame_;
    builtin_interfaces::msg::Time last_frame_stamp_;
    image_transport::Publisher publisher_;
    rclcpp::Publisher<sensor_msgs::msg::CompressedImage>::SharedPtr compressed_publisher_;
    rclcpp::Service<hk_camera_interfaces::srv::TakePhoto>::SharedPtr photo_service_;
    std::chrono::duration<double> publish_period_{0.0};
    std::chrono::steady_clock::time_point next_publish_{};
    std::string photo_source_;
    int photo_channel_{101};
    int http_port_{80};
    double photo_timeout_{5.0};
    bool photo_fallback_to_stream_{true};
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<RtspCameraNode>();
    node->spin();
    rclcpp::shutdown();
    return 0;
}
