// PTZ (pan-tilt-zoom) control node for HIKVISION network cameras (IP cameras).
//
// Commands are sent over HIKVISION ISAPI (HTTP + Digest auth), which is an independent
// connection from the RTSP video stream. Industrial cameras (MV-CS / MV-CA and similar)
// have no gimbal, so this node only applies to network cameras.
//
// Topics:
//   ~/cmd_vel      geometry_msgs/Twist    continuous motion: angular.z=pan, angular.y=tilt, linear.x=zoom
//   ~/goto_preset  std_msgs/Int32         move to a stored preset
//   ~/absolute     geometry_msgs/Vector3  absolute position: x=azimuth (deg), y=elevation (deg), z=zoom
//   pan_camera_cmd   std_msgs/Float64     joint setpoint for pan_joint (rad), as the fleet sends it
//   tilt_camera_cmd  std_msgs/Float64     joint setpoint for tilt_joint (rad)
//   zoom_camera_cmd  std_msgs/Float64     optical zoom factor (1.0 = no magnification), sent
//                                         with the joint setpoints; converted to ISAPI units
//   ~/joint_states   sensor_msgs/JointState  (published) pan_joint/tilt_joint read back from the camera
//   home_on_drive_topic geometry_msgs/Twist (optional) base drive command; the first motion
//                    after an aimed (non-home pan/tilt or zoom) joint target sends the PTZ home
//
// The joint topics speak the same joint space as the simulated robot model, so the fleet
// and the robot controller drive and check the real gimbal exactly as they do in
// simulation. ptz_geometry.hpp maps that space onto ISAPI positions.

#include <algorithm>
#include <cmath>
#include <chrono>
#include <optional>
#include <string>

#include "curl/curl.h"
#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/vector3.hpp"
#include "geometry_msgs/msg/vector3_stamped.hpp"
#include "ptz_geometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/float64.hpp"
#include "std_msgs/msg/int32.hpp"
#include "std_srvs/srv/trigger.hpp"

using namespace std::chrono_literals;

namespace
{
// The ISAPI speed range is -100 ~ 100
constexpr int kSpeedLimit = 100;

// Map the normalized -1.0~1.0 input onto the ISAPI speed range and clamp it
int to_isapi_speed(double normalized, double scale)
{
    const double value = std::round(normalized * scale * kSpeedLimit);
    return static_cast<int>(std::clamp(value, -1.0 * kSpeedLimit, 1.0 * kSpeedLimit));
}

// The XML the camera returns is only interesting on failure; discard it otherwise
size_t collect_response(char *ptr, size_t size, size_t nmemb, void *userdata)
{
    auto *body = static_cast<std::string *>(userdata);
    body->append(ptr, size * nmemb);
    return size * nmemb;
}
} // namespace

class PtzNode : public rclcpp::Node
{
public:
    PtzNode()
        : Node("hk_camera_ptz")
    {
        host_ = declare_parameter<std::string>("host", "192.168.1.64");
        port_ = declare_parameter<int>("port", 80);
        username_ = declare_parameter<std::string>("username", "admin");
        password_ = declare_parameter<std::string>("password", "");
        // ISAPI PTZ channel number, normally 1 (not the 101/102 RTSP stream number)
        channel_ = declare_parameter<int>("channel", 1);
        pan_scale_ = declare_parameter<double>("pan_scale", 1.0);
        tilt_scale_ = declare_parameter<double>("tilt_scale", 1.0);
        zoom_scale_ = declare_parameter<double>("zoom_scale", 1.0);
        // Stop automatically when no new cmd_vel arrives within this time, so the gimbal
        // does not keep spinning if the teleop side goes away
        command_timeout_ = declare_parameter<double>("command_timeout", 0.5);
        http_timeout_ = declare_parameter<double>("http_timeout", 2.0);

        // Joint-space bridge. Empty topic names disable it.
        pan_cmd_topic_ = declare_parameter<std::string>("pan_cmd_topic", "pan_camera_cmd");
        tilt_cmd_topic_ = declare_parameter<std::string>("tilt_cmd_topic", "tilt_camera_cmd");
        // Optical zoom factor for the joint bridge. Empty disables it.
        zoom_cmd_topic_ = declare_parameter<std::string>("zoom_cmd_topic", "zoom_camera_cmd");
        pan_joint_name_ = declare_parameter<std::string>("pan_joint_name", "pan_joint");
        tilt_joint_name_ = declare_parameter<std::string>("tilt_joint_name", "tilt_joint");
        // Keep older camera deployments opt-in. Scout's tested DS-2DE2A404IW-DE3
        // must select extended to avoid legacy absolute requests changing zoom.
        joint_absolute_api_ = declare_parameter<std::string>("joint_absolute_api", "legacy");
        if (joint_absolute_api_ != "legacy" && joint_absolute_api_ != "extended")
        {
            throw std::invalid_argument("joint_absolute_api must be legacy or extended");
        }
        // How the joints relate to ISAPI azimuth/elevation on this mount; calibrate on
        // the robot (see ptz_geometry.hpp)
        mapping_.pan_sign = declare_parameter<double>("pan_sign", 1.0);
        mapping_.pan_offset_deg = declare_parameter<double>("pan_offset_deg", 0.0);
        mapping_.tilt_sign = declare_parameter<double>("tilt_sign", 1.0);
        mapping_.tilt_offset_deg = declare_parameter<double>("tilt_offset_deg", 0.0);
        mapping_.limits.pan_min_deg = declare_parameter<double>("pan_min_deg", 0.0);
        mapping_.limits.pan_max_deg = declare_parameter<double>("pan_max_deg", 360.0);
        mapping_.limits.tilt_min_deg = declare_parameter<double>("tilt_min_deg", -90.0);
        mapping_.limits.tilt_max_deg = declare_parameter<double>("tilt_max_deg", 90.0);
        mapping_.limits.zoom_min = declare_parameter<double>("zoom_min", 0.1);
        mapping_.limits.zoom_max = declare_parameter<double>("zoom_max", 100.0);
        home_pan_rad_ = declare_parameter<double>("home_pan_rad", 0.0);
        home_tilt_rad_ = declare_parameter<double>("home_tilt_rad", 0.0);
        home_zoom_ = declare_parameter<double>("home_zoom", 1.0);
        // Queue one home move as soon as the first fresh position/zoom feedback
        // arrives after this node starts. Needs the extended API and status polling.
        auto_home_pending_ = declare_parameter<bool>("auto_home_on_start", false);
        if (auto_home_pending_ && joint_absolute_api_ != "extended")
        {
            throw std::invalid_argument("auto_home_on_start requires joint_absolute_api extended");
        }
        // Return home when the robot drives off after an aimed inspection. Empty disables
        // it. Armed by any joint target off home (fleet pan/tilt or zoom, joint_absolute),
        // fired once by the first drive command above the thresholds on this Twist topic.
        home_on_drive_topic_ = declare_parameter<std::string>("home_on_drive_topic", "");
        home_on_drive_linear_ = declare_parameter<double>("home_on_drive_linear", 0.05);
        home_on_drive_angular_ = declare_parameter<double>("home_on_drive_angular", 0.1);
        if (!home_on_drive_topic_.empty() && joint_absolute_api_ != "extended")
        {
            throw std::invalid_argument("home_on_drive_topic requires joint_absolute_api extended");
        }
        // Position feedback: how often to ask the camera where it is. 0 disables it.
        status_rate_ = declare_parameter<double>("status_rate", 5.0);
        joint_states_topic_ =
            declare_parameter<std::string>("joint_states_topic", "~/joint_states");

        base_url_ = "http://" + host_ + ":" + std::to_string(port_) +
                    "/ISAPI/PTZCtrl/channels/" + std::to_string(channel_);

        curl_global_init(CURL_GLOBAL_DEFAULT);
        curl_ = curl_easy_init();
        if (curl_ == nullptr)
        {
            RCLCPP_FATAL(get_logger(), "curl initialization failed");
            throw std::runtime_error("curl_easy_init failed");
        }

        cmd_vel_sub_ = create_subscription<geometry_msgs::msg::Twist>(
            "~/cmd_vel", 10,
            [this](const geometry_msgs::msg::Twist::SharedPtr msg) { on_cmd_vel(*msg); });
        preset_sub_ = create_subscription<std_msgs::msg::Int32>(
            "~/goto_preset", 10,
            [this](const std_msgs::msg::Int32::SharedPtr msg) { on_goto_preset(*msg); });
        absolute_sub_ = create_subscription<geometry_msgs::msg::Vector3>(
            "~/absolute", 10,
            [this](const geometry_msgs::msg::Vector3::SharedPtr msg) { on_absolute(*msg); });
        // Atomic inspection return: joint radians in x/y and direct zoom in z.
        joint_absolute_sub_ = create_subscription<geometry_msgs::msg::Vector3>(
            "~/joint_absolute", 10,
            [this](const geometry_msgs::msg::Vector3::SharedPtr msg) { on_joint_absolute(*msg); });

        if (command_timeout_ > 0.0)
        {
            watchdog_ = create_wall_timer(100ms, [this] { check_timeout(); });
        }

        if (!pan_cmd_topic_.empty() && !tilt_cmd_topic_.empty())
        {
            pan_cmd_sub_ = create_subscription<std_msgs::msg::Float64>(
                pan_cmd_topic_, 10,
                [this](const std_msgs::msg::Float64::SharedPtr msg) { on_joint_cmd(pan_target_, *msg); });
            tilt_cmd_sub_ = create_subscription<std_msgs::msg::Float64>(
                tilt_cmd_topic_, 10,
                [this](const std_msgs::msg::Float64::SharedPtr msg) { on_joint_cmd(tilt_target_, *msg); });
            if (!zoom_cmd_topic_.empty())
            {
                zoom_cmd_sub_ = create_subscription<std_msgs::msg::Float64>(
                    zoom_cmd_topic_, 10,
                    [this](const std_msgs::msg::Float64::SharedPtr msg) { on_zoom_cmd(*msg); });
            }
            // The fleet publishes pan and tilt as two messages; collecting them for one
            // cycle sends a single absolute move instead of two
            bridge_timer_ = create_wall_timer(50ms, [this] { send_joint_target(); });
        }
        else if (joint_absolute_api_ == "extended")
        {
            bridge_timer_ = create_wall_timer(50ms, [this] { send_joint_target(); });
        }
        if (!home_on_drive_topic_.empty())
        {
            drive_sub_ = create_subscription<geometry_msgs::msg::Twist>(
                home_on_drive_topic_, 10,
                [this](const geometry_msgs::msg::Twist::SharedPtr msg) { on_drive(*msg); });
        }
        return_home_service_ = create_service<std_srvs::srv::Trigger>(
            "~/return_home", [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
                                     std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
                response->success = queue_home(response->message);
            });

        if (status_rate_ > 0.0)
        {
            joint_state_pub_ =
                create_publisher<sensor_msgs::msg::JointState>(joint_states_topic_, 10);
            joint_position_pub_ = create_publisher<geometry_msgs::msg::Vector3Stamped>(
                "~/joint_position", 10);
            status_timer_ = create_wall_timer(
                std::chrono::duration<double>(1.0 / status_rate_), [this] { poll_status(); });
        }

        if (auto_home_pending_ && status_rate_ <= 0.0)
        {
            throw std::invalid_argument("auto_home_on_start requires status_rate > 0");
        }

        RCLCPP_INFO(get_logger(), "PTZ control endpoint: %s", base_url_.c_str());
        RCLCPP_INFO(get_logger(),
                    "Joint bridge: %s / %s -> %s, %s (pan_sign %.0f, pan_offset %.1f deg, "
                    "tilt_sign %.0f, tilt_offset %.1f deg); feedback %s at %.1f Hz",
                    pan_cmd_topic_.empty() ? "off" : pan_cmd_topic_.c_str(),
                    tilt_cmd_topic_.empty() ? "off" : tilt_cmd_topic_.c_str(),
                    pan_joint_name_.c_str(), tilt_joint_name_.c_str(), mapping_.pan_sign,
                    mapping_.pan_offset_deg, mapping_.tilt_sign, mapping_.tilt_offset_deg,
                    status_rate_ > 0.0 ? joint_states_topic_.c_str() : "off", status_rate_);
        if (password_.empty())
        {
            RCLCPP_WARN(get_logger(),
                        "The password parameter is empty. ISAPI requires Digest auth, so every "
                        "command will return 401. Start with password:=<password>.");
        }
    }

    ~PtzNode() override
    {
        // Always stop before exiting, otherwise the gimbal keeps the last commanded speed
        if (moving_)
        {
            send_continuous(0, 0, 0);
        }
        if (curl_ != nullptr)
        {
            curl_easy_cleanup(curl_);
        }
        curl_global_cleanup();
    }

private:
    // Queue the saved home pose as one atomic absoluteEx move. Returns false, with
    // the reason in message, when the move cannot be sent safely.
    bool queue_home(std::string &message)
    {
        if (joint_absolute_api_ != "extended" || !fresh_position())
        {
            message = "extended API and fresh position/zoom feedback are required";
            return false;
        }
        hk_camera::IsapiPosition target;
        try
        {
            target = hk_camera::joints_to_isapi({home_pan_rad_, home_tilt_rad_}, mapping_, home_zoom_);
        }
        catch (const std::exception &error)
        {
            message = error.what();
            return false;
        }
        if (!hk_camera::pan_path_is_safe(measured_->azimuth_deg, target.azimuth_deg,
                                         mapping_.limits))
        {
            message = "home pan path crosses the camera wrap gap";
            return false;
        }
        pan_target_ = home_pan_rad_;
        tilt_target_ = home_tilt_rad_;
        target_zoom_ = home_zoom_;
        // Home also ends an inspection zoom: later joint moves keep home_zoom, not the
        // zoom the last pan_tilt_inspection asked for.
        commanded_zoom_ = home_zoom_;
        target_pending_ = true;
        message = "home target accepted; monitor stamped joint_position for arrival";
        return true;
    }

    void on_drive(const geometry_msgs::msg::Twist &msg)
    {
        if (!home_on_drive_armed_)
        {
            return;
        }
        const double linear = std::hypot(msg.linear.x, msg.linear.y);
        if (linear < home_on_drive_linear_ && std::abs(msg.angular.z) < home_on_drive_angular_)
        {
            return;
        }
        std::string message;
        if (queue_home(message))
        {
            home_on_drive_armed_ = false;
            RCLCPP_INFO(get_logger(), "Robot is driving: returning the PTZ home");
        }
        else
        {
            // Stay armed and retry on the next drive command
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                                 "Robot is driving but the PTZ home was refused: %s",
                                 message.c_str());
        }
    }

    bool is_home(const hk_camera::JointPosition &joints) const
    {
        constexpr double kTolerance = 0.02;
        return std::abs(std::remainder(joints.pan_rad - home_pan_rad_, 2.0 * M_PI)) < kTolerance &&
               std::abs(joints.tilt_rad - home_tilt_rad_) < kTolerance;
    }

    void on_cmd_vel(const geometry_msgs::msg::Twist &msg)
    {
        // Positive means pan right and tilt up, matching the ISAPI sign convention
        const int pan = to_isapi_speed(msg.angular.z, pan_scale_);
        const int tilt = to_isapi_speed(msg.angular.y, tilt_scale_);
        const int zoom = to_isapi_speed(msg.linear.x, zoom_scale_);

        last_cmd_time_ = now();
        if (zoom != 0)
        {
            commanded_zoom_.reset();
        }

        // Teleop-style nodes resend the same command at a fixed rate. ISAPI continuous
        // motion latches until a stop is sent, so resending only wastes HTTP round-trips.
        if (pan == last_pan_ && tilt == last_tilt_ && zoom == last_zoom_)
        {
            return;
        }
        send_continuous(pan, tilt, zoom);
    }

    void on_goto_preset(const std_msgs::msg::Int32 &msg)
    {
        const std::string url = base_url_ + "/presets/" + std::to_string(msg.data) + "/goto";
        if (put(url, ""))
        {
            RCLCPP_INFO(get_logger(), "Moving to preset %d", msg.data);
        }
    }

    void on_absolute(const geometry_msgs::msg::Vector3 &msg)
    {
        if (!std::isfinite(msg.x) || !std::isfinite(msg.y) ||
            !std::isfinite(msg.z) || msg.z <= 0.0)
        {
            RCLCPP_ERROR(get_logger(), "Ignoring invalid absolute PTZ target");
            return;
        }
        if (joint_absolute_api_ == "extended")
        {
            const hk_camera::IsapiPosition position{hk_camera::wrap_360(msg.x), msg.y, msg.z};
            if (!fresh_position() || !hk_camera::valid_isapi_position(position, mapping_.limits) ||
                !hk_camera::pan_path_is_safe(measured_->azimuth_deg, position.azimuth_deg,
                                             mapping_.limits))
            {
                RCLCPP_ERROR(get_logger(),
                             "Ignoring raw PTZ target: fresh feedback, capability limits and a safe pan path are required");
                return;
            }
            put(base_url_ + "/absoluteEx", hk_camera::absolute_ex_body(position));
            return;
        }
        // ISAPI works in units of 0.1 degrees: azimuth 0~3600, elevation -900~900
        const int azimuth = static_cast<int>(std::lround(std::fmod(msg.x, 360.0) * 10.0));
        const int elevation =
            static_cast<int>(std::clamp(std::lround(msg.y * 10.0), -900L, 900L));
        // Zoom is 1~1000; the message carries a multiplier, so 1.0x maps to 10
        const int zoom = static_cast<int>(std::clamp(std::lround(msg.z * 10.0), 10L, 1000L));

        const std::string body =
            "<?xml version=\"1.0\" encoding=\"UTF-8\"?>"
            "<PTZData><AbsoluteHigh>"
            "<elevation>" + std::to_string(elevation) + "</elevation>"
            "<azimuth>" + std::to_string(azimuth < 0 ? azimuth + 3600 : azimuth) + "</azimuth>"
            "<absoluteZoom>" + std::to_string(zoom) + "</absoluteZoom>"
            "</AbsoluteHigh></PTZData>";

        if (put(base_url_ + "/absolute", body))
        {
            RCLCPP_INFO(get_logger(), "Absolute move: azimuth %.1f deg, elevation %.1f deg, zoom %.1fx",
                        msg.x, msg.y, msg.z);
        }
    }

    void on_joint_cmd(std::optional<double> &target, const std_msgs::msg::Float64 &msg)
    {
        if (!std::isfinite(msg.data))
        {
            RCLCPP_ERROR(get_logger(), "Ignoring nonfinite PTZ joint target");
            return;
        }
        target = msg.data;
        target_pending_ = true;
    }

    // Zoom of an inspection task, as an optical zoom factor. It is clamped to this
    // camera's zoom_min/zoom_max and kept for the following joint moves, so a pan or
    // tilt setpoint arriving in a later bridge cycle does not undo it while the lens
    // is still travelling (the readback lags the command).
    void on_zoom_cmd(const std_msgs::msg::Float64 &msg)
    {
        if (!std::isfinite(msg.data) || msg.data <= 0.0)
        {
            RCLCPP_ERROR(get_logger(), "Ignoring invalid PTZ zoom target %f", msg.data);
            return;
        }
        const double zoom =
            hk_camera::clamp_zoom(msg.data, mapping_.limits.zoom_min, mapping_.limits.zoom_max);
        if (zoom != msg.data)
        {
            RCLCPP_WARN(get_logger(), "Zoom %.2fx clamped to %.2fx (zoom_min %.2f, zoom_max %.2f)",
                        msg.data, zoom, mapping_.limits.zoom_min, mapping_.limits.zoom_max);
        }
        target_zoom_ = zoom;
        commanded_zoom_ = zoom;
        target_pending_ = true;
    }

    bool fresh_position() const
    {
        if (!measured_ || !measured_at_ || !std::isfinite(measured_->zoom) || measured_->zoom <= 0.0)
        {
            return false;
        }
        const double age = now().seconds() - *measured_at_;
        return age >= 0.0 && age <= 1.0;
    }

    void on_joint_absolute(const geometry_msgs::msg::Vector3 &msg)
    {
        if (joint_absolute_api_ != "extended" || !fresh_position() ||
            !std::isfinite(msg.x) || !std::isfinite(msg.y) ||
            !std::isfinite(msg.z) || msg.z <= 0.0)
        {
            RCLCPP_ERROR(get_logger(),
                         "Atomic PTZ return refused: extended API, fresh feedback and valid target required");
            return;
        }
        // Replace both cached axes together; a previous split target must not
        // overwrite this return on the next bridge-timer cycle.
        pan_target_ = msg.x;
        tilt_target_ = msg.y;
        target_zoom_ = msg.z;
        commanded_zoom_ = msg.z;
        target_pending_ = true;
    }

    // Send the latest joint setpoints as one absolute move. An axis the fleet has not
    // commanded yet stays where the camera reports it; without a report the move waits.
    void send_joint_target()
    {
        if (!target_pending_)
        {
            return;
        }
        if (joint_absolute_api_ == "extended" && !fresh_position())
        {
            // Never invent a zoom or replay this target after an eventual reconnect.
            target_pending_ = false;
            RCLCPP_ERROR(get_logger(), "PTZ move refused: fresh position/zoom feedback required");
            return;
        }
        hk_camera::JointPosition joints;
        if (pan_target_)
        {
            joints.pan_rad = *pan_target_;
        }
        else if (measured_)
        {
            joints.pan_rad = hk_camera::isapi_to_joints(*measured_, mapping_).pan_rad;
        }
        else
        {
            return;
        }
        if (tilt_target_)
        {
            joints.tilt_rad = *tilt_target_;
        }
        else if (measured_)
        {
            joints.tilt_rad = hk_camera::isapi_to_joints(*measured_, mapping_).tilt_rad;
        }
        else
        {
            return;
        }
        target_pending_ = false;

        // absoluteZoom is required in the request: use the zoom asked for now, else the
        // last one commanded through the bridge, else keep the zoom the camera is at.
        // Clamped so a zoom read back past zoom_max (teleop digital zoom) cannot make
        // joints_to_isapi refuse the whole pan/tilt move.
        const double zoom = hk_camera::clamp_zoom(
            target_zoom_.value_or(commanded_zoom_.value_or(measured_ ? measured_->zoom : 1.0)),
            mapping_.limits.zoom_min, mapping_.limits.zoom_max);
        hk_camera::IsapiPosition position;
        try
        {
            position = hk_camera::joints_to_isapi(joints, mapping_, zoom);
        }
        catch (const std::exception &error)
        {
            RCLCPP_ERROR(get_logger(), "PTZ move refused: %s", error.what());
            return;
        }
        const bool extended = joint_absolute_api_ == "extended";
        if (extended && !hk_camera::pan_path_is_safe(measured_->azimuth_deg,
                                                     position.azimuth_deg, mapping_.limits))
        {
            RCLCPP_ERROR(get_logger(), "PTZ move refused: pan path crosses camera wrap gap");
            return;
        }
        const std::string endpoint = extended ? "/absoluteEx" : "/absolute";
        const std::string body = extended ? hk_camera::absolute_ex_body(position)
                                          : absolute_body(position);
        target_zoom_.reset();
        if (put(base_url_ + endpoint, body))
        {
            if (!home_on_drive_topic_.empty())
            {
                home_on_drive_armed_ =
                    !is_home(joints) || std::abs(position.zoom - home_zoom_) > 0.05;
            }
            RCLCPP_INFO(get_logger(),
                        "Joint move: pan %.3f rad, tilt %.3f rad -> azimuth %.1f deg, "
                        "elevation %.1f deg, zoom %.1fx",
                        joints.pan_rad, joints.tilt_rad, position.azimuth_deg,
                        position.elevation_deg, position.zoom);
        }
    }

    // Ask the camera where it is and publish that as joint positions
    void poll_status()
    {
        std::string response;
        const long status = perform("GET", base_url_ + "/status", "", response);
        if (status != 200)
        {
            if (status < 0)
            {
                RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                                     "PTZ status transport failed: %s; check camera host, "
                                     "power and network; no joint feedback",
                                     response.c_str());
            }
            else
            {
                RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                                     "PTZ status request failed (HTTP %ld); "
                                     "check camera credentials and ISAPI access; no joint feedback",
                                     status);
            }
            return;
        }
        const auto position = hk_camera::parse_ptz_status(
            response, joint_absolute_api_ == "extended");
        if (!position)
        {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                                 "Could not read AbsoluteHigh from the PTZ status: %s",
                                 response.c_str());
            return;
        }
        if (joint_absolute_api_ == "extended" &&
            !hk_camera::valid_isapi_position(*position, mapping_.limits))
        {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                                 "PTZ status is outside configured camera limits");
            return;
        }
        measured_ = *position;
        measured_at_ = now().seconds();
        const auto joints = hk_camera::isapi_to_joints(*position, mapping_);

        sensor_msgs::msg::JointState msg;
        msg.header.stamp = now();
        msg.name = {pan_joint_name_, tilt_joint_name_};
        msg.position = {joints.pan_rad, joints.tilt_rad};
        joint_state_pub_->publish(msg);
        geometry_msgs::msg::Vector3Stamped position_msg;
        position_msg.header.stamp = msg.header.stamp;
        position_msg.vector.x = joints.pan_rad;
        position_msg.vector.y = joints.tilt_rad;
        position_msg.vector.z = position->zoom;
        joint_position_pub_->publish(position_msg);

        if (auto_home_pending_)
        {
            // One attempt only: never keep retrying or re-home after a reconnect.
            auto_home_pending_ = false;
            std::string message;
            if (queue_home(message))
            {
                RCLCPP_INFO(get_logger(), "Startup home: pan %.3f rad, tilt %.3f rad, zoom %.1f",
                            home_pan_rad_, home_tilt_rad_, home_zoom_);
            }
            else
            {
                RCLCPP_ERROR(get_logger(), "Startup home refused: %s", message.c_str());
            }
        }
    }

    static std::string absolute_body(const hk_camera::IsapiPosition &position)
    {
        // ISAPI works in units of 0.1 degrees: azimuth 0~3600, elevation -900~900;
        // zoom is 1~1000 for a 0.1x~100x multiplier
        const long azimuth = std::lround(position.azimuth_deg * 10.0) % 3600;
        const long elevation = std::clamp(std::lround(position.elevation_deg * 10.0), -900L, 900L);
        const long zoom = hk_camera::legacy_absolute_zoom(position.zoom);
        return "<?xml version=\"1.0\" encoding=\"UTF-8\"?>"
               "<PTZData><AbsoluteHigh>"
               "<elevation>" + std::to_string(elevation) + "</elevation>"
               "<azimuth>" + std::to_string(azimuth) + "</azimuth>"
               "<absoluteZoom>" + std::to_string(zoom) + "</absoluteZoom>"
               "</AbsoluteHigh></PTZData>";
    }

    // Stop automatically when no new command has arrived for a while
    void check_timeout()
    {
        if (!moving_)
        {
            return;
        }
        if ((now() - last_cmd_time_).seconds() < command_timeout_)
        {
            return;
        }
        RCLCPP_WARN(get_logger(), "No cmd_vel for %.1fs, stopping the gimbal", command_timeout_);
        send_continuous(0, 0, 0);
    }

    void send_continuous(int pan, int tilt, int zoom)
    {
        const std::string body =
            "<?xml version=\"1.0\" encoding=\"UTF-8\"?>"
            "<PTZData>"
            "<pan>" + std::to_string(pan) + "</pan>"
            "<tilt>" + std::to_string(tilt) + "</tilt>"
            "<zoom>" + std::to_string(zoom) + "</zoom>"
            "</PTZData>";

        if (!put(base_url_ + "/continuous", body))
        {
            return;
        }
        last_pan_ = pan;
        last_tilt_ = tilt;
        last_zoom_ = zoom;
        moving_ = (pan != 0 || tilt != 0 || zoom != 0);
        RCLCPP_DEBUG(get_logger(), "pan=%d tilt=%d zoom=%d", pan, tilt, zoom);
    }

    bool put(const std::string &url, const std::string &body)
    {
        std::string response;
        const long status = perform("PUT", url, body, response);
        if (status < 0)
        {
            RCLCPP_ERROR(get_logger(), "Request to %s failed: %s", url.c_str(), response.c_str());
            return false;
        }
        if (status != 200)
        {
            RCLCPP_ERROR(get_logger(), "Camera returned HTTP %ld: %s", status, response.c_str());
            return false;
        }
        return true;
    }

    // One ISAPI request. Returns the HTTP status, or -1 when the request did not complete
    // (response then holds curl's error).
    long perform(const char *method, const std::string &url, const std::string &body,
                 std::string &response)
    {
        curl_slist *headers = curl_slist_append(nullptr, "Content-Type: application/xml");

        curl_easy_reset(curl_);
        curl_easy_setopt(curl_, CURLOPT_URL, url.c_str());
        if (std::string(method) == "GET")
        {
            curl_easy_setopt(curl_, CURLOPT_HTTPGET, 1L);
        }
        else
        {
            curl_easy_setopt(curl_, CURLOPT_CUSTOMREQUEST, method);
            curl_easy_setopt(curl_, CURLOPT_POSTFIELDS, body.c_str());
            curl_easy_setopt(curl_, CURLOPT_POSTFIELDSIZE, static_cast<long>(body.size()));
        }
        curl_easy_setopt(curl_, CURLOPT_HTTPHEADER, headers);
        // HIKVISION defaults to Digest; some older firmware only supports Basic, so let
        // curl negotiate the scheme itself
        curl_easy_setopt(curl_, CURLOPT_HTTPAUTH, CURLAUTH_ANY);
        curl_easy_setopt(curl_, CURLOPT_USERNAME, username_.c_str());
        curl_easy_setopt(curl_, CURLOPT_PASSWORD, password_.c_str());
        curl_easy_setopt(curl_, CURLOPT_TIMEOUT_MS,
                         static_cast<long>(http_timeout_ * 1000));
        curl_easy_setopt(curl_, CURLOPT_WRITEFUNCTION, collect_response);
        curl_easy_setopt(curl_, CURLOPT_WRITEDATA, &response);

        const CURLcode code = curl_easy_perform(curl_);
        long status = 0;
        curl_easy_getinfo(curl_, CURLINFO_RESPONSE_CODE, &status);
        curl_slist_free_all(headers);

        if (code != CURLE_OK)
        {
            response = curl_easy_strerror(code);
            return -1;
        }
        return status;
    }

    std::string host_;
    int port_;
    std::string username_;
    std::string password_;
    int channel_;
    double pan_scale_;
    double tilt_scale_;
    double zoom_scale_;
    double command_timeout_;
    double http_timeout_;
    std::string base_url_;
    std::string pan_cmd_topic_;
    std::string tilt_cmd_topic_;
    std::string zoom_cmd_topic_;
    std::string pan_joint_name_;
    std::string tilt_joint_name_;
    std::string joint_absolute_api_;
    std::string joint_states_topic_;
    double status_rate_;
    double home_pan_rad_;
    double home_tilt_rad_;
    double home_zoom_;
    bool auto_home_pending_{false};
    std::string home_on_drive_topic_;
    double home_on_drive_linear_{0.05};
    double home_on_drive_angular_{0.1};
    bool home_on_drive_armed_{false};
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr drive_sub_;
    hk_camera::JointMapping mapping_;

    CURL *curl_{nullptr};
    std::optional<double> pan_target_;
    std::optional<double> tilt_target_;
    std::optional<double> target_zoom_;
    // Last zoom commanded explicitly (zoom topic, joint_absolute, return_home); cleared
    // when teleop zooms continuously, so the camera's own zoom is kept again.
    std::optional<double> commanded_zoom_;
    bool target_pending_{false};
    std::optional<hk_camera::IsapiPosition> measured_;
    std::optional<double> measured_at_;
    int last_pan_{0};
    int last_tilt_{0};
    int last_zoom_{0};
    bool moving_{false};
    rclcpp::Time last_cmd_time_{0, 0, RCL_ROS_TIME};

    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
    rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr preset_sub_;
    rclcpp::Subscription<geometry_msgs::msg::Vector3>::SharedPtr absolute_sub_;
    rclcpp::Subscription<geometry_msgs::msg::Vector3>::SharedPtr joint_absolute_sub_;
    rclcpp::TimerBase::SharedPtr watchdog_;
    rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr pan_cmd_sub_;
    rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr tilt_cmd_sub_;
    rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr zoom_cmd_sub_;
    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_state_pub_;
    rclcpp::Publisher<geometry_msgs::msg::Vector3Stamped>::SharedPtr joint_position_pub_;
    rclcpp::TimerBase::SharedPtr bridge_timer_;
    rclcpp::TimerBase::SharedPtr status_timer_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr return_home_service_;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<PtzNode>());
    rclcpp::shutdown();
    return 0;
}
