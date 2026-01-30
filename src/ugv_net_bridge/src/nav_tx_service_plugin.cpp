#include <arpa/inet.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <GeographicLib/UTMUPS.hpp>
#include <chrono>
#include <cmath>
#include <cstring>
#include <limits>
#include <memory>
#include <mutex>
#include <nav_msgs/msg/odometry.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float64.hpp>
#include <string>
#include <system_error>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <vector>

#include "ugv_net_bridge/bridge_service.hpp"
#include "ugv_net_bridge/crypto_session.hpp"
#include "ugv_net_bridge/nav_message.hpp"
#include "ugv_net_bridge/nav_serializer.hpp"
#include "ugv_net_bridge/udp_socket.hpp"
namespace ugv_net_bridge {

class NavTxServicePlugin final : public BridgeService {
 public:
  NavTxServicePlugin() = default;
  ~NavTxServicePlugin() override { stop(); }

  void configure(rclcpp::Node* node) override {
    node_ = node;

    // Declare params (same keys as your original node)
    nav_local_ip_ =
        node_->declare_parameter<std::string>("nav.local_ip", "192.168.2.16");
    nav_gis_ip_ =
        node_->declare_parameter<std::string>("nav.gis_ip", "192.168.2.12");
    nav_gis_port_ = static_cast<uint16_t>(
        node_->declare_parameter<int>("nav.gis_port", 4501));
    odom_topic_ = node_->declare_parameter<std::string>(
        "nav.odom_topic",
        "/eca_a9/odometry");  /// odometry/gps_utm
    target_frame_ =
        node_->declare_parameter<std::string>("nav.target_frame", "world");
    min_publish_period_ms_ =
        node_->declare_parameter<int>("nav.min_publish_period_ms", 0);
    utm_zone_ = node_->declare_parameter<int>("nav.utm_zone", 43);
    utm_north_ = node_->declare_parameter<bool>("nav.utm_north", true);

    // enable_encryption_
    nav_enable_encryption_ =
        node_->declare_parameter<bool>("nav.enable_encryption", true);

    // TF2
    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(node_->get_clock());
    tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);

    // Bind/connect socket
    if (!nav_local_ip_.empty()) {
      (void)sock_.try_bind(nav_local_ip_, 0);
    }
    if (!sock_.try_connect_remote(nav_gis_ip_, nav_gis_port_)) {
      RCLCPP_FATAL(node_->get_logger(), "NAV: connect failed to %s:%u",
                   nav_gis_ip_.c_str(), nav_gis_port_);
      throw std::runtime_error("NAV connect failed");
    }
    std::tie(src_ip_nbo_, src_port_) = sock_.local_address();
    std::tie(dst_ip_nbo_, dst_port_) = sock_.remote_address();

    RCLCPP_INFO(node_->get_logger(),
                "NAV sender local %s:%u -> remote %s:%u; odom topic: %s",
                ipv4_to_string(src_ip_nbo_).c_str(), src_port_,
                ipv4_to_string(dst_ip_nbo_).c_str(), dst_port_,
                odom_topic_.c_str());

    // --- crypto: prepare client role, but DO NOT block here ---
    if (nav_enable_encryption_) {
      crypto_session_ = std::make_unique<ugv_net_bridge::CryptoSession>(
          ugv_net_bridge::CryptoSession::Role::Client);
      nav_handshake_done_ = false;

      // Periodically attempt handshake in the background
      handshake_timer_ = node_->create_wall_timer(
          std::chrono::seconds(1),
          std::bind(&NavTxServicePlugin::try_handshake_once, this));

      RCLCPP_INFO(
          node_->get_logger(),
          "NAV: encryption enabled, starting periodic handshake attempts...");
    }

    last_pub_time_ = node_->now();

    // Subscription with callback group (re-entrant)
    cb_group_ =
        node_->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
    rclcpp::SubscriptionOptions opts;
    opts.callback_group = cb_group_;

    sub_ = node_->create_subscription<nav_msgs::msg::Odometry>(
        odom_topic_, rclcpp::SensorDataQoS(),
        std::bind(&NavTxServicePlugin::on_odom, this, std::placeholders::_1),
        opts);
    // --- Terrain topics ---
    sub_depth_under_ = node_->create_subscription<std_msgs::msg::Float64>(
        "terrain/depth_under_vehicle_m", 10,
        [this](const std_msgs::msg::Float64::SharedPtr msg) {
          std::lock_guard<std::mutex> lock(terrain_mutex_);
          terrain_state_.depth_under = msg->data;
        });

    sub_clearance_ = node_->create_subscription<std_msgs::msg::Float64>(
        "terrain/clearance_m", 10,
        [this](const std_msgs::msg::Float64::SharedPtr msg) {
          std::lock_guard<std::mutex> lock(terrain_mutex_);
          terrain_state_.clearance = msg->data;
        });

    sub_clearance_safe_ = node_->create_subscription<std_msgs::msg::Float64>(
        "terrain/clearance_safe_m", 10,
        [this](const std_msgs::msg::Float64::SharedPtr msg) {
          std::lock_guard<std::mutex> lock(terrain_mutex_);
          terrain_state_.clearance_safe = msg->data;
        });

    sub_clearance_ahead_ = node_->create_subscription<std_msgs::msg::Float64>(
        "terrain/clearance_ahead_m", 10,
        [this](const std_msgs::msg::Float64::SharedPtr msg) {
          std::lock_guard<std::mutex> lock(terrain_mutex_);
          terrain_state_.clearance_ahead = msg->data;
        });
  }

  void start() override {
    // Nothing proactive to start; we begin sending on odom callbacks.
  }

  void stop() override {
    // No thread to join. Socket is closed via destructor; subscriber freed.
  }

  std::string get_name() const override { return "NavTxServicePlugin"; }

 private:
  static std::string ipv4_to_string(uint32_t ipv4_nbo) {
    in_addr a{.s_addr = ipv4_nbo};
    char buf[INET_ADDRSTRLEN] = {0};
    const char* s = ::inet_ntop(AF_INET, &a, buf, sizeof(buf));
    return s ? std::string(s) : std::string();
  }

  void try_handshake_once() {
    if (!nav_enable_encryption_ || nav_handshake_done_ || !crypto_session_) {
      return;
    }

    // 1) Build client_hello (32-byte X25519 pubkey)
    std::vector<uint8_t> client_pub;
    if (!crypto_session_->build_client_hello(client_pub)) {
      RCLCPP_ERROR(node_->get_logger(),
                   "NAV: build_client_hello failed; will retry in next cycle");
      return;
    }

    // 2) Send client_hello
    try {
      sock_.send(client_pub);
    } catch (const std::exception& e) {
      RCLCPP_WARN(node_->get_logger(),
                  "NAV: sending client_hello failed (%s); will retry",
                  e.what());
      return;
    }

    // 3) Wait briefly for 32-byte server_hello
    uint8_t buf[64];
    uint32_t src_ip = 0;
    uint16_t src_port = 0;
    ssize_t n =
        sock_.recv_with_timeout(buf, sizeof(buf), 200, &src_ip, &src_port);

    if (n == 0) {
      // timeout, server not ready yet
      RCLCPP_DEBUG(node_->get_logger(),
                   "NAV: no server_hello yet (timeout); will retry");
      return;
    }
    if (n != 32) {
      RCLCPP_WARN(node_->get_logger(),
                  "NAV: expected 32-byte server_hello, got %zd bytes; ignoring",
                  n);
      return;
    }

    if (!crypto_session_->on_server_hello(buf, static_cast<size_t>(n))) {
      RCLCPP_WARN(node_->get_logger(),
                  "NAV: crypto on_server_hello failed; will retry");
      return;
    }

    nav_handshake_done_ = true;
    RCLCPP_INFO(node_->get_logger(),
                "NAV: encryption handshake completed successfully.");
  }

  void on_odom(const nav_msgs::msg::Odometry::SharedPtr msg) {
    geometry_msgs::msg::PoseStamped pose_in, pose_out;
    pose_in.header = msg->header;
    pose_in.pose = msg->pose.pose;

    try {
      auto tf = tf_buffer_->lookupTransform(
          target_frame_, pose_in.header.frame_id,
          tf2::TimePoint(std::chrono::seconds(msg->header.stamp.sec) +
                         std::chrono::nanoseconds(msg->header.stamp.nanosec)),
          tf2::durationFromSec(0.1));
      tf2::doTransform(pose_in, pose_out, tf);
    } catch (const tf2::TransformException& ex) {
      RCLCPP_WARN(node_->get_logger(), "NAV: could NOT transform %s -> %s: %s",
                  pose_in.header.frame_id.c_str(), target_frame_.c_str(),
                  ex.what());
      return;
    }

    // Throttle
    if (min_publish_period_ms_ > 0) {
      auto t = node_->now();
      if ((t - last_pub_time_).nanoseconds() <
          int64_t(min_publish_period_ms_) * 1000000LL) {
        return;
      }
      last_pub_time_ = t;
    }

    // Build NAV message
    gis::NavMessage m{};
    m.sequence = seq_++;

    using namespace std::chrono;
    auto now_tp = system_clock::now();
    auto ms_since_epoch =
        duration_cast<milliseconds>(now_tp.time_since_epoch()).count();
    m.epoch_seconds = static_cast<uint32_t>(ms_since_epoch / 1000);
    m.epoch_ms_residual = static_cast<uint32_t>(ms_since_epoch % 1000);

    std::time_t tt = system_clock::to_time_t(now_tp);
    std::tm gmt{};
#if defined(_WIN32)
    gmtime_s(&gmt, &tt);
#else
    gmt = *std::gmtime(&tt);
#endif
    m.year = static_cast<uint16_t>(1900 + gmt.tm_year);
    m.month = static_cast<uint8_t>(1 + gmt.tm_mon);
    m.day = static_cast<uint8_t>(gmt.tm_mday);
    m.hour = static_cast<uint8_t>(gmt.tm_hour);
    m.minutes = static_cast<uint8_t>(gmt.tm_min);
    m.seconds = static_cast<uint8_t>(gmt.tm_sec);
    m.milliseconds = static_cast<uint16_t>(m.epoch_ms_residual);

    m.source_ipv4_nbo = src_ip_nbo_;
    m.source_port = src_port_;
    m.dest_ipv4_nbo = dst_ip_nbo_;
    m.dest_port = dst_port_;

    const auto& p = pose_out.pose.position;

    // UTM -> Lat/Lon
    double lat_deg = 0.0, lon_deg = 0.0;
    try {
      GeographicLib::UTMUPS::Reverse(utm_zone_, utm_north_, p.x, p.y, lat_deg,
                                     lon_deg);
    } catch (const std::exception& e) {
      RCLCPP_WARN(node_->get_logger(), "NAV: UTM->LatLon failed: %s", e.what());
    }

    const auto& q_msg = pose_out.pose.orientation;
    tf2::Quaternion q;
    tf2::fromMsg(q_msg, q);
    tf2::Matrix3x3 R(q);
    double roll_rad, pitch_rad, yaw_rad;
    R.getRPY(roll_rad, pitch_rad, yaw_rad);
    constexpr double rad_to_deg = 180.0 / M_PI;

    m.roll_deg = static_cast<float>(roll_rad * rad_to_deg);
    m.pitch_deg = static_cast<float>(pitch_rad * rad_to_deg);
    m.heading_deg = static_cast<float>(yaw_rad * rad_to_deg);

    m.x_m = static_cast<float>(p.x);
    m.y_m = static_cast<float>(p.y);
    m.z_m = static_cast<float>(p.z);
    m.heave_m = static_cast<float>(-p.z);

    const auto& v_body = msg->twist.twist.linear;
    m.surge_mps = static_cast<float>(v_body.x);
    m.sway_mps = static_cast<float>(v_body.y);

    const auto& w_body = msg->twist.twist.angular;
    m.roll_rate_dps = static_cast<float>(w_body.x * rad_to_deg);
    m.pitch_rate_dps = static_cast<float>(w_body.y * rad_to_deg);
    m.heading_rate_dps = static_cast<float>(w_body.z * rad_to_deg);

    tf2::Vector3 v_b(v_body.x, v_body.y, v_body.z);
    tf2::Vector3 v_w = R * v_b;
    m.vel_n_mps = static_cast<float>(v_w.getY());   // ENU +Y => N
    m.vel_e_mps = static_cast<float>(v_w.getX());   // ENU +X => E
    m.vel_d_mps = static_cast<float>(-v_w.getZ());  // ENU -Z => D

    m.lat_deg = lat_deg;
    m.lon_deg = lon_deg;
    m.alt_m = 0.0f;

    RCLCPP_INFO(node_->get_logger(), "NAV: Lat=%.8f Lon=%.8f", lat_deg,
                lon_deg);
    // --- Terrain metrics ---
    {
      std::lock_guard<std::mutex> lock(terrain_mutex_);

      // Update odom_z in shared terrain state
      terrain_state_.odom_z = p.z;

      double terrain_depth = std::numeric_limits<double>::quiet_NaN();

      const double depth_under = terrain_state_.depth_under;
      const double clearance = terrain_state_.clearance;

      const bool has_depth_under = !std::isnan(depth_under);
      const bool has_clearance = !std::isnan(clearance);

      // Case 1: depth_under is available
      if (has_depth_under) {
        terrain_depth = p.z - depth_under;
      }
      // Case 2: fallback to clearance
      else if (has_clearance) {
        terrain_depth = p.z - clearance;
      }
      // Case 3: no terrain measurement → leave default 0.f in NavMessage

      if (!std::isnan(terrain_depth)) {
        m.terrain_depth_m = static_cast<float>(terrain_depth);
      }

      if (!std::isnan(terrain_state_.clearance_safe)) {
        m.clearance_safe_m = static_cast<float>(terrain_state_.clearance_safe);
      }

      if (!std::isnan(terrain_state_.clearance_ahead)) {
        m.clearance_ahead_m =
            static_cast<float>(terrain_state_.clearance_ahead);
      }
    }

    // --- Serialize NAV ICD (256 bytes) ---
    auto bytes = gis::serialize_nav(m);
    std::vector<uint8_t> datagram(bytes.begin(), bytes.end());

    // --- Encrypt (if enabled) and send ---
    try {
      if (nav_enable_encryption_) {
        if (!crypto_session_ || !crypto_session_->is_ready() ||
            !nav_handshake_done_) {
          // Security requirement: do NOT send plaintext before handshake
          RCLCPP_WARN_THROTTLE(
              node_->get_logger(), *node_->get_clock(), 5000,
              "NAV: encryption enabled but handshake not complete; "
              "dropping NAV packet (seq=%u)",
              m.sequence);
          return;
        }

        std::vector<uint8_t> encrypted_packet;
        if (!crypto_session_->encrypt_frame(datagram.data(), datagram.size(),
                                            encrypted_packet)) {
          RCLCPP_WARN(node_->get_logger(),
                      "NAV: encrypt_frame failed, dropping packet (seq=%u)",
                      m.sequence);
          return;
        }

        sock_.send(encrypted_packet);
        RCLCPP_DEBUG(node_->get_logger(),
                     "NAV (encrypted) sent, seq=%u, payload=%zu bytes",
                     m.sequence, encrypted_packet.size());
      } else {
        // If encryption is globally disabled in params, this is the only place
        // where plain NAV is allowed by config.
        sock_.send(datagram);
        RCLCPP_DEBUG(node_->get_logger(), "NAV (plain) sent, seq=%u",
                     m.sequence);
      }
    } catch (const std::system_error& e) {
      if (e.code().value() == ECONNREFUSED) {
        RCLCPP_WARN_THROTTLE(
            node_->get_logger(), *node_->get_clock(), 2000,
            "NAV: remote not listening (ECONNREFUSED), retry...");
      } else {
        RCLCPP_WARN(node_->get_logger(), "NAV send failed: %s", e.what());
      }
    } catch (const std::exception& e) {
      RCLCPP_WARN(node_->get_logger(), "NAV send failed: %s", e.what());
    }
  }

  // Params
  std::string nav_local_ip_;
  std::string nav_gis_ip_;
  uint16_t nav_gis_port_{4501};
  std::string odom_topic_;
  std::string target_frame_{"world"};
  int min_publish_period_ms_{0};
  int utm_zone_{43};
  bool utm_north_{true};

  // Node and TF
  rclcpp::Node* node_{nullptr};
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;

  // UDP socket + endpoints
  gis::UdpSocket sock_;
  uint32_t src_ip_nbo_{0}, dst_ip_nbo_{0};
  uint16_t src_port_{0}, dst_port_{0};

  // Crypto
  std::unique_ptr<ugv_net_bridge::CryptoSession> crypto_session_;
  bool nav_handshake_done_{false};
  bool nav_enable_encryption_{false};
  rclcpp::TimerBase::SharedPtr handshake_timer_;

  // State
  uint32_t seq_{1};
  rclcpp::Time last_pub_time_;
  rclcpp::CallbackGroup::SharedPtr cb_group_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_;

  // --- NEW: Terrain state (thread-safe) ---
  struct TerrainState {
    double odom_z{std::numeric_limits<double>::quiet_NaN()};
    double depth_under{std::numeric_limits<double>::quiet_NaN()};
    double clearance{std::numeric_limits<double>::quiet_NaN()};
    double clearance_safe{std::numeric_limits<double>::quiet_NaN()};
    double clearance_ahead{std::numeric_limits<double>::quiet_NaN()};
  };

  std::mutex terrain_mutex_;
  TerrainState terrain_state_;

  // Terrain subscriptions
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr sub_depth_under_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr sub_clearance_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr sub_clearance_safe_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr sub_clearance_ahead_;
};

}  // namespace ugv_net_bridge

PLUGINLIB_EXPORT_CLASS(ugv_net_bridge::NavTxServicePlugin,
                       ugv_net_bridge::BridgeService)
