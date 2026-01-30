#include <arpa/inet.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

/**
 * @file mps_nav_sender_node.cpp
 * @brief ROS2 node that serializes odometry into NAV UDP packets and sends them
 * to the configured GIS endpoint.
 *
 * The node subscribes to a nav_msgs::msg::Odometry topic, transforms the pose
 * into a configured target frame, constructs a @ref gis::NavMessage and uses
 * @ref gis::serialize_nav to obtain the 256-byte packet which is then sent
 * via @ref gis::UdpSocket.
 */

#include <GeographicLib/UTMUPS.hpp>
#include <chrono>
#include <cmath>
#include <ctime>
#include <iostream>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <string>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <vector>

#include "ugv_net_comm/nav_message.hpp"
#include "ugv_net_comm/nav_serializer.hpp"
#include "ugv_net_comm/udp_socket.hpp"

using namespace std::chrono_literals;
using gis::NavMessage;
using gis::UdpSocket;

/**
 * @class MpsNavSenderNode
 * @brief Minimal sender that publishes NAV state to GIS over UDP
 *
 * Parameters (declared in constructor) include local/gis IP/ports, odom
 * topic, optional throttle, and choice to use fixed geodetic coordinates.
 */
class MpsNavSenderNode : public rclcpp::Node {
 public:
  MpsNavSenderNode()
      : Node("mps_nav_sender_node"),
        tf_buffer_(this->get_clock()),
        tf_listener_(tf_buffer_) {
    // Parameters
    local_ip_ = declare_parameter<std::string>("local_ip", "192.168.2.10");
    local_port_ =
        static_cast<uint16_t>(declare_parameter<int>("local_port", 4500));
    gis_ip_ = declare_parameter<std::string>("gis_ip", "192.168.2.11");
    gis_port_ = static_cast<uint16_t>(declare_parameter<int>("gis_port", 4501));
    odom_topic_ =
        declare_parameter<std::string>("odom_topic", "/odometry/gps_utm");

    // Optional: throttle sending (ms). 0 = send every odom.
    min_publish_period_ms_ = declare_parameter<int>("min_publish_period_ms", 0);

    // Optional: if you have geodetic from elsewhere, set these; else remains 0
    use_fixed_geodetic_ = declare_parameter<bool>("use_fixed_geodetic", false);
    fixed_lat_deg_ = declare_parameter<double>("fixed_lat_deg", 0.0);
    fixed_lon_deg_ = declare_parameter<double>("fixed_lon_deg", 0.0);
    fixed_alt_m_ = declare_parameter<double>("fixed_alt_m", 0.0);

    // Socket init  
    // if (!sock_.try_bind(local_ip_, local_port_)) {
    //   RCLCPP_FATAL(get_logger(), "bind failed on %s:%u", local_ip_.c_str(),
    //                local_port_);
    //   throw std::runtime_error("bind failed");
    // }
    if (!sock_.try_connect_remote(gis_ip_, gis_port_)) {
      RCLCPP_FATAL(get_logger(), "connect failed to %s:%u", gis_ip_.c_str(),
                   gis_port_);
      throw std::runtime_error("connect failed");
    }
    std::tie(src_ip_nbo_, src_port_) = sock_.local_address();
    std::tie(dst_ip_nbo_, dst_port_) = sock_.remote_address();

    RCLCPP_INFO(get_logger(), "NAV sender using %s:%u -> %s:%u; odom topic: %s",
                local_ip_.c_str(), local_port_, gis_ip_.c_str(), gis_port_,
                odom_topic_.c_str());

    last_pub_time_ = now();

    // Subscribe to Odometry
    sub_ = create_subscription<nav_msgs::msg::Odometry>(
        odom_topic_, rclcpp::SensorDataQoS(),
        std::bind(&MpsNavSenderNode::on_odom, this, std::placeholders::_1));
  }

 private:
  /**
   * @brief Odometry subscription callback
   * @param msg incoming odometry message
   *
   * This method transforms the incoming pose into the configured target
   * frame, extracts kinematic fields (pose, velocities, attitude), fills a
   * NavMessage structure and sends it as a NAV UDP packet.
   */
  void on_odom(const nav_msgs::msg::Odometry::SharedPtr msg) {
    geometry_msgs::msg::PoseStamped pose_in, pose_out;
    pose_in.header = msg->header;
    pose_in.pose = msg->pose.pose;

    try {
      // Lookup transform from msg frame to target frame at the message
      // timestamp
      auto transform_stamped = tf_buffer_.lookupTransform(
          target_frame_,            // target frame
          pose_in.header.frame_id,  // source frame
          tf2::TimePoint(std::chrono::seconds(msg->header.stamp.sec) +
                         std::chrono::nanoseconds(msg->header.stamp.nanosec)),
          tf2::durationFromSec(0.1)  // timeout of 100ms
      );

      // Transform the pose to target frame
      tf2::doTransform(pose_in, pose_out, transform_stamped);

    } catch (tf2::TransformException& ex) {
      RCLCPP_WARN(get_logger(), "Could NOT transform pose from %s to %s: %s",
                  pose_in.header.frame_id.c_str(), target_frame_.c_str(),
                  ex.what());
      return;  // cannot proceed without correct pose
    }

    // Throttle if requested
    if (min_publish_period_ms_ > 0) {
      auto t = now();
      if ((t - last_pub_time_).nanoseconds() <
          static_cast<int64_t>(min_publish_period_ms_) * 1000000LL) {
        return;
      }
      last_pub_time_ = t;
    }

    NavMessage m{};
    m.sequence = seq_++;

    // Fill time fields (epoch and calendar) from system clock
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

    // Endpoints from socket
    m.source_ipv4_nbo = src_ip_nbo_;
    m.source_port = src_port_;
    m.dest_ipv4_nbo = dst_ip_nbo_;
    m.dest_port = dst_port_;

    // Pose
    // const auto& p = msg->pose.pose.position;
    const auto& p = pose_out.pose.position;
    printf("Pose: x=%.3f y=%.3f z=%.3f\n", p.x, p.y, p.z);
    // Convert UTM to lat/lon using GeographicLib
    double lat_deg = 0.0, lon_deg = 0.0;
    try {
      int utm_zone = 43;                   // e.g., 33
      bool is_northern_hemisphere = true;  // or false if southern hemisphere

      GeographicLib::UTMUPS::Reverse(utm_zone, is_northern_hemisphere, p.x, p.y,
                                     lat_deg, lon_deg);
    } catch (const std::exception& e) {
      RCLCPP_WARN(get_logger(), "UTM to LatLon conversion failed: %s",
                  e.what());
    }
    printf("Lat=%.6f Lon=%.6f\n", lat_deg, lon_deg);

    // const auto& q_msg = msg->pose.pose.orientation;
    const auto& q_msg = pose_out.pose.orientation;

    tf2::Quaternion q;
    tf2::fromMsg(q_msg, q);
    tf2::Matrix3x3 R(q);
    double roll_rad, pitch_rad, yaw_rad;
    R.getRPY(roll_rad, pitch_rad, yaw_rad);

    constexpr double rad_to_deg = 180.0 / M_PI;
    m.roll_deg = static_cast<float>(roll_rad * rad_to_deg);
    m.pitch_deg = static_cast<float>(pitch_rad * rad_to_deg);
    m.heading_deg = static_cast<float>(
        yaw_rad * rad_to_deg);  // yaw (ENU), conventional heading

    // Local pose (m) in map frame
    m.x_m = static_cast<float>(p.x);
    m.y_m = static_cast<float>(p.y);
    m.z_m = static_cast<float>(p.z);

    // Heave: NED positive down; ENU Z is up => heave = -z
    m.heave_m = static_cast<float>(-p.z);

    // Body velocities (assume twist in child frame/body frame)
    const auto& v_body = msg->twist.twist.linear;
    m.surge_mps = static_cast<float>(v_body.x);
    m.sway_mps = static_cast<float>(v_body.y);

    // Angular rates (rad/s -> deg/s), from twist.angular
    const auto& w_body = msg->twist.twist.angular;
    m.roll_rate_dps = static_cast<float>(w_body.x * rad_to_deg);
    m.pitch_rate_dps = static_cast<float>(w_body.y * rad_to_deg);
    m.heading_rate_dps = static_cast<float>(w_body.z * rad_to_deg);

    // World velocities (odom frame) by rotating body velocity with R
    tf2::Vector3 v_b(v_body.x, v_body.y, v_body.z);
    tf2::Vector3 v_w = R * v_b;  // ENU world frame (odom/map)

    // ENU -> NED mapping: N = +Y_enu, E = +X_enu, D = -Z_enu
    m.vel_n_mps = static_cast<float>(v_w.getY());
    m.vel_e_mps = static_cast<float>(v_w.getX());
    m.vel_d_mps = static_cast<float>(-v_w.getZ());

    m.lat_deg = lat_deg;
    m.lon_deg = lon_deg;
    m.alt_m = static_cast<float>(fixed_alt_m_);
    /* // Geodetic (optional): use fixed parameters if requested, else zero
    if (use_fixed_geodetic_) {
      m.lat_deg = fixed_lat_deg_;
      m.lon_deg = fixed_lon_deg_;
      m.alt_m = static_cast<float>(fixed_alt_m_);
    } else {
      m.lat_deg = 0.0;
      m.lon_deg = 0.0;
      m.alt_m = 0.0f;
    } */

    // Standard deviations, altimeter, environment: leave as 0 unless you have
    // data
    m.lat_std = m.lon_std = 0;
    m.vel_n_std = m.vel_e_std = m.vel_d_std = 0;
    m.roll_std = m.pitch_std = m.heading_std = 0;

    m.altimeter_depth_m = 0.0f;
    m.altimeter_temp_c = 0.0f;
    m.running_depth_mm = 0;
    m.reserved1 = 0;
    m.mission_cmd = 0;
    m.reserved2 = 0;

    // Serialize and send
    auto bytes = gis::serialize_nav(m);
    std::vector<uint8_t> datagram(bytes.begin(), bytes.end());

    try {
      sock_.send(datagram);
      printf("Sent NAV seq=%u\n", m.sequence);
      RCLCPP_DEBUG(get_logger(), "NAV sent seq=%u", m.sequence);
    } catch (const std::exception& e) {
      RCLCPP_WARN(get_logger(), "send failed: %s", e.what());
    }
  }

  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  std::string target_frame_ = "world";
  // Parameters
  std::string local_ip_;
  uint16_t local_port_{};
  std::string gis_ip_;
  uint16_t gis_port_{};
  std::string odom_topic_;
  int min_publish_period_ms_{0};

  bool use_fixed_geodetic_{false};
  double fixed_lat_deg_{0.0}, fixed_lon_deg_{0.0}, fixed_alt_m_{0.0};

  // UDP
  UdpSocket sock_;
  uint32_t src_ip_nbo_{0}, dst_ip_nbo_{0};
  uint16_t src_port_{0}, dst_port_{0};

  // State
  uint32_t seq_{1};
  rclcpp::Time last_pub_time_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  try {
    auto node = std::make_shared<MpsNavSenderNode>();
    rclcpp::spin(node);
  } catch (const std::exception& e) {
    std::cerr << "[Error] " << e.what() << std::endl;
  }
  rclcpp::shutdown();
  return 0;
}
