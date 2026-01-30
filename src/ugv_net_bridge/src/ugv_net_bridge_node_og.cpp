#include <arpa/inet.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <GeographicLib/UTMUPS.hpp>
#include <cmath>
#include <cstdio>
#include <memory>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <string>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <vector>

#include "nav_interfaces/msg/goal.hpp"
#include "nav_interfaces/msg/goals.hpp"
#include "ugv_net_comm/nav_message.hpp"
#include "ugv_net_comm/nav_serializer.hpp"
#include "ugv_net_comm/rte_message.hpp"
#include "ugv_net_comm/rte_receiver.hpp"
#include "ugv_net_comm/udp_socket.hpp"

using gis::UdpSocket;

static std::string ipv4_to_string(uint32_t ipv4_nbo) {
  in_addr a{.s_addr = ipv4_nbo};
  char buf[INET_ADDRSTRLEN] = {0};
  const char* s = ::inet_ntop(AF_INET, &a, buf, sizeof(buf));
  return s ? std::string(s) : std::string();
}

/**
 * @file ugv_net_bridge_node.cpp
 * @brief Bridge node combining RTE receiver and NAV transmitter services
 *
 * This binary composes two services:
 * - RTE receiver service: listens for route fragments and publishes waypoints
 * - NAV transmitter service: subscribes to odometry and sends NAV packets
 */

// ---------------- RTE Receiver Service ----------------
/**
 * @class RteRxService
 * @brief High-level helper that wraps gis::RteReceiver and publishes ROS topics
 *
 * Responsibilities:
 * - Create and start a gis::RteReceiver bound to configured addresses
 * - Accumulate fragments into full routes and deduplicate waypoints
 * - Publish a textual summary and a nav_interfaces::msg::Goals message
 */
class RteRxService {
  struct AccumulatedRoute {
    uint8_t fragment_count = 0;
    std::set<uint8_t> received_fragments;
    std::set<uint64_t> wp_ids;
    std::vector<gis::Waypoint> waypoints;
  };

 public:
  using GoalsMsg = nav_interfaces::msg::Goals;

  RteRxService(rclcpp::Node* node, const std::string& bind_ip,
               uint16_t bind_port,
               const std::string& accept_ip,  // "" -> accept any
               uint16_t accept_port)          // 0  -> accept any
      : node_(node) {
    summary_pub_ =
        node_->create_publisher<std_msgs::msg::String>("mps/rte_summary", 10);
    waypoints_pub_ = node_->create_publisher<GoalsMsg>("mps/waypoints", 10);

    receiver_ = std::make_unique<gis::RteReceiver>(
        bind_ip, bind_port, accept_ip, accept_port,
        [this](const gis::Route& route, uint32_t src_ip_nbo,
               uint16_t src_port) {
          this->on_route(route, src_ip_nbo, src_port);
        });

    if (!receiver_->start()) {
      RCLCPP_FATAL(
          node_->get_logger(),
          "RTE receiver start failed (check bind_ip/port and accept_ip/port)");
      throw std::runtime_error("RTE receiver start failed");
    }

    RCLCPP_INFO(node_->get_logger(), "RTE receiver listening on %s:%u",
                bind_ip.c_str(), bind_port);
  }

  ~RteRxService() {
    if (receiver_) receiver_->stop();
  }

  void stop() {
    if (receiver_) receiver_->stop();
  }

 private:
  static uint64_t waypoint_id(const gis::Waypoint& wp) {
    uint64_t lat = static_cast<uint64_t>(wp.latitude_deg * 1e6);
    uint64_t lon = static_cast<uint64_t>(wp.longitude_deg * 1e6);
    return (lat << 32) | lon;
    // return wp.serial_no;
  }

  void on_route(const gis::Route& route, uint32_t src_ip_nbo,
                uint16_t src_port) {
    // -------------------------------
    // Log route fragment summary
    // -------------------------------
    std::stringstream ss;
    ss << "RTE seq=" << route.sequence
       << " frag_idx=" << static_cast<int>(route.fragment_index) << "/"
       << static_cast<int>(route.fragment_count)
       << " waypoints=" << route.waypoints.size()
       << " src=" << ipv4_to_string(route.source_ipv4) << ":"
       << route.source_port << " dst=" << ipv4_to_string(route.dest_ipv4) << ":"
       << route.dest_port << " recv_from=" << ipv4_to_string(src_ip_nbo) << ":"
       << src_port;
    auto summary = std_msgs::msg::String();
    summary.data = ss.str();
    summary_pub_->publish(summary);
    RCLCPP_INFO(node_->get_logger(), "%s", summary.data.c_str());

    // -------------------------------
    // Fragment accumulation
    // -------------------------------
    GoalsMsg full_goals;
    bool route_complete = false;

    {
      std::lock_guard<std::mutex> lock(accum_mutex_);

      auto& accum = accum_map_[route.sequence];

      // Only initialize once per sequence
      if (accum.received_fragments.empty()) {
        RCLCPP_INFO(node_->get_logger(),
                    "[RTE] Initialized accumulation for seq %u, expecting ~%u "
                    "waypoints over %u fragments",
                    route.sequence,
                    static_cast<unsigned>(route.waypoints.size()),
                    static_cast<unsigned>(route.fragment_count));
      }

      // Log each fragment
      RCLCPP_DEBUG(
          node_->get_logger(),
          "[RTE] Adding fragment %u/%u for seq=%u (%zu wps in this fragment)",
          static_cast<unsigned>(route.fragment_index + 1),
          static_cast<unsigned>(route.fragment_count), route.sequence,
          route.waypoints.size());

      accum.fragment_count = route.fragment_count;  // total expected
      accum.received_fragments.insert(route.fragment_index);

      for (const auto& wp : route.waypoints) {
        if (accum.wp_ids.insert(waypoint_id(wp)).second)
          accum.waypoints.push_back(wp);
      }

      RCLCPP_INFO(node_->get_logger(),
                  "[RTE] Accumulated %zu/%u fragments so far for seq %u "
                  "(total waypoints=%zu)",
                  accum.received_fragments.size(),
                  static_cast<unsigned>(accum.fragment_count), route.sequence,
                  accum.waypoints.size());

      // ----------------------------------------------------------
      // Check if all fragments are received → mark route complete
      // ----------------------------------------------------------
      if (accum.received_fragments.size() == accum.fragment_count) {
        route_complete = true;

        full_goals.mission_type = 1;
        full_goals.waypoints.reserve(accum.waypoints.size());

        for (const auto& wp : accum.waypoints) {
          nav_interfaces::msg::Goal g;
          g.id = wp.serial_no;
          g.waypoint_tag = wp.waypoint_tag;
          g.x = wp.latitude_deg;
          g.y = wp.longitude_deg;
          g.z = wp.running_depth_m;
          full_goals.waypoints.push_back(g);
        }

        RCLCPP_INFO(node_->get_logger(),
                    "[RTE] Route complete, seq=%u, total waypoints=%zu",
                    route.sequence, full_goals.waypoints.size());

        accum_map_.erase(route.sequence);
      }
    }

    // ----------------------------------------------------------
    // Publish outside lock to avoid blocking future fragments
    // ----------------------------------------------------------
    if (route_complete) {
      RCLCPP_INFO(node_->get_logger(),
                  "RTE seq=%u complete with %zu waypoints — publishing.",
                  route.sequence, full_goals.waypoints.size());
      waypoints_pub_->publish(full_goals);
    }
  }

  std::map<uint32_t, AccumulatedRoute> accum_map_;
  std::mutex accum_mutex_;
  rclcpp::Node* node_;
  std::unique_ptr<gis::RteReceiver> receiver_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr summary_pub_;
  rclcpp::Publisher<GoalsMsg>::SharedPtr waypoints_pub_;
};

// ---------------- NAV Sender Service ----------------
/**
 * @class NavTxService
 * @brief Helper that converts Odometry to NAV packets and sends via UDP
 *
 * Responsibilities:
 * - Bind/connect a UdpSocket to the configured GIS endpoint
 * - Subscribe to an Odometry topic and transform poses to the target frame
 * - Convert data to @ref gis::NavMessage and send using serialize_nav
 */
class NavTxService {
 public:
  NavTxService(rclcpp::Node* node,
               const std::string& local_ip,  // force local IP (port 0)
               const std::string& gis_ip, uint16_t gis_port,
               const std::string& odom_topic, const std::string& target_frame,
               int utm_zone, bool utm_north, int min_publish_period_ms)
      : node_(node),
        tf_buffer_(node_->get_clock()),
        tf_listener_(tf_buffer_),
        target_frame_(target_frame),
        utm_zone_(utm_zone),
        utm_north_(utm_north),
        min_publish_period_ms_(min_publish_period_ms) {
    // Bind to specific local IP with ephemeral port (0) to avoid clash with RTE
    // receiver.
    if (!local_ip.empty()) {
      (void)sock_.try_bind(local_ip, 0);
    }
    if (!sock_.try_connect_remote(gis_ip, gis_port)) {
      RCLCPP_FATAL(node_->get_logger(), "NAV: connect failed to %s:%u",
                   gis_ip.c_str(), gis_port);
      throw std::runtime_error("NAV connect failed");
    }

    std::tie(src_ip_nbo_, src_port_) = sock_.local_address();
    std::tie(dst_ip_nbo_, dst_port_) = sock_.remote_address();

    RCLCPP_INFO(node_->get_logger(),
                "NAV sender local %s:%u -> remote %s:%u; odom topic: %s",
                ipv4_to_string(src_ip_nbo_).c_str(), src_port_,
                ipv4_to_string(dst_ip_nbo_).c_str(), dst_port_,
                odom_topic.c_str());

    last_pub_time_ = node_->now();

    // Dedicated callback group for Odometry (helps when using
    // MultiThreadedExecutor)
    cb_group_ =
        node_->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
    rclcpp::SubscriptionOptions opts;
    opts.callback_group = cb_group_;

    sub_ = node_->create_subscription<nav_msgs::msg::Odometry>(
        odom_topic, rclcpp::SensorDataQoS(),
        std::bind(&NavTxService::on_odom, this, std::placeholders::_1), opts);
  }

 private:
  void on_odom(const nav_msgs::msg::Odometry::SharedPtr msg) {
    // Transform pose into target frame
    geometry_msgs::msg::PoseStamped pose_in, pose_out;
    pose_in.header = msg->header;
    pose_in.pose = msg->pose.pose;

    try {
      auto tf = tf_buffer_.lookupTransform(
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

    // Throttle sends if requested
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

    // Endpoints from socket
    m.source_ipv4_nbo = src_ip_nbo_;
    m.source_port = src_port_;
    m.dest_ipv4_nbo = dst_ip_nbo_;
    m.dest_port = dst_port_;

    // Pose (transformed)
    const auto& p = pose_out.pose.position;

    // UTM -> Lat/Lon using configured zone/hemisphere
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

    // Local pose (map frame) and heave (NED down)
    m.x_m = static_cast<float>(p.x);
    m.y_m = static_cast<float>(p.y);
    m.z_m = static_cast<float>(p.z);
    m.heave_m = static_cast<float>(-p.z);

    // Body velocities (assume twist in child/body frame)
    const auto& v_body = msg->twist.twist.linear;
    m.surge_mps = static_cast<float>(v_body.x);
    m.sway_mps = static_cast<float>(v_body.y);

    // Angular rates (deg/s)
    const auto& w_body = msg->twist.twist.angular;
    m.roll_rate_dps = static_cast<float>(w_body.x * rad_to_deg);
    m.pitch_rate_dps = static_cast<float>(w_body.y * rad_to_deg);
    m.heading_rate_dps = static_cast<float>(w_body.z * rad_to_deg);

    // World velocities (ENU) -> NED
    tf2::Vector3 v_b(v_body.x, v_body.y, v_body.z);
    tf2::Vector3 v_w = R * v_b;
    m.vel_n_mps = static_cast<float>(v_w.getY());   // N = +Y(ENU)
    m.vel_e_mps = static_cast<float>(v_w.getX());   // E = +X(ENU)
    m.vel_d_mps = static_cast<float>(-v_w.getZ());  // D = -Z(ENU)

    // Geodetic and altitude
    m.lat_deg = lat_deg;
    m.lon_deg = lon_deg;
    m.alt_m = 0.0f;  // fill if available
    // print lat and long deg
    RCLCPP_INFO(node_->get_logger(), "NAV: Lat=%.8f Lon=%.8f", lat_deg,
                lon_deg);

    // Serialize and send
    auto bytes = gis::serialize_nav(m);
    std::vector<uint8_t> datagram(bytes.begin(), bytes.end());
    try {
      sock_.send(datagram);
      RCLCPP_DEBUG(node_->get_logger(), "NAV sent, seq=%u", m.sequence);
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

  rclcpp::Node* node_;
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  std::string target_frame_;
  int utm_zone_;
  bool utm_north_;
  int min_publish_period_ms_{0};

  UdpSocket sock_;
  uint32_t src_ip_nbo_{0}, dst_ip_nbo_{0};
  uint16_t src_port_{0}, dst_port_{0};

  uint32_t seq_{1};
  rclcpp::Time last_pub_time_;

  // NEW: dedicated callback group for Odometry
  rclcpp::CallbackGroup::SharedPtr cb_group_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_;
};

// ---------------- Bridge Node ----------------
/**
 * @class UgvNetBridgeNode
 * @brief ROS node that instantiates the RTE receiver and NAV transmitter
 *
 * This node wires the two services together and exposes parameters used to
 * configure both sides (bind IPs, remote endpoints, UTM zone, etc.). It also
 * sets up shutdown hooks to ensure sockets/threads are stopped cleanly.
 */
class UgvNetBridgeNode : public rclcpp::Node {
 public:
  UgvNetBridgeNode() : Node("ugv_net_bridge_node") {
    // RTE receiver (bind to explicit local IP/port)
    auto rte_bind_ip = declare_parameter<std::string>(
        "rte.bind_ip", "0.0.0.0" /* "192.168.2.10" */);
    auto rte_bind_port =
        static_cast<uint16_t>(declare_parameter<int>("rte.bind_port", 4500));
    auto rte_accept_ip = declare_parameter<std::string>(
        "rte.accept_ip", "192.168.2.12");  // "" -> any
    auto rte_accept_port = static_cast<uint16_t>(
        declare_parameter<int>("rte.accept_port", 0));  // 0 -> any

    // NAV sender (use same local IP, but bind port=0 so no conflict; remote GIS
    // fixed to .11:4500)
    auto nav_local_ip =
        declare_parameter<std::string>("nav.local_ip", "192.168.2.16");
    auto nav_gis_ip =
        declare_parameter<std::string>("nav.gis_ip", "192.168.2.12");
    auto nav_gis_port =
        static_cast<uint16_t>(declare_parameter<int>("nav.gis_port", 4501));
    auto nav_odom_topic =
        declare_parameter<std::string>("nav.odom_topic", "/odometry/gps_utm");
    auto nav_target_frame =
        declare_parameter<std::string>("nav.target_frame", "world");
    auto nav_min_period_ms =
        declare_parameter<int>("nav.min_publish_period_ms", 0);
    auto nav_utm_zone = declare_parameter<int>("nav.utm_zone", 43);
    auto nav_utm_north = declare_parameter<bool>("nav.utm_north", true);

    rte_rx_ = std::make_unique<RteRxService>(this, rte_bind_ip, rte_bind_port,
                                             rte_accept_ip, rte_accept_port);

    nav_tx_ = std::make_unique<NavTxService>(
        this, nav_local_ip, nav_gis_ip, nav_gis_port, nav_odom_topic,
        nav_target_frame, nav_utm_zone, nav_utm_north, nav_min_period_ms);

    // Ensure receiver stops immediately on shutdown
    rclcpp::on_shutdown([this]() {
      if (rte_rx_) {
        rte_rx_->stop();
      }
    });
  }

 private:
  std::unique_ptr<RteRxService> rte_rx_;
  std::unique_ptr<NavTxService> nav_tx_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  try {
    auto node = std::make_shared<UgvNetBridgeNode>();
    rclcpp::executors::MultiThreadedExecutor exec(rclcpp::ExecutorOptions(), 2);
    exec.add_node(node);
    exec.spin();
  } catch (const std::exception& e) {
    std::cerr << "[Error] " << e.what() << std::endl;
  }
  rclcpp::shutdown();
  return 0;
}
