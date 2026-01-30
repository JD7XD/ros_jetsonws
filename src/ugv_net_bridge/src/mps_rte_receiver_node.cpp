#include <arpa/inet.h>

#include <rclcpp/rclcpp.hpp>
#include <sstream>
#include <std_msgs/msg/string.hpp>
#include <string>

#include "nav_interfaces/msg/goal.hpp"
#include "nav_interfaces/msg/goals.hpp"
#include "ugv_net_comm/rte_receiver.hpp"

/**
 * @file mps_rte_receiver_node.cpp
 * @brief ROS2 node that bridges incoming RTE routes to ROS topics
 *
 * The node listens on a UDP socket for RTE fragments using @ref gis::RteReceiver,
 * reassembles complete routes and then publishes a textual summary and a
 * `nav_interfaces::msg::Goals` message containing the waypoints.
 */

using namespace std::chrono_literals;

static std::string ipv4_to_string(uint32_t ipv4_nbo) {
  in_addr a{.s_addr = ipv4_nbo};
  char buf[INET_ADDRSTRLEN] = {0};
  if (::inet_ntop(AF_INET, &a, buf, sizeof(buf)) == nullptr) return {};
  return std::string(buf);
}

/**
 * @class MpsRteReceiverNode
 * @brief Small ROS2 node wrapper around gis::RteReceiver
 *
 * Parameters (declared in constructor):
 * - bind_ip, bind_port : local UDP bind address for RTE receiver
 * - remote_ip, remote_port : optional remote filter for incoming fragments
 *
 * The node publishes:
 * - `mps/rte_summary` (std_msgs::msg::String) human-readable summary
 * - `mps/waypoints` (nav_interfaces::msg::Goals) the decoded waypoint list
 */
class MpsRteReceiverNode : public rclcpp::Node {
 public:
  MpsRteReceiverNode() : Node("mps_rte_receiver_node") {
    // Parameters
    bind_ip_ = this->declare_parameter<std::string>("bind_ip", "192.168.2.10");
    bind_port_ =
        static_cast<uint16_t>(this->declare_parameter<int>("bind_port", 4500));

    remote_ip_ =
        this->declare_parameter<std::string>("remote_ip", "192.168.2.11");
    remote_port_ = static_cast<uint16_t>(
        this->declare_parameter<int>("remote_port", 4500));

    pub_ = this->create_publisher<std_msgs::msg::String>("mps/rte_summary", 10);
    waypoints_pub_ =
        this->create_publisher<nav_interfaces::msg::Goals>("mps/waypoints", 10);

    // Build receiver with callback
    receiver_ = std::make_unique<gis::RteReceiver>(
        bind_ip_, bind_port_, remote_ip_, remote_port_,
        [this](const gis::Route& route, uint32_t src_ip_nbo,
               uint16_t src_port) { on_route(route, src_ip_nbo, src_port); });

    if (!receiver_->start()) {
      RCLCPP_FATAL(this->get_logger(), "Failed to start RTE receiver on %s:%u",
                   bind_ip_.c_str(), bind_port_);
      throw std::runtime_error("RTE receiver start failed");
    }

    RCLCPP_INFO(this->get_logger(), "RTE receiver listening on %s:%u",
                bind_ip_.c_str(), bind_port_);
  }

  ~MpsRteReceiverNode() override {
    if (receiver_) receiver_->stop();
  }

 private:
  /**
   * @brief Callback invoked when a full route is available
   * @param route Decoded Route object (waypoints assembled)
   * @param src_ip_nbo Source IPv4 address of sender (network byte order)
   * @param src_port Source UDP port (host order)
   *
   * Publishes a text summary and a `nav_interfaces::msg::Goals` message.
   */
  void on_route(const gis::Route& route, uint32_t src_ip_nbo,
                uint16_t src_port) {
    // Compose a summary line
    std::stringstream ss;
    ss << "RTE seq=" << route.sequence
       << " src=" << ipv4_to_string(route.source_ipv4) << ":"
       << route.source_port << " dst=" << ipv4_to_string(route.dest_ipv4) << ":"
       << route.dest_port << " waypoints=" << route.waypoints.size()
       << " recv_from=" << ipv4_to_string(src_ip_nbo) << ":" << src_port;

    auto msg = std_msgs::msg::String();
    msg.data = ss.str();
    pub_->publish(msg);

    // Prepare Waypoints message
    auto waypoints_msg = nav_interfaces::msg::Goals();
    waypoints_msg.mission_type = 1;  // example mission type

    // Fill in waypoints from route
    for (const auto& wp : route.waypoints) {
      nav_interfaces::msg::Goal waypoint;
      waypoint.waypoint_tag =
          wp.waypoint_tag;  // assuming route.waypoints has .tag
      waypoint.id = wp.serial_no;
      waypoint.x = wp.latitude_deg;
      waypoint.y = wp.longitude_deg;
      waypoint.z = wp.running_depth_m;
      waypoints_msg.waypoints.push_back(waypoint);
    }

    // Publish Waypoints
    waypoints_pub_->publish(waypoints_msg);

    RCLCPP_INFO(this->get_logger(), "%s", msg.data.c_str());
  }

  std::string bind_ip_;
  uint16_t bind_port_;
  std::unique_ptr<gis::RteReceiver> receiver_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_;
  std::string remote_ip_;
  uint16_t remote_port_;
  rclcpp::Publisher<nav_interfaces::msg::Goals>::SharedPtr waypoints_pub_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  try {
    auto node = std::make_shared<MpsRteReceiverNode>();
    rclcpp::spin(node);
  } catch (const std::exception& e) {
    std::cerr << "[Fatal] " << e.what() << std::endl;
  }
  rclcpp::shutdown();
  return 0;
}
