#include <map>
#include <mutex>
#include <set>
#include <sstream>
#include <string>
#include <vector>

#include <arpa/inet.h>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

#include <pluginlib/class_list_macros.hpp>

#include "nav_interfaces/msg/goal.hpp"
#include "nav_interfaces/msg/goals.hpp"
#include "ugv_net_bridge/rte_message.hpp"
#include "ugv_net_bridge/udp_socket.hpp"
#include "ugv_net_bridge/rte_receiver.hpp"

#include "ugv_net_bridge/bridge_service.hpp"

namespace {

static std::string ipv4_to_string(uint32_t ipv4_nbo) {
  in_addr a{.s_addr = ipv4_nbo};
  char buf[INET_ADDRSTRLEN] = {0};
  const char* s = ::inet_ntop(AF_INET, &a, buf, sizeof(buf));
  return s ? std::string(s) : std::string();
}

}  // namespace

namespace ugv_net_bridge {

class RteRxServicePlugin final : public BridgeService {
  using GoalsMsg = nav_interfaces::msg::Goals;

  struct AccumulatedRoute {
    uint8_t fragment_count = 0;
    std::set<uint8_t> received_fragments;
    std::set<uint64_t> wp_ids;
    std::vector<gis::Waypoint> waypoints;
  };

public:
  RteRxServicePlugin() = default;
  ~RteRxServicePlugin() override { stop(); }

  void configure(rclcpp::Node* node) override {
    node_ = node;

    // Declare parameters (same keys as your original node)
    rte_bind_ip_   = node_->declare_parameter<std::string>("rte.bind_ip", "0.0.0.0");
    rte_bind_port_ = static_cast<uint16_t>(node_->declare_parameter<int>("rte.bind_port", 4500));
    rte_accept_ip_ = node_->declare_parameter<std::string>("rte.accept_ip", "192.168.2.12");
    rte_accept_port_ = static_cast<uint16_t>(node_->declare_parameter<int>("rte.accept_port", 0));
    enable_encryption_ =
            node_->declare_parameter<bool>("rte.enable_encryption", false);

    summary_pub_ = node_->create_publisher<std_msgs::msg::String>("mps/rte_summary", 10);
    waypoints_pub_ = node_->create_publisher<GoalsMsg>("mps/waypoints", 10);

    // Prepare receiver (but don't start until start() is called)
    receiver_ = std::make_unique<gis::RteReceiver>(
      rte_bind_ip_, rte_bind_port_, rte_accept_ip_, rte_accept_port_,
      [this](const gis::Route& route, uint32_t src_ip_nbo, uint16_t src_port) {
        this->on_route(route, src_ip_nbo, src_port);
      },
      enable_encryption_
    );
  }

  void start() override {
    if (!receiver_) return;
    if (!receiver_->start()) {
      RCLCPP_FATAL(node_->get_logger(),
                   "RTE receiver start failed (check bind_ip/port and accept_ip/port)");
      throw std::runtime_error("RTE receiver start failed");
    }
    RCLCPP_INFO(node_->get_logger(), "RTE receiver listening on %s:%u",
                rte_bind_ip_.c_str(), rte_bind_port_);
  }

  void stop() override {
    if (receiver_) receiver_->stop();
  }

  std::string get_name() const override { return "RteRxServicePlugin"; }

private:
  static uint64_t waypoint_id(const gis::Waypoint& wp) {
    uint64_t lat = static_cast<uint64_t>(wp.latitude_deg * 1e6);
    uint64_t lon = static_cast<uint64_t>(wp.longitude_deg * 1e6);
    return (lat << 32) | lon;
  }

  void on_route(const gis::Route& route, uint32_t src_ip_nbo, uint16_t src_port) {
    // Log route fragment summary
    std::stringstream ss;
    ss << "RTE seq=" << route.sequence
       << " frag_idx=" << static_cast<int>(route.fragment_index) << "/"
       << static_cast<int>(route.fragment_count)
       << " waypoints=" << route.waypoints.size()
       << " src=" << ipv4_to_string(route.source_ipv4) << ":" << route.source_port
       << " dst=" << ipv4_to_string(route.dest_ipv4) << ":" << route.dest_port
       << " recv_from=" << ipv4_to_string(src_ip_nbo) << ":" << src_port;
    auto summary = std_msgs::msg::String();
    summary.data = ss.str();
    summary_pub_->publish(summary);
    RCLCPP_INFO(node_->get_logger(), "%s", summary.data.c_str());

    // Fragment accumulation
    GoalsMsg full_goals;
    bool route_complete = false;

    {
      std::lock_guard<std::mutex> lock(accum_mutex_);
      auto& accum = accum_map_[route.sequence];

      if (accum.received_fragments.empty()) {
        RCLCPP_INFO(node_->get_logger(),
                    "[RTE] Initialized accumulation for seq %u, expecting ~%u waypoints over %u fragments",
                    route.sequence,
                    static_cast<unsigned>(route.waypoints.size()),
                    static_cast<unsigned>(route.fragment_count));
      }

      accum.fragment_count = route.fragment_count;
      accum.received_fragments.insert(route.fragment_index);

      for (const auto& wp : route.waypoints) {
        if (accum.wp_ids.insert(waypoint_id(wp)).second)
          accum.waypoints.push_back(wp);
      }

      RCLCPP_INFO(node_->get_logger(),
                  "[RTE] Accumulated %zu/%u fragments so far for seq %u (total waypoints=%zu)",
                  accum.received_fragments.size(),
                  static_cast<unsigned>(accum.fragment_count),
                  route.sequence, accum.waypoints.size());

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

    if (route_complete) {
      RCLCPP_INFO(node_->get_logger(),
                  "RTE seq=%u complete with %zu waypoints — publishing.",
                  route.sequence, full_goals.waypoints.size());
      waypoints_pub_->publish(full_goals);
    }
  }

  // Params
  std::string rte_bind_ip_;
  uint16_t rte_bind_port_{4500};
  std::string rte_accept_ip_;
  uint16_t rte_accept_port_{0};

  // State
  rclcpp::Node* node_{nullptr};
  std::unique_ptr<gis::RteReceiver> receiver_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr summary_pub_;
  rclcpp::Publisher<GoalsMsg>::SharedPtr waypoints_pub_;

  std::map<uint32_t, AccumulatedRoute> accum_map_;
  std::mutex accum_mutex_;

  bool enable_encryption_{false};
};

}  // namespace ugv_net_bridge

PLUGINLIB_EXPORT_CLASS(ugv_net_bridge::RteRxServicePlugin, ugv_net_bridge::BridgeService)
