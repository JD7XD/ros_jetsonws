#pragma once
#include <memory>
#include <string>
#include <rclcpp/rclcpp.hpp>

namespace ugv_net_bridge {

class BridgeService {
public:
  virtual ~BridgeService() = default;

  // Called once after creation to wire into a node and declare/read params.
  virtual void configure(rclcpp::Node* node) = 0;

  // Start/stop any background work, sockets, subscriptions, etc.
  virtual void start() = 0;
  virtual void stop() = 0;

  // Optional: a human-readable name for logging/debug
  virtual std::string get_name() const = 0;
};

}  // namespace ugv_net_bridge
