#pragma once
#include <memory>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>

namespace ugv_net_bridge {

class UgvNetBridgeNode : public rclcpp::Node {
public:
  explicit UgvNetBridgeNode(const rclcpp::NodeOptions& options = rclcpp::NodeOptions());
  ~UgvNetBridgeNode() override;

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace ugv_net_bridge
