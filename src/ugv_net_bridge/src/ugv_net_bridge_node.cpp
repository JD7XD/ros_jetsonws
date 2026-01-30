#include "ugv_net_bridge/ugv_net_bridge_node.hpp"

#include <pluginlib/class_loader.hpp>
#include <rclcpp_components/register_node_macro.hpp>

#include "ugv_net_bridge/bridge_service.hpp"

namespace ugv_net_bridge {

struct UgvNetBridgeNode::Impl {
  explicit Impl(rclcpp::Node* node)
    : node(node)
    , loader("ugv_net_bridge", "ugv_net_bridge::BridgeService") {}

  rclcpp::Node* node;
  pluginlib::ClassLoader<BridgeService> loader;
  std::vector<std::shared_ptr<BridgeService>> services;
};

UgvNetBridgeNode::UgvNetBridgeNode(const rclcpp::NodeOptions& options)
  : rclcpp::Node("ugv_net_bridge_node", options)
  , impl_(std::make_unique<Impl>(this)) {

  // Which service plugins to load
  std::vector<std::string> plugin_classes =
      this->declare_parameter<std::vector<std::string>>(
        "plugin_classes",
        {
          "ugv_net_bridge::RteRxServicePlugin",
          "ugv_net_bridge::NavTxServicePlugin"
        });

  RCLCPP_INFO(this->get_logger(), "Loading %zu bridge service plugin(s)", plugin_classes.size());
  for (const auto& cls : plugin_classes) {
    try {
      auto srv = impl_->loader.createSharedInstance(cls);
      srv->configure(this);
      srv->start();
      RCLCPP_INFO(this->get_logger(), "Loaded and started plugin: %s", cls.c_str());
      impl_->services.emplace_back(std::move(srv));
    } catch (const std::exception& e) {
      RCLCPP_FATAL(this->get_logger(),
                   "Failed to load/start plugin [%s]: %s", cls.c_str(), e.what());
      throw;
    }
  }

  // Graceful shutdown
  rclcpp::on_shutdown([this]() {
    for (auto& s : impl_->services) {
      try { s->stop(); } catch (...) {}
    }
  });
}

UgvNetBridgeNode::~UgvNetBridgeNode() {
  for (auto& s : impl_->services) {
    try { s->stop(); } catch (...) {}
  }
}

}  // namespace ugv_net_bridge

RCLCPP_COMPONENTS_REGISTER_NODE(ugv_net_bridge::UgvNetBridgeNode)
