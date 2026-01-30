#include <rclcpp/rclcpp.hpp>
#include "ugv_net_bridge/ugv_net_bridge_node.hpp"

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<ugv_net_bridge::UgvNetBridgeNode>();
  rclcpp::executors::MultiThreadedExecutor exec(rclcpp::ExecutorOptions(), 2);
  exec.add_node(node);
  exec.spin();
  rclcpp::shutdown();
  return 0;
}
