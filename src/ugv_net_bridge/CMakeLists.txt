cmake_minimum_required(VERSION 3.8)
project(ugv_net_bridge)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(nav_interfaces REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(message_bridge REQUIRED)
find_package(OpenSSL REQUIRED)
set(CMAKE_MODULE_PATH ${CMAKE_MODULE_PATH} "/usr/share/cmake/geographiclib/")
find_package(GeographicLib REQUIRED)

include_directories(include)

add_library(
  ugv_net_bridge_core SHARED
  src/encrypt_decrypt.cpp src/crypto_session.cpp # If CryptoSession has a .cpp
)
target_link_libraries(ugv_net_bridge_core
    OpenSSL::SSL
    OpenSSL::Crypto
)
target_include_directories(ugv_net_bridge_core PUBLIC include)

ament_target_dependencies(ugv_net_bridge_core rclcpp pluginlib nav_interfaces)

# Plugins library (service plugins)
add_library(
  ugv_net_bridge_plugins SHARED
  src/rte_rx_service_plugin.cpp src/nav_tx_service_plugin.cpp
  src/sonar_tx_service_plugin.cpp)

ament_target_dependencies(
  ugv_net_bridge_plugins
  rclcpp
  pluginlib
  tf2
  tf2_ros
  tf2_geometry_msgs
  nav_msgs
  std_msgs
  nav_interfaces
  GeographicLib
  message_bridge)

# Bridge node component
add_library(ugv_net_bridge_node_component SHARED src/ugv_net_bridge_node.cpp)

ament_target_dependencies(ugv_net_bridge_node_component rclcpp
                          rclcpp_components pluginlib)

target_link_libraries(ugv_net_bridge_plugins ugv_net_bridge_core)

target_link_libraries(ugv_net_bridge_node_component ugv_net_bridge_plugins
                      ugv_net_bridge_core)

rclcpp_components_register_nodes(ugv_net_bridge_node_component
                                 "ugv_net_bridge::UgvNetBridgeNode")

# Optional standalone executable
add_executable(ugv_net_bridge_node src/ugv_net_bridge_main.cpp)
target_link_libraries(ugv_net_bridge_node ugv_net_bridge_node_component)

# Link OpenSSL to core (CryptoSession lives here)
target_link_libraries(ugv_net_bridge_core
    OpenSSL::SSL
    OpenSSL::Crypto
)

# Link OpenSSL to service plugins
target_link_libraries(ugv_net_bridge_plugins
    OpenSSL::SSL
    OpenSSL::Crypto
)

# Link OpenSSL to the standalone executable
target_link_libraries(ugv_net_bridge_node
    OpenSSL::SSL
    OpenSSL::Crypto
)
install(DIRECTORY launch param DESTINATION share/${PROJECT_NAME})
# Install
install(
  TARGETS ugv_net_bridge_core ugv_net_bridge_plugins
          ugv_net_bridge_node_component ugv_net_bridge_node
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME})

install(FILES plugins.xml DESTINATION share/${PROJECT_NAME})

ament_export_dependencies(
  rclcpp
  rclcpp_components
  pluginlib
  tf2
  tf2_ros
  tf2_geometry_msgs
  nav_msgs
  std_msgs
  nav_interfaces
  GeographicLib)

# Export pluginlib plugin description so others can find these plugins
pluginlib_export_plugin_description_file(ugv_net_bridge plugins.xml)

if(BUILD_TESTING)
  add_subdirectory(test)
endif()

ament_package()
