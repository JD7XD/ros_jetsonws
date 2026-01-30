cmake_minimum_required(VERSION 3.8)
project(message_bridge)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Default to C++17
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

# Compile flags
add_compile_options(-Wall -Wextra -Wpedantic)

# Find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(std_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

# =============== INCLUDE DIRS ===============
include_directories(include)

# messages
rosidl_generate_interfaces(
  ${PROJECT_NAME}
  "msg/SonarPacket.msg"
  "msg/SonarEcho.msg"
  "msg/SonarObstacle.msg"
  "msg/SonarObstacles.msg"
  "msg/SonarDetection.msg"
  "msg/SonarDetectionArray.msg"
  DEPENDENCIES
  std_msgs)

add_executable(sonar_bridge_node src/sonar_bridge_node.cpp)
ament_target_dependencies(sonar_bridge_node rclcpp std_msgs)

# link generated message types to node
rosidl_target_interfaces(sonar_bridge_node ${PROJECT_NAME}
                         "rosidl_typesupport_cpp")

install(TARGETS sonar_bridge_node DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY include/ DESTINATION include/)

ament_package()
