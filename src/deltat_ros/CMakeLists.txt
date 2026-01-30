cmake_minimum_required(VERSION 3.8)
project(deltat_ros)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(marine_acoustic_msgs REQUIRED)
find_package(rosidl_default_runtime REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(OpenCV REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(message_bridge REQUIRED)

# =============== INCLUDE DIRS ===============
include_directories(include)

# messages
rosidl_generate_interfaces(${PROJECT_NAME} "msg/DeltaT83P.msg"
                           "msg/DeltaT83B.msg" DEPENDENCIES std_msgs)

add_executable(deltat_client_node src/deltat_client_node.cpp)
ament_target_dependencies(deltat_client_node rclcpp std_msgs sensor_msgs
                          marine_acoustic_msgs)

add_executable(deltat_tcp_client_node src/deltat_tcp_client_node.cpp)
ament_target_dependencies(deltat_tcp_client_node rclcpp std_msgs sensor_msgs
                          marine_acoustic_msgs)
install(TARGETS deltat_client_node deltat_tcp_client_node
        DESTINATION lib/${PROJECT_NAME})

# link generated message types to node
rosidl_target_interfaces(deltat_client_node ${PROJECT_NAME}
                         "rosidl_typesupport_cpp")

rosidl_target_interfaces(deltat_tcp_client_node ${PROJECT_NAME}
                         "rosidl_typesupport_cpp")
install(DIRECTORY include/ DESTINATION include/)

install(
  DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
