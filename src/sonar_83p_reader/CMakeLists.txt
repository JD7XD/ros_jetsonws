cmake_minimum_required(VERSION 3.5)
project(sonar_83p_reader)

set(CMAKE_POSITION_INDEPENDENT_CODE ON)
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(Qt5Widgets REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(message_bridge REQUIRED)
find_package(deltat_ros REQUIRED)

set(CMAKE_AUTOMOC ON)
set(CMAKE_AUTOUIC ON)
set(CMAKE_AUTORCC ON)
include_directories(${Qt5Widgets_INCLUDE_DIRS})
include_directories(${EIGEN3_INCLUDE_DIRS})




rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/DeltaT83P.msg"
  DEPENDENCIES std_msgs visualization_msgs
)

add_executable(obj_sonar_83p src/obj_sonar_83p.cpp)
ament_target_dependencies(obj_sonar_83p rclcpp std_msgs sensor_msgs visualization_msgs geometry_msgs message_bridge deltat_ros)

###
add_executable(sonar_83p_live src/sonar_83p_live.cpp)
ament_target_dependencies(sonar_83p_live rclcpp std_msgs sensor_msgs deltat_ros)

add_executable(sonar_83p src/sonar_83p.cpp)
ament_target_dependencies(sonar_83p rclcpp std_msgs sensor_msgs visualization_msgs geometry_msgs)

###
add_executable(new_nodexlive src/new_nodexlive.cpp)
ament_target_dependencies(new_nodexlive rclcpp std_msgs sensor_msgs visualization_msgs)
target_link_libraries(new_nodexlive Qt5::Widgets)

add_executable(new_nodexoffline src/new_nodexoffline.cpp)
ament_target_dependencies(new_nodexoffline rclcpp std_msgs sensor_msgs visualization_msgs)
target_link_libraries(new_nodexoffline Qt5::Widgets)





rosidl_target_interfaces(new_nodexlive
  ${PROJECT_NAME} "rosidl_typesupport_cpp")
rosidl_target_interfaces(new_nodexoffline
  ${PROJECT_NAME} "rosidl_typesupport_cpp")

rosidl_target_interfaces(sonar_83p
  ${PROJECT_NAME} "rosidl_typesupport_cpp")

rosidl_target_interfaces(sonar_83p_live
  ${PROJECT_NAME} "rosidl_typesupport_cpp")

rosidl_target_interfaces(obj_sonar_83p
  ${PROJECT_NAME} "rosidl_typesupport_cpp")

  
  
install(TARGETS obj_sonar_83p sonar_83p_live sonar_83p new_nodexlive new_nodexoffline
  DESTINATION lib/${PROJECT_NAME})

install(
  DIRECTORY
  launch
  data
  DESTINATION share/${PROJECT_NAME}/
)
  


ament_package()

