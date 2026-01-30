cmake_minimum_required(VERSION 3.5)
project(nav_interfaces)

# Default to C99
if(NOT CMAKE_C_STANDARD)
  set(CMAKE_C_STANDARD 99)
endif()

# Default to C++14
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
# uncomment the following section in order to fill in further dependencies
# manually. find_package(<dependency> REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(
  ${PROJECT_NAME}
  "msg/NodeHealthStatus.msg"
  "msg/SystemHealthStatus.msg"
  "msg/Waypoint.msg"
  "msg/Waypoints.msg"
  "msg/Waypose.msg"
  "msg/Obstacle.msg"
  "msg/Obstacles.msg"
  "msg/FLSObstacle.msg"
  "msg/FLSObstacles.msg"
  "msg/GoalResult.msg"
  "msg/CrossedWaypoint.msg"
  "msg/Configuration.msg"
  "msg/Configurations.msg"
  "msg/MissionControl.msg"
  "msg/Depth.msg"
  "msg/KeyValuePair.msg"
  "msg/HealthStatus.msg"
  "msg/HealthStatusCodes.msg"
  "msg/Goal.msg"
  "msg/Goals.msg"
  "msg/MissionType.msg"
  "srv/SafetyMargin.srv"
  "srv/StopNavigation.srv"
  "srv/ControlNav.srv"
  "srv/SaveMap.srv"
  "srv/LoadMap.srv"
  "srv/ResetPlanner.srv"
  "srv/SetMissionMode.srv"
  "action/NavigateThroughPoints.action"
  "action/ComputePathThroughNewVisiblePoses.action"
  "action/ReplanInvalidPaths.action"
  "action/DubinsInterpolation.action"
  "action/TruncateGlobalPath.action"
  "action/PathAccumulator.action"
  DEPENDENCIES
  builtin_interfaces
  nav_msgs
  geometry_msgs)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights uncomment
  # the line when a copyright and license is not present in all source files
  # set(ament_cmake_copyright_FOUND TRUE) the following line skips cpplint (only
  # works in a git repo) uncomment the line when this package is not in a git
  # repo set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
