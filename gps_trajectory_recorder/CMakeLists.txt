cmake_minimum_required(VERSION 3.8)
project(gps_trajectory_recorder)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(PkgConfig REQUIRED)
pkg_check_modules(YAML_CPP REQUIRED yaml-cpp)

# Generate custom messages
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/GPSTrajectoryPoint.msg"
  "msg/GPSTrajectory.msg"
  DEPENDENCIES geometry_msgs std_msgs builtin_interfaces
)

# GPS Trajectory Recorder Node
add_executable(gps_trajectory_recorder_node src/gps_trajectory_recorder_node.cpp)
ament_target_dependencies(gps_trajectory_recorder_node
  rclcpp
  std_msgs
  geometry_msgs
  sensor_msgs
  nav_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
)

# GPS Trajectory Reader Node
add_executable(gps_trajectory_reader_node src/gps_trajectory_reader_node.cpp)
ament_target_dependencies(gps_trajectory_reader_node
  rclcpp
  std_msgs
  geometry_msgs
  sensor_msgs
  nav_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
  ament_index_cpp
)
target_link_libraries(gps_trajectory_reader_node ${YAML_CPP_LIBRARIES})
target_include_directories(gps_trajectory_reader_node PRIVATE ${YAML_CPP_INCLUDE_DIRS})

# Link custom messages
rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} "rosidl_typesupport_cpp")
target_link_libraries(gps_trajectory_recorder_node "${cpp_typesupport_target}")
target_link_libraries(gps_trajectory_reader_node "${cpp_typesupport_target}")

# Install targets
install(TARGETS
  gps_trajectory_recorder_node
  gps_trajectory_reader_node
  DESTINATION lib/${PROJECT_NAME}
)

# Install launch files
install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}/
)

# Install config files
install(DIRECTORY config
  DESTINATION share/${PROJECT_NAME}/
)

# Install trajectory data directory
install(DIRECTORY trajectories
  DESTINATION share/${PROJECT_NAME}/
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_export_dependencies(rosidl_default_runtime)
ament_package()