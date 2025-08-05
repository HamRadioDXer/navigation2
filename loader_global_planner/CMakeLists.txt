cmake_minimum_required(VERSION 3.8)
project(loader_global_planner)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(nav2_core REQUIRED)
find_package(nav2_common REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(nav2_util REQUIRED)
find_package(pluginlib REQUIRED)
find_package(PCL REQUIRED)
find_package(pcl_conversions REQUIRED)

# Include directories
include_directories(
  include
  ${PCL_INCLUDE_DIRS}
)

# Library for loader global planner
add_library(${PROJECT_NAME} SHARED
  src/loader_global_planner.cpp
  src/path_planning_algorithms.cpp
  src/multi_target_planner.cpp
  src/safety_monitor.cpp
)

target_include_directories(${PROJECT_NAME}
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(${PROJECT_NAME}
  rclcpp
  rclcpp_lifecycle
  std_msgs
  geometry_msgs
  nav_msgs
  sensor_msgs
  visualization_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
  nav2_core
  nav2_costmap_2d
  nav2_util
  pluginlib
  PCL
  pcl_conversions
)

target_link_libraries(${PROJECT_NAME}
  ${PCL_LIBRARIES}
)

# Visualization node
add_executable(loader_planner_visualizer
  src/visualization/planner_visualizer.cpp
)

target_include_directories(loader_planner_visualizer
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(loader_planner_visualizer
  rclcpp
  std_msgs
  geometry_msgs
  nav_msgs
  visualization_msgs
  tf2
  tf2_ros
)

target_link_libraries(loader_planner_visualizer
  ${PROJECT_NAME}
)

# Test simulation node
add_executable(loader_simulation_node
  src/simulation/loader_simulation.cpp
)

target_include_directories(loader_simulation_node
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(loader_simulation_node
  rclcpp
  std_msgs
  geometry_msgs
  nav_msgs
  sensor_msgs
  tf2
  tf2_ros
)

target_link_libraries(loader_simulation_node
  ${PROJECT_NAME}
)

# Demo node
add_executable(loader_planner_demo
  src/demo/planner_demo.cpp
)

target_include_directories(loader_planner_demo
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(loader_planner_demo
  rclcpp
  std_msgs
  geometry_msgs
  nav_msgs
  visualization_msgs
  tf2
  tf2_ros
)

target_link_libraries(loader_planner_demo
  ${PROJECT_NAME}
)

# Plugin definition
pluginlib_export_plugin_description_file(nav2_core loader_global_planner.xml)

# Install
install(TARGETS ${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(TARGETS 
  loader_planner_visualizer
  loader_simulation_node
  loader_planner_demo
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include/
)

install(DIRECTORY
  launch
  config
  maps
  rviz
  DESTINATION share/${PROJECT_NAME}/
)

install(FILES loader_global_planner.xml
  DESTINATION share/${PROJECT_NAME}
)

# Testing
if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  find_package(ament_cmake_gtest REQUIRED)

  # Linting
  ament_lint_auto_find_test_dependencies()

  # Unit tests
  ament_add_gtest(test_loader_planner
    test/test_loader_planner.cpp
  )

  target_include_directories(test_loader_planner
    PUBLIC
      $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
      $<INSTALL_INTERFACE:include>
  )

  ament_target_dependencies(test_loader_planner
    rclcpp
    geometry_msgs
    nav_msgs
    nav2_core
    nav2_costmap_2d
    nav2_util
  )

  target_link_libraries(test_loader_planner
    ${PROJECT_NAME}
  )

  # Integration tests
  ament_add_gtest(test_multi_target_planning
    test/test_multi_target_planning.cpp
  )

  target_include_directories(test_multi_target_planning
    PUBLIC
      $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
      $<INSTALL_INTERFACE:include>
  )

  ament_target_dependencies(test_multi_target_planning
    rclcpp
    geometry_msgs
    nav_msgs
  )

  target_link_libraries(test_multi_target_planning
    ${PROJECT_NAME}
  )

  # Safety system tests
  ament_add_gtest(test_safety_monitor
    test/test_safety_monitor.cpp
  )

  target_include_directories(test_safety_monitor
    PUBLIC
      $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
      $<INSTALL_INTERFACE:include>
  )

  ament_target_dependencies(test_safety_monitor
    rclcpp
    sensor_msgs
    geometry_msgs
    nav_msgs
  )

  target_link_libraries(test_safety_monitor
    ${PROJECT_NAME}
  )
endif()

ament_export_include_directories(
  include
)

ament_export_libraries(
  ${PROJECT_NAME}
)

ament_export_dependencies(
  rclcpp
  rclcpp_lifecycle
  std_msgs
  geometry_msgs
  nav_msgs
  sensor_msgs
  visualization_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
  nav2_core
  nav2_costmap_2d
  nav2_util
  pluginlib
  PCL
  pcl_conversions
)

ament_package()