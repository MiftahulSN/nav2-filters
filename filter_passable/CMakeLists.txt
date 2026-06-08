cmake_minimum_required(VERSION 3.10)
project(passable_filter)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(nav2_util REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)

add_library(passable_filter SHARED
  src/passable_filter.cpp
)
target_include_directories(passable_filter PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_compile_features(passable_filter PUBLIC cxx_std_17)

ament_target_dependencies(passable_filter
  rclcpp nav2_costmap_2d nav2_util nav2_msgs pluginlib
  geometry_msgs nav_msgs tf2 tf2_ros tf2_geometry_msgs
)

pluginlib_export_plugin_description_file(nav2_costmap_2d
  config/plugins_passable.xml
)

install(TARGETS passable_filter
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib
)

install(DIRECTORY include/
  DESTINATION include
)

install(DIRECTORY config/
  DESTINATION share/${PROJECT_NAME}/config
)

ament_package()
