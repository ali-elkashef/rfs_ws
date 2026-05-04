cmake_minimum_required(VERSION 3.8)
project(test_c)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(pluginlib REQUIRED)
find_package(nav_msgs REQUIRED)

# Include headers
include_directories(include)

# Build the plugin as a shared library
add_library(grid_layer_lib SHARED
  src/grid_layer.cpp
)

ament_target_dependencies(grid_layer_lib
  rclcpp
  nav2_costmap_2d
  pluginlib
  nav_msgs
)

# Register plugin with pluginlib
pluginlib_export_plugin_description_file(nav2_costmap_2d costmap_plugins.xml)

# Install library
install(TARGETS grid_layer_lib
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

# Install headers
install(DIRECTORY include/
  DESTINATION include
)

# Install plugin XML
install(FILES costmap_plugins.xml
  DESTINATION share/${PROJECT_NAME}
)

ament_package()