cmake_minimum_required(VERSION 3.10)
project(rover_slope_layer)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(nav2_ros_common REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)

# 1. Pure C++17 elevation & slope math library
add_library(elevation_slope_grid SHARED
        src/elevation_slope_grid.cpp
)
target_compile_features(elevation_slope_grid PUBLIC cxx_std_17)
target_include_directories(elevation_slope_grid PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:include>
)

# 2. Nav2 costmap_2d plugin library
add_library(rover_slope_layer SHARED
        src/slope_layer.cpp
)
target_compile_features(rover_slope_layer PUBLIC cxx_std_17)
target_include_directories(rover_slope_layer PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:include>
)
target_link_libraries(rover_slope_layer
        elevation_slope_grid
        nav2_costmap_2d::nav2_costmap_2d_core
        nav2_ros_common::nav2_ros_common
        pluginlib::pluginlib
        rclcpp::rclcpp
        tf2::tf2
        tf2_ros::tf2_ros
        ${geometry_msgs_TARGETS}
        ${sensor_msgs_TARGETS}
)

pluginlib_export_plugin_description_file(nav2_costmap_2d slope_layer_plugin.xml)

install(
        TARGETS elevation_slope_grid rover_slope_layer
        ARCHIVE DESTINATION lib
        LIBRARY DESTINATION lib
        RUNTIME DESTINATION bin
)

install(
        DIRECTORY include/
        DESTINATION include
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(test_elevation_slope_grid
          test/test_elevation_slope_grid.cpp
  )
  if(TARGET test_elevation_slope_grid)
    target_link_libraries(test_elevation_slope_grid elevation_slope_grid)
  endif()
endif()

ament_package()