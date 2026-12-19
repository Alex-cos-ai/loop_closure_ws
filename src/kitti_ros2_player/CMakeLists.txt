cmake_minimum_required(VERSION 3.8)
project(kitti_ros2_player)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)

add_executable(kitti_cloud_player src/kitti_cloud_player.cpp)
target_compile_features(kitti_cloud_player PUBLIC cxx_std_17)
ament_target_dependencies(kitti_cloud_player rclcpp sensor_msgs)

install(TARGETS kitti_cloud_player DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
install(DIRECTORY rviz_cfg DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/kitti_gt_odom.py DESTINATION lib/${PROJECT_NAME})
ament_package()
