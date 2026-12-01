cmake_minimum_required(VERSION 3.22)
project(realman_moveit_shutdown_fix LANGUAGES CXX)

find_package(tl-expected REQUIRED CONFIG)
find_package(moveit_ros_planning 2.5.10 EXACT CONFIG REQUIRED)
add_library(moveit_trajectory_execution_manager SHARED "${MOVEIT_MANAGER_SOURCE}")
target_compile_features(moveit_trajectory_execution_manager PRIVATE cxx_std_17)
target_link_libraries(moveit_trajectory_execution_manager PRIVATE
  moveit_ros_planning::moveit_planning_scene_monitor
  rclcpp::rclcpp pluginlib::pluginlib tf2_eigen::tf2_eigen
)
set_target_properties(moveit_trajectory_execution_manager PROPERTIES VERSION 2.5.10)
install(TARGETS moveit_trajectory_execution_manager LIBRARY DESTINATION lib)
