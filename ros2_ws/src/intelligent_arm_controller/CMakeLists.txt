cmake_minimum_required(VERSION 3.8)
project(intelligent_arm_controller)
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(intelligent_arm_interfaces REQUIRED)
# The action server implementation follows after the simulation/controller baseline is validated.
ament_package()
