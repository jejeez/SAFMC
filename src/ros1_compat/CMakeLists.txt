cmake_minimum_required(VERSION 3.8)
project(ros1_compat)
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(builtin_interfaces REQUIRED)

# Header-only roscpp shim for the aeromaze EGO-Planner-V2 port (see include/ros1_compat/ros.h).
add_library(ros1_compat INTERFACE)
target_include_directories(ros1_compat INTERFACE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(ros1_compat INTERFACE rclcpp::rclcpp ${builtin_interfaces_TARGETS})

install(DIRECTORY include/ DESTINATION include)
install(TARGETS ros1_compat EXPORT export_ros1_compat)
ament_export_targets(export_ros1_compat HAS_LIBRARY_TARGET)
ament_export_dependencies(rclcpp builtin_interfaces)
ament_package()
