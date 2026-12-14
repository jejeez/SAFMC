cmake_minimum_required(VERSION 3.8)
project(px4ctrl)

# ROS 2 (Jazzy) port of aeromaze planner_ws/src/px4ctrl. Pi 5 = Cortex-A76.
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_FLAGS_RELEASE "-O3 -g")
if(CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64")
  add_compile_options(-mcpu=cortex-a76)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(mavros_msgs REQUIRED)
find_package(quadrotor_msgs REQUIRED)
find_package(Eigen3 REQUIRED)

add_executable(px4ctrl_node
  src/px4ctrl_node.cpp
  src/PX4CtrlFSM.cpp
  src/PX4CtrlParam.cpp
  src/controller.cpp
  src/input.cpp
)
target_include_directories(px4ctrl_node PRIVATE src include ${EIGEN3_INCLUDE_DIR})
ament_target_dependencies(px4ctrl_node
  rclcpp builtin_interfaces geometry_msgs nav_msgs sensor_msgs mavros_msgs quadrotor_msgs)

install(TARGETS px4ctrl_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

ament_package()
