cmake_minimum_required(VERSION 3.8)
project(ego_planner)

# ROS 2 (Jazzy) port of aeromaze planner_ws/src/EGO-Planner-V2/planner: plan_env, path_searching,
# traj_opt, traj_utils (C++ part) and plan_manage, built as one package. The sources keep their
# original folders and include paths; ROS calls go through ros1_compat.
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
# No -g: with debug info ego_replan_fsm.cpp needs more than the Pi's 4 GB RAM + 1 GB swap to compile.
# ggc params: make GCC collect garbage more often (slower compile, much lower peak memory).
set(CMAKE_CXX_FLAGS_RELEASE "-O3")
if(CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64")
  add_compile_options(-mcpu=cortex-a76 --param=ggc-min-expand=20 --param=ggc-min-heapsize=65536)
endif()
# Depth-camera input of plan_env needs cv_bridge/OpenCV; aeromaze uses the LiDAR cloud instead.
option(EGO_WITH_DEPTH "build the depth-camera input of the grid map" OFF)

find_package(ament_cmake REQUIRED)
find_package(ros1_compat REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(mavros_msgs REQUIRED)
find_package(quadrotor_msgs REQUIRED)
find_package(traj_utils REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(PCL REQUIRED COMPONENTS common)
find_package(Boost REQUIRED)

set(DEPS rclcpp std_msgs geometry_msgs nav_msgs sensor_msgs visualization_msgs mavros_msgs
         quadrotor_msgs traj_utils pcl_conversions)
if(EGO_WITH_DEPTH)
  find_package(cv_bridge REQUIRED)
  find_package(message_filters REQUIRED)
  find_package(OpenCV REQUIRED)
  list(APPEND DEPS cv_bridge message_filters)
endif()

set(INC
  plan_env/include path_searching/include traj_opt/include traj_utils/include plan_manage/include
  ${EIGEN3_INCLUDE_DIR} ${PCL_INCLUDE_DIRS} ${Boost_INCLUDE_DIRS})

add_library(ego_core STATIC
  plan_env/src/grid_map.cpp
  plan_env/src/raycast.cpp
  path_searching/src/dyn_a_star.cpp
  traj_opt/src/poly_traj_optimizer.cpp
  traj_utils/src/planning_visualization.cpp
)
target_include_directories(ego_core PUBLIC ${INC})
target_link_libraries(ego_core PUBLIC ros1_compat::ros1_compat ${PCL_LIBRARIES})
ament_target_dependencies(ego_core PUBLIC ${DEPS})
if(EGO_WITH_DEPTH)
  target_compile_definitions(ego_core PUBLIC EGO_WITH_DEPTH)
  target_link_libraries(ego_core PUBLIC ${OpenCV_LIBRARIES})
endif()

add_executable(ego_planner_node
  plan_manage/src/ego_planner_node.cpp
  plan_manage/src/ego_replan_fsm.cpp
  plan_manage/src/planner_manager.cpp
)
target_link_libraries(ego_planner_node ego_core)

add_executable(traj_server plan_manage/src/traj_server.cpp)
target_include_directories(traj_server PRIVATE ${INC})
target_link_libraries(traj_server ros1_compat::ros1_compat)
ament_target_dependencies(traj_server ${DEPS})

install(TARGETS ego_planner_node traj_server DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME} OPTIONAL)

ament_package()
