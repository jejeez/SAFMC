cmake_minimum_required(VERSION 3.8)
project(epic_planner)

# ROS 2 (Jazzy) port of EPIC (github.com/SYSU-STAR/EPIC, d73c315) for pi1-swarm, built as one
# package next to ego_planner (both stay installed; run one at a time). The sources keep their
# original folders and include paths; ROS calls go through ros1_compat. MARSIM (simulator) is
# not ported. Nodes: exploration_node and epic_traj_server (EPIC's traj_server -> /position_cmd).
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
# Same memory limits as ego_planner: no -g, GCC collects garbage more often.
set(CMAKE_CXX_FLAGS_RELEASE "-O3")
set(CMAKE_C_FLAGS_RELEASE "-O3")
if(CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64")
  add_compile_options(-mcpu=cortex-a76 --param=ggc-min-expand=20 --param=ggc-min-heapsize=65536)
endif()
add_compile_options(-w)   # upstream code is very noisy; keep the log readable on the Pi

find_package(ament_cmake REQUIRED)
find_package(ros1_compat REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(quadrotor_msgs REQUIRED)
find_package(traj_utils REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(tf2 REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(PCL REQUIRED COMPONENTS common filters kdtree search segmentation)
find_package(OpenMP REQUIRED)
# OpenCV: only core + imgproc (apt libopencv-core-dev libopencv-imgproc-dev; the full libopencv-dev is not installed)
find_path(OpenCV_INCLUDE_DIRS opencv2/core.hpp PATH_SUFFIXES opencv4 REQUIRED)
set(OpenCV_LIBS opencv_core opencv_imgproc)
find_package(Boost REQUIRED)

set(DEPS rclcpp std_msgs geometry_msgs nav_msgs sensor_msgs visualization_msgs
         quadrotor_msgs traj_utils pcl_conversions tf2)

set(INC
  compat/include
  exploration_manager/include frontier_manager/include lidar_map/include pointcloud_topo/include
  lkh_tsp_solver/include minco_planner/include minco_planner/include/gcopter
  path_searching/include poly_traj/include traj_utils_cpp/include
  ${EIGEN3_INCLUDE_DIR} ${PCL_INCLUDE_DIRS} ${OpenCV_INCLUDE_DIRS} ${Boost_INCLUDE_DIRS})

# LKH TSP solver (C). LKHmain.c is the stand-alone solver's main().
file(GLOB LKH_SRCS lkh_tsp_solver/src/*.c)
list(FILTER LKH_SRCS EXCLUDE REGEX "LKHmain\.c$")
add_library(epic_lkh STATIC ${LKH_SRCS})   # includes lkh_interface.c
target_compile_options(epic_lkh PRIVATE -fcommon)
target_include_directories(epic_lkh PUBLIC lkh_tsp_solver/include)
target_link_libraries(epic_lkh PUBLIC m)

add_library(epic_core STATIC
  lidar_map/src/ikd_Tree.cpp
  lidar_map/src/sim_lio.cpp
  lidar_map/src/lidar_map_interface.cpp
  pointcloud_topo/src/parallel_bubble_astar.cpp
  pointcloud_topo/src/topo_skeleton_graph.cpp
  pointcloud_topo/src/historical_odom_graph.cpp
  pointcloud_topo/src/bubble_split.cpp
  frontier_manager/src/frontier_manager.cpp
  frontier_manager/src/global_planning.cpp
  frontier_manager/src/raycast.cpp
  frontier_manager/src/frontier_viszer.cpp
  path_searching/src/bubble_astar.cpp
  poly_traj/src/polynomial_traj.cpp
  traj_utils_cpp/src/planning_visualization.cpp
  minco_planner/src/planner_manager.cpp
  exploration_manager/src/fast_exploration_manager.cpp
)
target_include_directories(epic_core PUBLIC ${INC})
target_link_libraries(epic_core PUBLIC epic_lkh ros1_compat::ros1_compat ${PCL_LIBRARIES} ${OpenCV_LIBS} OpenMP::OpenMP_CXX)
ament_target_dependencies(epic_core PUBLIC ${DEPS})

add_executable(exploration_node
  exploration_manager/src/exploration_node.cpp
  exploration_manager/src/fast_exploration_fsm.cpp
  exploration_manager/src/fsm_utils.cpp
)
target_link_libraries(exploration_node epic_core)

add_executable(epic_traj_server minco_planner/src/traj_server.cpp)
target_include_directories(epic_traj_server PRIVATE ${INC})
target_link_libraries(epic_traj_server ros1_compat::ros1_compat)
ament_target_dependencies(epic_traj_server ${DEPS})

install(TARGETS exploration_node epic_traj_server DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME} OPTIONAL)
install(DIRECTORY lkh_tsp_solver/resource DESTINATION share/${PROJECT_NAME}/lkh)

ament_package()
