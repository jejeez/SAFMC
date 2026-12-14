cmake_minimum_required(VERSION 3.8)
project(fsm_safmc_swarm)

# Steps 1 to 6 of plan.md: the Python core, its C++ version, msg/, map_node and explorer_node.
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
# No fused multiply-add: the results must equal the Python version's, to the last cell.
add_compile_options(-Wall -Wextra -Wno-psabi -ffp-contract=off)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME} msg/TriStateMap.msg DEPENDENCIES std_msgs nav_msgs)

add_library(map_env STATIC
  map_env/src/coverage_map.cpp
  map_env/src/camera_footprint.cpp)
target_include_directories(map_env PUBLIC map_env/include)

add_library(exploration STATIC
  exploration/src/path_search.cpp
  exploration/src/frontier.cpp
  exploration/src/target_selector.cpp
  exploration/src/yaw_planner.cpp)
target_include_directories(exploration PUBLIC exploration/include)
target_link_libraries(exploration map_env)
# GCC 13 false alarm about an empty std::optional.
target_compile_options(exploration PRIVATE -Wno-maybe-uninitialized)

add_library(explorer_fsm STATIC explore_manage/src/explorer_fsm.cpp)
target_include_directories(explorer_fsm PUBLIC explore_manage/include)
target_link_libraries(explorer_fsm exploration)

add_executable(map_node explore_manage/src/map_node.cpp)
rosidl_get_typesupport_target(msg_typesupport ${PROJECT_NAME} rosidl_typesupport_cpp)
target_link_libraries(map_node map_env ${msg_typesupport}
  rclcpp::rclcpp ${std_msgs_TARGETS} ${sensor_msgs_TARGETS} ${nav_msgs_TARGETS}
  ${geometry_msgs_TARGETS} ${visualization_msgs_TARGETS})

add_executable(explorer_node explore_manage/src/explorer_node.cpp)
target_link_libraries(explorer_node explorer_fsm ${msg_typesupport}
  rclcpp::rclcpp ${std_msgs_TARGETS} ${nav_msgs_TARGETS} ${geometry_msgs_TARGETS})

install(TARGETS map_node explorer_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_core test ENV PYTHONDONTWRITEBYTECODE=1 TIMEOUT 300)

  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_golden test/test_golden.cpp TIMEOUT 300)
  target_link_libraries(test_golden explorer_fsm)
  target_compile_definitions(test_golden PRIVATE
    GOLDEN_DIR="${CMAKE_CURRENT_SOURCE_DIR}/test/golden")

  ament_add_gtest(test_footprint test/test_footprint.cpp)
  target_include_directories(test_footprint PRIVATE map_env/include)

  ament_add_gtest(test_supervisor test/test_supervisor.cpp)
  target_include_directories(test_supervisor PRIVATE explore_manage/include)
endif()

ament_package()
