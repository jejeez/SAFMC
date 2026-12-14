cmake_minimum_required(VERSION 2.8.3)
project(fast_lio)

SET(CMAKE_BUILD_TYPE "Release")

# C++17 required by the vendored small_gicp (third_party/small_gicp) and by
# the optional KISS-Matcher global-registration fallback.
ADD_COMPILE_OPTIONS(-std=c++17 )
set( CMAKE_CXX_FLAGS "-std=c++17 -O3" )

add_definitions(-DROOT_DIR=\"${CMAKE_CURRENT_SOURCE_DIR}/\")

set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS} -fexceptions" )
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -std=c++17 -pthread -fexceptions")

message("Current CPU archtecture: ${CMAKE_SYSTEM_PROCESSOR}")
if(CMAKE_SYSTEM_PROCESSOR MATCHES "(x86)|(X86)|(amd64)|(AMD64)" )
  include(ProcessorCount)
  ProcessorCount(N)
  message("Processer number:  ${N}")
  if(N GREATER 4)
    add_definitions(-DMP_EN)
    add_definitions(-DMP_PROC_NUM=3)
    message("core for MP: 3")
  elseif(N GREATER 3)
    add_definitions(-DMP_EN)
    add_definitions(-DMP_PROC_NUM=2)
    message("core for MP: 2")
  else()
    add_definitions(-DMP_PROC_NUM=1)
  endif()
elseif(CMAKE_SYSTEM_PROCESSOR MATCHES "(aarch64)|(arm64)|(ARM64)")
  # Orin NX: 4 cores dedicated to FAST-LIO (CPU 2-5 via taskset)
  # MP_PROC_NUM=3: 3 OpenMP worker threads + 1 main thread = 4 cores
  add_definitions(-DMP_EN)
  add_definitions(-DMP_PROC_NUM=3)
  message("ARM platform (Orin NX), core for MP: 3")
else()
  add_definitions(-DMP_PROC_NUM=1)
endif()

find_package(OpenMP QUIET)
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} ${OpenMP_CXX_FLAGS}")
set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS}   ${OpenMP_C_FLAGS}")

find_package(PythonLibs REQUIRED)
find_path(MATPLOTLIB_CPP_INCLUDE_DIRS "matplotlibcpp.h")

find_package(catkin REQUIRED COMPONENTS
  geometry_msgs
  nav_msgs
  sensor_msgs
  roscpp
  rospy
  std_msgs
  pcl_ros
  tf
  livox_ros_driver
  message_generation
  message_runtime
  eigen_conversions
)

find_package(Eigen3 REQUIRED)
find_package(PCL 1.8 REQUIRED)

# Optional: KISS-Matcher (https://github.com/MIT-SPARK/KISS-Matcher) provides the
# 6-DoF global relocalization fallback used when the 2D BBS cannot lock.
# Build it into third_party/kiss_matcher with ../../build_kiss_matcher.sh -- that
# installs into this package instead of /usr/local, so no sudo is needed and the
# workspace stays self-contained. The install tree is gitignored, so a fresh clone
# needs that script run once before the fallback is available.
# Without it the code still builds; the fallback is just compiled out.
#
# kiss_matcher_core's link interface references robin::robin and TBB::tbb, but its
# installed kiss_matcherConfig.cmake does NOT resolve them itself — the consumer
# must find them first (upstream's own examples do exactly this ordering), or
# find_package(kiss_matcher) silently fails / the generate step errors out.
# robin ships in the same local prefix; TBB is deliberately the system one, which
# is what kiss_matcher_core was compiled against -- never mix in a second TBB.
list(APPEND CMAKE_PREFIX_PATH "${CMAKE_CURRENT_SOURCE_DIR}/third_party/kiss_matcher")
find_package(robin QUIET)
find_package(TBB QUIET)
find_package(kiss_matcher QUIET)
if(kiss_matcher_FOUND AND TARGET robin::robin AND TARGET TBB::tbb)
  add_definitions(-DUSE_KISS_MATCHER)
  message(STATUS "KISS-Matcher found: 6-DoF global relocalization fallback ENABLED")
else()
  if(kiss_matcher_FOUND)
    message(STATUS "kiss_matcher found but robin::robin/TBB::tbb missing -> fallback disabled (BBS-only)")
  else()
    message(STATUS "KISS-Matcher not found: 6-DoF global relocalization fallback disabled (BBS-only)")
  endif()
  set(kiss_matcher_FOUND FALSE)
endif()

message(Eigen: ${EIGEN3_INCLUDE_DIR})

include_directories(
	${catkin_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIR}
  ${PCL_INCLUDE_DIRS}
  ${PYTHON_INCLUDE_DIRS}
  include
  third_party/small_gicp/include)

add_message_files(
  FILES
  Pose6D.msg
)

generate_messages(
 DEPENDENCIES
 geometry_msgs
 std_msgs
)

catkin_package(
  CATKIN_DEPENDS geometry_msgs nav_msgs roscpp rospy std_msgs message_runtime
  DEPENDS EIGEN3 PCL
  INCLUDE_DIRS
)

add_executable(fastlio_mapping src/laserMapping.cpp include/ikd-Tree/ikd_Tree.cpp src/preprocess.cpp)
target_link_libraries(fastlio_mapping ${catkin_LIBRARIES} ${PCL_LIBRARIES} ${PYTHON_LIBRARIES})
if(kiss_matcher_FOUND)
  target_link_libraries(fastlio_mapping kiss_matcher::kiss_matcher_core)
endif()
target_include_directories(fastlio_mapping PRIVATE ${PYTHON_INCLUDE_DIRS})

add_dependencies(fastlio_mapping
  ${${PROJECT_NAME}_EXPORTED_TARGETS}
  ${catkin_EXPORTED_TARGETS}
)
