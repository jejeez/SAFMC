cmake_minimum_required(VERSION 3.8)
project(quadrotor_msgs)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

# Ported from aeromaze planner_ws/src/EGO-Planner-V2/utils/quadrotor_msgs (ROS 1).
# Only what px4ctrl needs so far; add EGO-Planner's messages here when it is ported.
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/PositionCommand.msg"
  "msg/TakeoffLand.msg"
  "msg/Px4ctrlDebug.msg"
  "msg/GoalSet.msg"
  DEPENDENCIES std_msgs geometry_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
