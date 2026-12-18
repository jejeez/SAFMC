cmake_minimum_required(VERSION 3.8)
project(traj_utils)
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)

# Messages of aeromaze EGO-Planner-V2 planner/traj_utils. Its C++ (planning_visualization)
# is built inside the ego_planner package.
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/DataDisp.msg"
  "msg/MINCOTraj.msg"
  "msg/PolyTraj.msg"
  DEPENDENCIES std_msgs builtin_interfaces
)
ament_export_dependencies(rosidl_default_runtime)
ament_package()
