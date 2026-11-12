# centaurus_interfaces — message, service and action definitions of the CENTAURUS coordination software.
# SD5.1. Build this package first: every other centaurus_* package depends on it.
cmake_minimum_required(VERSION 3.8)
project(centaurus_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "action/ExecuteTask.action"
  "action/MoveArm.action"
  "action/MoveBase.action"
  "srv/ComputeArmGoal.srv"
  "msg/TaskStatus.msg"
  "msg/ArmStatus.msg"
  "msg/BaseStatus.msg"
  "msg/Heartbeat.msg"
  DEPENDENCIES geometry_msgs std_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
