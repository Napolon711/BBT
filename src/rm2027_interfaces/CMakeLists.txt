cmake_minimum_required(VERSION 3.8)
project(rm2027_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(action_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/RefereeSummary.msg"
  "msg/SentryCommand.msg"
  "msg/RefereeIntent.msg"
  "msg/RefereeState.msg"
  "msg/RefereeResult.msg"
  "msg/AimCommand.msg"
  "msg/AimCue.msg"
  "msg/AimReceipt.msg"
  "action/NavigationTarget.action"
  DEPENDENCIES action_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
