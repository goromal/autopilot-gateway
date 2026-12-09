cmake_minimum_required(VERSION 3.8)
project(autopilot_gateway_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/FlatSetpoint.msg"
  "msg/Keepalive.msg"
  "msg/ContingencyRoute.msg"
  "msg/VehicleState.msg"
  "msg/StatusText.msg"
  "msg/GatewayStatus.msg"
  "msg/ContingencyStatus.msg"
  "srv/AcquireControl.srv"
  "srv/ReleaseControl.srv"
  "srv/Command.srv"
  DEPENDENCIES builtin_interfaces geometry_msgs nav_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
