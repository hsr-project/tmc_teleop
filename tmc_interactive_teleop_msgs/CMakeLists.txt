cmake_minimum_required(VERSION 3.5)
project(tmc_interactive_teleop_msgs)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)

set(msg_files
  "msg/ControlGroupState.msg"
  "msg/ControlGroupStates.msg"
)

set(srv_files
  "srv/ListControlGroup.srv"
  "srv/Reset.srv"
  "srv/SwitchControlGroup.srv"
)

rosidl_generate_interfaces(${PROJECT_NAME}
  ${msg_files}
  ${srv_files}
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()


