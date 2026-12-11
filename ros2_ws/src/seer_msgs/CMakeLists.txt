cmake_minimum_required(VERSION 3.8)
project(seer_msgs)
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/ModuleCard.msg" "msg/ModuleList.msg" "msg/ModuleCommand.msg" "msg/ThrusterPWM.msg"
  "msg/VehicleState.msg" "msg/SystemAlert.msg" "msg/AutopilotState.msg"
  "srv/PlugModule.srv" "srv/UnplugModule.srv" "srv/SetMode.srv" DEPENDENCIES std_msgs)
ament_package()
