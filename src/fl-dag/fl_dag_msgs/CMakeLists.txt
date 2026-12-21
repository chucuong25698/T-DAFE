cmake_minimum_required(VERSION 3.8)
project(fl_dag_msgs)

find_package(ament_cmake REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/BlockStatus.msg"
  "msg/CausalTrace.msg"
  "msg/RobotPose.msg"
  "msg/DAGAck.msg"
  "msg/DAGBlock.msg"
  "msg/DAGHeads.msg"
  "msg/FrontierEntity.msg"
  "msg/FrontierEvent.msg"
  "msg/FrontierObservation.msg"
  "msg/FrontierStateSnapshot.msg"
  "msg/GrowthDirection.msg"
  "msg/GraphSummary.msg"
  "msg/MissingBlock.msg"
  "msg/NetworkDecision.msg"
  "msg/RobotActivity.msg"
  "msg/RobotMissionState.msg"
  "msg/SelectorDecision.msg"
  "msg/SyncTrace.msg"
  "msg/TerritorySummary.msg"
  "msg/DecisionTrace.msg"
  "srv/GetBlock.srv"
  "srv/QueryFrontier.srv"
  DEPENDENCIES builtin_interfaces geometry_msgs std_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
