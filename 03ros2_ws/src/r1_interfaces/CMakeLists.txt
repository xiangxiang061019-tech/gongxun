cmake_minimum_required(VERSION 3.8)
project(r1_interfaces)
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/DiagSnapshot.msg"
  "msg/MissionStatus.msg"
  "msg/RobotState.msg"
  "msg/TaskCode.msg"
  "msg/TaskProgress.msg"
  "msg/VisionMaterials.msg"
  "msg/VisionRings.msg"
  "msg/VisionTurntable.msg"
  "srv/ArmCmd.srv"
  "srv/OpsCtrl.srv"
  "srv/SelectStartZone.srv"
  "srv/ServoCmd.srv"
  "srv/SysCtrl.srv"
  "srv/TrajCtrl.srv"
  "srv/UploadTrajectory.srv"
  "action/RunMission.action"
)
ament_export_dependencies(rosidl_default_runtime)
ament_package()
