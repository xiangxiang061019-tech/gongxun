cmake_minimum_required(VERSION 3.8)
project(r1_interfaces)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(action_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/MotionSegment.msg"
  "msg/SegmentCommand.msg"
  "msg/SegmentStatus.msg"
  "msg/CameraStatus.msg"
  "msg/TaskCode.msg"
  "msg/TaskProgress.msg"
  "msg/Material.msg"
  "msg/MaterialDetection.msg"
  "msg/RingObs.msg"
  "msg/RingStationDetection.msg"
  "msg/TurntableDetection.msg"
  "msg/PickupDetection.msg"
  "msg/Overlay.msg"
  "msg/OverlaySet.msg"
  "msg/MissionStatus.msg"
  "action/RunMission.action"
  "srv/SelectStartZone.srv"
  "srv/SetMotionEnabled.srv"
  "srv/ArmCommand.srv"
  "srv/OpsCommand.srv"
  "srv/MotorDebug.srv"
  "srv/RotateToYaw.srv"
  "srv/MoveToPose.srv"
  "srv/SetVisionMode.srv"
  DEPENDENCIES
    std_msgs
    geometry_msgs
    builtin_interfaces
    action_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
