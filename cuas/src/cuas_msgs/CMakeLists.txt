cmake_minimum_required(VERSION 3.16)
project(cuas_msgs)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 20)
endif()

find_package(ament_cmake REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(std_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/KinematicState.msg"
  "msg/TargetDesignation.msg"
  "msg/TrackUpdate.msg"
  "msg/SeekerMeasurement.msg"
  "msg/FusedTrack.msg"
  "msg/MissionMode.msg"
  "msg/EffectorCommand.msg"
  "msg/EffectorStatus.msg"
  "msg/OperatorCommand.msg"
  "msg/OffboardSetpoint.msg"
  "msg/OwnshipState.msg"
  "msg/SafetyInhibits.msg"
  "msg/RadarTrack.msg"
  "msg/RadarTrackArray.msg"
  "msg/GroundStationStatus.msg"
  "msg/CanisterStatus.msg"
  "srv/DesignateTarget.srv"
  "srv/RequestArmTakeoff.srv"
  "srv/AbortEngage.srv"
  "srv/SetOperatorClass.srv"
  DEPENDENCIES builtin_interfaces std_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
