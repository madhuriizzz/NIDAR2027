cmake_minimum_required(VERSION 3.8)
project(nidar_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/DroneStatus.msg"
  "msg/FleetStatus.msg"
  "msg/Blobs.msg"
  "msg/Detection.msg"
  "msg/Survivor.msg"
  "msg/SurvivorArray.msg"
  "msg/SurvivorUpdate.msg"
  "msg/MissionStatus.msg"
  DEPENDENCIES std_msgs geometry_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
