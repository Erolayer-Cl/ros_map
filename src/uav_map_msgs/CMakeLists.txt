cmake_minimum_required(VERSION 3.8)
project(uav_map_msgs)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/MissionStatus.msg"
  "msg/Wall.msg"
  "msg/WallArray.msg"
  "msg/ObstacleSectors.msg"
  "msg/PriorMapStatus.msg"
  "srv/LoadMap.srv"
  "srv/SetRoute.srv"
  DEPENDENCIES std_msgs geometry_msgs
)

ament_package()
