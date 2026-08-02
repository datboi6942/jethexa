cmake_minimum_required(VERSION 3.8)
project(jethexa_controller_interfaces)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

set(msg_files
  "msg/Euler.msg"
  "msg/FeetPositions.msg"
  "msg/LegJoints.msg"
  "msg/LegPosition.msg"
  "msg/LegsJoints.msg"
  "msg/Pose.msg"
  "msg/RunActionSet.msg"
  "msg/SetHead.msg"
  "msg/State.msg"
  "msg/TransformEuler.msg"
  "msg/Traveling.msg"
)

set(srv_files
  "srv/PoseTransform.srv"
  "srv/SetPose1.srv"
  "srv/SetPose2.srv"
  "srv/SimpleMoving.srv"
  "srv/SetInt64.srv"
  "srv/SetFloat64.srv"
  "srv/SetFloat64List.srv"
)

rosidl_generate_interfaces(${PROJECT_NAME}
  ${msg_files}
  ${srv_files}
  DEPENDENCIES geometry_msgs
)

ament_export_dependencies(rosidl_default_runtime)

ament_package()
