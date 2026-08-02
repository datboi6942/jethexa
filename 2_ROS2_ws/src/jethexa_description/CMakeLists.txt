cmake_minimum_required(VERSION 3.8)
project(jethexa_description)

find_package(ament_cmake REQUIRED)

install(DIRECTORY meshes urdf gazebo rviz launch config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
