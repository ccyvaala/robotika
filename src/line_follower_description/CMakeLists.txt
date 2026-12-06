cmake_minimum_required(VERSION 3.8)
project(line_follower_description)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY urdf launch config firmware docs
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
