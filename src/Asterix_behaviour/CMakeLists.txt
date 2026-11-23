cmake_minimum_required(VERSION 3.8)
project(asterix_behaviour)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY
    config
    trees
    launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
