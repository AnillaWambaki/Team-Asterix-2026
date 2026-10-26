cmake_minimum_required(VERSION 3.8)
project(mission)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

install(
  PROGRAMS
    scripts/mission_tree.py
    scripts/mission_behaviours.py
    test/fake_robot.py
    test/run_live_test.sh
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
