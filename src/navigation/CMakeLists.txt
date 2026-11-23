cmake_minimum_required(VERSION 3.8)
project(navigation)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY
    config
    maps
    behavior_trees
    launch
  DESTINATION share/${PROJECT_NAME}
)

install(
  PROGRAMS
    scripts/mapping_run.py
    scripts/scan_level_filter.py
    scripts/mission_manager.py
    scripts/mission_logic.py
    scripts/checkpoint_mission.py
    scripts/checkpoint_logic.py
    scripts/offloader.py
    scripts/mission_run.py
    scripts/test_offloader.py
    scripts/record_station.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
