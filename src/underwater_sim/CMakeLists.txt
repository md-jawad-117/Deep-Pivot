cmake_minimum_required(VERSION 3.8)
project(underwater_sim)

find_package(ament_cmake REQUIRED)

install(DIRECTORY
  worlds
  models
  launch
  config
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/tilt_allocator.py
  scripts/mission_control.py
  scripts/record_dive.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
