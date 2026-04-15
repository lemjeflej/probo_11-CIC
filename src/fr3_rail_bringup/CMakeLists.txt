cmake_minimum_required(VERSION 3.8)
project(fr3_rail_bringup)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch config worlds
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS scripts/test_sequence.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME test_sequence
)

ament_package()
