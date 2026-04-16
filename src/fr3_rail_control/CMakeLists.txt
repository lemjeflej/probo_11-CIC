cmake_minimum_required(VERSION 3.8)
project(fr3_rail_control)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# ── Dépendances ────────────────────────────────────────────────────────────────
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(kdl_parser REQUIRED)
find_package(orocos_kdl REQUIRED)
find_package(eigen3_cmake_module REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(rosidl_default_generators REQUIRED)

# ── Service custom ─────────────────────────────────────────────────────────────
rosidl_generate_interfaces(${PROJECT_NAME}
  "srv/IKSolve.srv"
  DEPENDENCIES geometry_msgs
)

# ── Noeud C++ : cartesian_commander ───────────────────────────────────────────
add_executable(cartesian_commander src/cartesian_commander.cpp)
ament_target_dependencies(cartesian_commander
  rclcpp std_msgs geometry_msgs kdl_parser orocos_kdl
)
rosidl_get_typesupport_target(cpp_typesupport_target
  ${PROJECT_NAME} "rosidl_typesupport_cpp")
target_link_libraries(cartesian_commander "${cpp_typesupport_target}")

install(TARGETS cartesian_commander
  DESTINATION lib/${PROJECT_NAME}
)

# ── Noeud C++ : cic_commander ─────────────────────────────────────────────────
add_executable(cic_commander src/cic_commander.cpp)
ament_target_dependencies(cic_commander
  rclcpp std_msgs geometry_msgs sensor_msgs kdl_parser orocos_kdl
)
target_link_libraries(cic_commander Eigen3::Eigen)

install(TARGETS cic_commander
  DESTINATION lib/${PROJECT_NAME}
)

# ── Noeuds Python ──────────────────────────────────────────────────────────────
# Note: ament_python_install_package n'est pas appelé ici car
# rosidl_generate_interfaces crée déjà le target Python pour fr3_rail_control.
# Les scripts sont installés directement comme exécutables.

install(PROGRAMS fr3_rail_control/mission_coordinator.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME mission_coordinator
)
install(PROGRAMS fr3_rail_control/cic_mission_coordinator.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME cic_mission_coordinator
)
install(PROGRAMS fr3_rail_control/pose_gui.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME pose_gui
)

# ── Launch ────────────────────────────────────────────────────────────────────
install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
