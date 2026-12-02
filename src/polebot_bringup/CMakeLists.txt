cmake_minimum_required(VERSION 3.8)
project(polebot_bringup)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

install(
  PROGRAMS
    scripts/cmd_vel_safety_gate.py
    scripts/safety_supervisor_node.py
    scripts/hardware_discovery_node.py
    scripts/plugin_manager.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
