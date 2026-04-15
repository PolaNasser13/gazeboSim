cmake_minimum_required(VERSION 3.8)
project(ugv_rover)

find_package(ament_cmake REQUIRED)

install(DIRECTORY
  launch
  urdf
  meshes
  config
  DESTINATION share/${PROJECT_NAME}
)

# Install launch files – note the correct filename: display.launch.py (not display_launch.py)
install(PROGRAMS
  launch/gazebo_launch.py
  launch/display.launch.py
  DESTINATION lib/${PROJECT_NAME}
)

# Install Python scripts (executables) – ros2 run looks in lib/${PROJECT_NAME}
install(PROGRAMS
  scripts/ugv_cmd_vel_bridge.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
