cmake_minimum_required(VERSION 3.8)
project(my_auto_sensors)

find_package(ament_cmake REQUIRED)

install(PROGRAMS
  my_auto_sensors/multi_ir.py
  my_auto_sensors/tof.py
  my_auto_sensors/obstacle_detect.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
