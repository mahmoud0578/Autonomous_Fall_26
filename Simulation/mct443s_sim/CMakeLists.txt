cmake_minimum_required(VERSION 3.8)
project(mct443s_sim)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY urdf meshes launch rviz config world
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/lane_detection_node.py
  scripts/obstacle_detection_node.py
  scripts/lane_switcher_node.py
  scripts/motion_controller_node.py
  scripts/odom_filter_node.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
