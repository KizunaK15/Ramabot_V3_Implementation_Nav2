cmake_minimum_required(VERSION 3.8)
project(rama_navigation)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY config launch maps meshes urdf worlds
  DESTINATION share/${PROJECT_NAME}
)

install(
  PROGRAMS
    scripts/mapping_odom_bridge.py
  scripts/scan_body_filter.py
    scripts/mcu_odometry_node.py
  DESTINATION lib/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/room_nav_dashboard.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
