cmake_minimum_required(VERSION 3.8)

project(vehicle_description)

find_package(ament_cmake REQUIRED)

# ============================================================
# DATA FILES
# ============================================================

install(
  DIRECTORY
    urdf
    launch
    config
    meshes
    worlds
  DESTINATION share/${PROJECT_NAME}
)

# ============================================================
# 4WD HELPER
# ============================================================

install(
  PROGRAMS
    scripts/four_wd_helper.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()