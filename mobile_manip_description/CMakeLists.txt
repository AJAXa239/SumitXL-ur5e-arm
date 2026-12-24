cmake_minimum_required(VERSION 3.8)
project(mobile_manip_description)

find_package(ament_cmake REQUIRED)

install(DIRECTORY behavior_trees urdf launch config worlds meshes maps
  DESTINATION share/${PROJECT_NAME})

install(PROGRAMS scripts/cube_detector.py scripts/pick_cube.py DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/cube_detector.py scripts/pick_cube.py DESTINATION lib/${PROJECT_NAME})
ament_package()
