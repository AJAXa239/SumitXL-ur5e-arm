cmake_minimum_required(VERSION 3.8)
project(mobile_manip_bt)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(behaviortree_cpp REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(std_srvs REQUIRED)

add_executable(bt_runner src/bt_runner.cpp)
ament_target_dependencies(bt_runner
  ament_index_cpp rclcpp rclcpp_action behaviortree_cpp nav2_msgs std_srvs)

install(TARGETS bt_runner DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY trees DESTINATION share/${PROJECT_NAME})

ament_package()
