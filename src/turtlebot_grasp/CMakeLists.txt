cmake_minimum_required(VERSION 3.8)
project(turtlebot_grasp)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
    add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)

add_executable(grasp src/main.cpp src/grasp.cpp)

ament_target_dependencies(grasp
  rclcpp
  geometry_msgs
  sensor_msgs
  std_srvs
  tf2_geometry_msgs
  tf2_ros
  moveit_ros_planning_interface
)
include_directories(include/)

if(BUILD_TESTING)
    find_package(ament_lint_auto REQUIRED)
    set(ament_cmake_copyright_FOUND TRUE)
    set(ament_cmake_cpplint_FOUND TRUE)
    ament_lint_auto_find_test_dependencies()
endif()

install(TARGETS
  grasp
  DESTINATION lib/${PROJECT_NAME})

ament_package()
