cmake_minimum_required(VERSION 3.8)
project(planar_kinematics)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()

#  Forward kinematics node
add_executable(forward_kinematics_node
  src/forward_kinematics_node.cpp
  src/planar.cpp
)
ament_target_dependencies(forward_kinematics_node rclcpp std_msgs)

#  Inverse kinematics node (MISSING planar.cpp before)
add_executable(inverse_kinematics_node
  src/inverse_kinematics_node.cpp
  src/planar.cpp
)
ament_target_dependencies(inverse_kinematics_node rclcpp std_msgs)

#  Install
install(TARGETS
  forward_kinematics_node
  inverse_kinematics_node
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}/
)

#  Include directories
include_directories(
  include
  ${EIGEN3_INCLUDE_DIRS}
)
