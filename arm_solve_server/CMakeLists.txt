cmake_minimum_required(VERSION 3.8)
project(arm_solve_server)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(collision REQUIRED)
find_package(eigen3_cmake_module REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(engineer_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(math_util REQUIRED)
find_package(moveit_core REQUIRED)
find_package(moveit_ros_planning REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(moveit_visual_tools REQUIRED)
find_package(planner REQUIRED)
find_package(planning_pipeline REQUIRED)
find_package(robot_config REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(types REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(visualization_msgs REQUIRED)

add_library(${PROJECT_NAME} SHARED
  src/arm_solve_server.cpp
  src/arm_solve_server_config.cpp
  src/collision_construction.cpp
  src/initialize.cpp
  src/param_callback.cpp
  src/publisher.cpp
)

target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(${PROJECT_NAME}
  collision
  eigen3_cmake_module
  engineer_interfaces
  geometry_msgs
  math_util
  moveit_core
  moveit_ros_planning
  moveit_ros_planning_interface
  moveit_visual_tools
  planner
  planning_pipeline
  robot_config
  rclcpp
  rclcpp_action
  rclcpp_components
  tf2
  tf2_eigen
  tf2_geometry_msgs
  types
  rcl_interfaces
  visualization_msgs
)

rclcpp_components_register_node(${PROJECT_NAME}
  PLUGIN "arm_solve_server::ArmSolveServer"
  EXECUTABLE arm_solve_server_node
)

install(TARGETS ${PROJECT_NAME}
  EXPORT ${PROJECT_NAME}Targets
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(DIRECTORY include/
  DESTINATION include
)

install(DIRECTORY config/
  DESTINATION share/${PROJECT_NAME}/config
)

install(DIRECTORY launch/
  DESTINATION share/${PROJECT_NAME}/launch
)

ament_export_targets(${PROJECT_NAME}Targets HAS_LIBRARY_TARGET)
ament_export_include_directories(include)
ament_export_dependencies(
  collision
  eigen3_cmake_module
  engineer_interfaces
  geometry_msgs
  math_util
  moveit_core
  moveit_ros_planning
  moveit_ros_planning_interface
  moveit_visual_tools
  planner
  planning_pipeline
  robot_config
  rclcpp
  rclcpp_action
  rclcpp_components
  tf2
  tf2_eigen
  tf2_geometry_msgs
  types
  rcl_interfaces
  visualization_msgs
)

ament_package()
