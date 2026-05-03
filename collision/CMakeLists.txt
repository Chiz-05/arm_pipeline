cmake_minimum_required(VERSION 3.8)
project(collision)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(coal REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(pinocchio REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(urdf REQUIRED)
find_package(visualization_msgs REQUIRED)

add_library(${PROJECT_NAME} SHARED
  src/collision_checker.cpp
  src/coal_scene.cpp
  src/mesh_resource.cpp
  src/robot_collision_model.cpp
  src/robot_kinematics.cpp
)

target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

get_target_property(PINOCCHIO_INCLUDE_DIRS pinocchio::pinocchio_headers INTERFACE_INCLUDE_DIRECTORIES)
if(PINOCCHIO_INCLUDE_DIRS)
  target_include_directories(${PROJECT_NAME} BEFORE PUBLIC ${PINOCCHIO_INCLUDE_DIRS})
endif()

ament_target_dependencies(${PROJECT_NAME}
  ament_index_cpp
  geometry_msgs
  pinocchio
  rclcpp
  std_msgs
  urdf
  visualization_msgs
)

target_link_libraries(${PROJECT_NAME}
  coal::coal
  pinocchio::pinocchio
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

if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/meshs")
  install(DIRECTORY meshs
    DESTINATION share/${PROJECT_NAME}/
  )
endif()

ament_export_targets(${PROJECT_NAME}Targets HAS_LIBRARY_TARGET)
ament_export_include_directories(include)
ament_export_dependencies(
  ament_index_cpp
  coal
  geometry_msgs
  pinocchio
  rclcpp
  std_msgs
  urdf
  visualization_msgs
)

ament_package()
