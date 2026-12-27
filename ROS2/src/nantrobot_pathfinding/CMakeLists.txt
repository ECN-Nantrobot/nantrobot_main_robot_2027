cmake_minimum_required(VERSION 3.8)
project(nantrobot_pathfinding LANGUAGES CXX)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Type de compilation par defaut" FORCE)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(Boost REQUIRED)

# Librairie C++ principale
add_library(${PROJECT_NAME} SHARED
  src/geometry3d.cpp
  src/map.cpp
  src/path_finding.cpp
  src/path_finding_dubins.cpp
  src/path_finding_diff.cpp
  src/path_planner.cpp
)
target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_17)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(${PROJECT_NAME} PUBLIC Boost::headers)
target_compile_definitions(${PROJECT_NAME} PUBLIC NANTROBOT_ENABLE_ROS2)
ament_target_dependencies(${PROJECT_NAME} PUBLIC
  builtin_interfaces
  geometry_msgs
  nav_msgs
)

# Noeud ROS 2
add_executable(path_planner_node
  src/path_planner_node.cpp
  src/main.cpp
)
target_compile_features(path_planner_node PUBLIC cxx_std_17)
target_link_libraries(path_planner_node ${PROJECT_NAME})
ament_target_dependencies(path_planner_node
  rclcpp
  ament_index_cpp
  geometry_msgs
  nav_msgs
  std_msgs
  visualization_msgs
)

# Installation
install(DIRECTORY include/
  DESTINATION include
  PATTERN "path_planner_node.hpp" EXCLUDE
)

install(TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(TARGETS path_planner_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY data config launch
  DESTINATION share/${PROJECT_NAME}
)

ament_export_dependencies(Boost builtin_interfaces geometry_msgs nav_msgs)
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)

# Tests unitaires
if(BUILD_TESTING)
  enable_testing()
  add_executable(test_all tests/test_all.cpp)
  target_compile_features(test_all PUBLIC cxx_std_17)
  target_link_libraries(test_all ${PROJECT_NAME})
  add_test(
    NAME test_all
    COMMAND test_all
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
  )
endif()

ament_package()
