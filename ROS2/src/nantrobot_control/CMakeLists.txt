cmake_minimum_required(VERSION 3.8)
project(nantrobot_control)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)

include_directories(include)

add_executable(motion_supervisor_node
  src/supervisor_node.cpp)
ament_target_dependencies(motion_supervisor_node rclcpp geometry_msgs nav_msgs)

install(TARGETS motion_supervisor_node
    DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch config
    DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_follow_path test/motion/test_follow_path.py TIMEOUT 60
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/test/motion)
  ament_add_pytest_test(test_motion_supervisor test/motion/test_supervisor.py
    ENV "SUPERVISOR_EXECUTABLE=$<TARGET_FILE:motion_supervisor_node>" TIMEOUT 30)
endif()

ament_package()
