cmake_minimum_required(VERSION 3.8)
project(nantrobot_control)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(ruckig REQUIRED)
find_package(nantrobot_interfaces REQUIRED)

include_directories(include)

add_executable(gripper_mux
  src/gripper_mux.cpp
  src/gripper_mux/locks.cpp
  src/gripper_mux/rotate.cpp
  src/gripper_mux/suction.cpp)
ament_target_dependencies(gripper_mux rclcpp rclcpp_action std_msgs nantrobot_interfaces)

add_executable(velocity_smoother src/velocity_smoother.cpp)
ament_target_dependencies(velocity_smoother rclcpp geometry_msgs)
target_link_libraries(velocity_smoother ruckig::ruckig)

install(DIRECTORY launch config
    DESTINATION share/${PROJECT_NAME})

install(TARGETS gripper_mux velocity_smoother
    DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_command_pipeline test/test_command_pipeline.py TIMEOUT 120)
  ament_add_pytest_test(test_gripper_mux test/test_gripper_mux.py
    ENV "MUX_EXECUTABLE=$<TARGET_FILE:gripper_mux>" TIMEOUT 120)
  ament_add_pytest_test(test_velocity_smoother test/test_velocity_smoother.py
    ENV "SMOOTHER_EXECUTABLE=$<TARGET_FILE:velocity_smoother>" TIMEOUT 120)
endif()

ament_package()
