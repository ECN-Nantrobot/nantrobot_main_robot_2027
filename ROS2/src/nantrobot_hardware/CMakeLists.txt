cmake_minimum_required(VERSION 3.8)
project(nantrobot_hardware)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(nantrobot_interfaces REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(serial_driver REQUIRED)

include_directories(include)

add_library(mcu_protocol STATIC
  src/protocol/protocol.cpp
  src/protocol/framing.cpp)
set_target_properties(mcu_protocol PROPERTIES POSITION_INDEPENDENT_CODE ON)

add_executable(mcu_bridge_node
  src/mcu_bridge_node.cpp
  src/bridge_node/settings.cpp
  src/bridge_node/diagnostics.cpp
  src/bridge_node/serial.cpp
  src/protocol/clock_sync.cpp
  src/payloads/drive.cpp
  src/payloads/gripper.cpp
  src/payloads/imu.cpp)
target_link_libraries(mcu_bridge_node mcu_protocol)
ament_target_dependencies(mcu_bridge_node rclcpp rclcpp_action nantrobot_interfaces diagnostic_msgs geometry_msgs sensor_msgs serial_driver std_msgs)

install(TARGETS mcu_bridge_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  find_package(Python3 REQUIRED COMPONENTS Interpreter Development)
  find_package(pybind11 REQUIRED)
  pybind11_add_module(_mcu test/bindings.cpp src/protocol/clock_sync.cpp)
  target_link_libraries(_mcu PRIVATE mcu_protocol rclcpp::rclcpp)
  foreach(suite protocol clock_sync)
    ament_add_pytest_test(test_${suite} test/test_${suite}.py
      APPEND_ENV PYTHONPATH=$<TARGET_FILE_DIR:_mcu>)
  endforeach()
  ament_add_pytest_test(test_bridge test/test_bridge.py
    ENV "BRIDGE_EXECUTABLE=$<TARGET_FILE:mcu_bridge_node>" TIMEOUT 120)
endif()

ament_package()
