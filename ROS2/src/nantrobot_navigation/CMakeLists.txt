cmake_minimum_required(VERSION 3.8)
project(nantrobot_navigation)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch config
    DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  # One pytest session for the whole folder, so the tests share one stack and one bag.
  ament_add_pytest_test(test_navigation test TIMEOUT 180)
endif()

ament_package()
