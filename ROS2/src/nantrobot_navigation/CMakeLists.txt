cmake_minimum_required(VERSION 3.8)
project(nantrobot_navigation)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch config
    DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  foreach(suite path_tracking local_costmap)
    ament_add_pytest_test(test_${suite} test/test_${suite}.py TIMEOUT 120)
  endforeach()
endif()

ament_package()
