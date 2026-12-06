cmake_minimum_required(VERSION 3.8)
project(nantrobot_bringup)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch config
    DESTINATION share/${PROJECT_NAME})

install(PROGRAMS scripts/prune_bags.sh scripts/setup_pi.sh
    DESTINATION lib/${PROJECT_NAME})

install(FILES systemd/nantrobot.service
    DESTINATION share/${PROJECT_NAME}/systemd)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_launch_files test/test_launch_files.py)
  ament_add_pytest_test(test_prune_bags test/test_prune_bags.py)
  ament_add_pytest_test(test_setup_pi test/test_setup_pi.py)
  ament_add_pytest_test(test_robot test/test_robot.py TIMEOUT 150
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/../nantrobot_hardware/test)
endif()

ament_package()
