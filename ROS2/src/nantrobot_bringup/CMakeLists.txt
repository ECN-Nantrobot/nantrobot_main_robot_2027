cmake_minimum_required(VERSION 3.8)
project(nantrobot_bringup)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch config
    DESTINATION share/${PROJECT_NAME})

install(FILES systemd/nantrobot.service
    DESTINATION share/${PROJECT_NAME}/systemd)

ament_package()
