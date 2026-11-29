# Test app for the firmware components.
# It is a separate ESP-IDF project that reuses the components from ../components,
# so the tests never end up in the robot firmware.
cmake_minimum_required(VERSION 3.22)

set(EXTRA_COMPONENT_DIRS "${CMAKE_CURRENT_LIST_DIR}/../components")

# Only build main and what it depends on, not every component in ../components.
set(COMPONENTS main)

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(nantrobot_tests)
