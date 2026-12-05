cmake_minimum_required(VERSION 3.16)
project(raitdog_parameter_identification_standalone LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(NOT CMAKE_SYSTEM_NAME STREQUAL "Linux")
  message(FATAL_ERROR
    "The Tronlong standalone executable requires Linux SocketCAN; "
    "configure it with the Tronlong aarch64 toolchain")
endif()

option(RAITDOG_IDENTIFICATION_BUILD_TESTS
  "Build standalone parameter-identification tests" OFF)

find_package(Threads REQUIRED)
find_package(yaml-cpp REQUIRED)

# The board-side executable owns a CAN interface directly.  It intentionally
# does not find ament/ROS 2: the Tronlong image only runs this executable and
# the real-time gateway, while ROS 2 remains on the host side.
set(MOTOR_CONTROL_BUILD_TESTS OFF CACHE BOOL "" FORCE)
set(MOTOR_CONTROL_BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
set(MOTOR_CONTROL_ENABLE_SOCKETCAN ON CACHE BOOL "" FORCE)
add_subdirectory(
  ../../../libraries/motor_control
  ${CMAKE_CURRENT_BINARY_DIR}/motor_control
)

add_library(raitdog_identification_runner STATIC
  ../src/single_module_identification.cpp
)
target_include_directories(raitdog_identification_runner PUBLIC
  ${CMAKE_CURRENT_SOURCE_DIR}/../src
)
target_link_libraries(raitdog_identification_runner PUBLIC
  motor_control::motor_control
  yaml-cpp
  Threads::Threads
)

add_executable(single_module_identification
  ../src/single_module_identification_main.cpp
)
target_link_libraries(single_module_identification PRIVATE
  raitdog_identification_runner
)

if(RAITDOG_IDENTIFICATION_BUILD_TESTS)
  enable_testing()
  find_package(GTest QUIET)
  if(GTest_FOUND)
    add_executable(test_single_module_identification
      ../test/test_single_module_identification.cpp
    )
    target_include_directories(test_single_module_identification PRIVATE
      ${CMAKE_CURRENT_SOURCE_DIR}/../src
    )
    target_link_libraries(test_single_module_identification PRIVATE
      raitdog_identification_runner
      GTest::gtest_main
    )
    include(GoogleTest)
    gtest_discover_tests(test_single_module_identification)
  else()
    message(WARNING
      "RAITDOG_IDENTIFICATION_BUILD_TESTS=ON but GTest was not found; "
      "the standalone executable will still be built")
  endif()
endif()

install(TARGETS single_module_identification
  RUNTIME DESTINATION bin
)
