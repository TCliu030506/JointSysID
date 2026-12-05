cmake_minimum_required(VERSION 3.20)
project(motor_control VERSION 0.1.0 LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

option(MOTOR_CONTROL_BUILD_TESTS "Build unit tests" ON)
option(MOTOR_CONTROL_BUILD_EXAMPLES "Build examples" ON)
option(MOTOR_CONTROL_ENABLE_KVASER "Build Windows Kvaser backend" OFF)
set(MOTOR_CONTROL_SOCKETCAN_DEFAULT OFF)
if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
  set(MOTOR_CONTROL_SOCKETCAN_DEFAULT ON)
endif()
option(MOTOR_CONTROL_ENABLE_SOCKETCAN "Build Linux SocketCAN backend" ${MOTOR_CONTROL_SOCKETCAN_DEFAULT})

set(KVASER_CANLIB_INCLUDE_DIR "" CACHE PATH "Directory containing canlib.h")
set(KVASER_CANLIB_LIBRARY "" CACHE FILEPATH "Path to the x64 CANlib import library")

if(MOTOR_CONTROL_ENABLE_KVASER)
  if(NOT WIN32)
    message(FATAL_ERROR "Kvaser backend is supported only on Windows")
  endif()
  if(NOT EXISTS "${KVASER_CANLIB_INCLUDE_DIR}/canlib.h" OR
     NOT EXISTS "${KVASER_CANLIB_LIBRARY}")
    message(FATAL_ERROR
      "Set KVASER_CANLIB_INCLUDE_DIR and KVASER_CANLIB_LIBRARY to the installed Kvaser CANlib SDK")
  endif()
endif()

if(MOTOR_CONTROL_ENABLE_SOCKETCAN AND NOT CMAKE_SYSTEM_NAME STREQUAL "Linux")
  message(FATAL_ERROR "SocketCAN backend is supported only on Linux")
endif()

find_package(ament_cmake QUIET)
find_package(Threads REQUIRED)

add_library(motor_control STATIC
  src/core/library_anchor.cpp
  src/core/motor_bus.cpp
  src/core/motor_session.cpp
  src/protocol/jmcu_protocol.cpp
)
add_library(motor_control::motor_control ALIAS motor_control)
target_include_directories(motor_control PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(motor_control PUBLIC Threads::Threads)

if(MOTOR_CONTROL_ENABLE_KVASER)
  target_sources(motor_control PRIVATE src/transport/kvaser_transport.cpp)
  target_include_directories(motor_control PRIVATE "${KVASER_CANLIB_INCLUDE_DIR}")
  target_link_libraries(motor_control PRIVATE "${KVASER_CANLIB_LIBRARY}")
endif()

install(DIRECTORY include/ DESTINATION include)
install(TARGETS motor_control EXPORT export_motor_control
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)

if(MOTOR_CONTROL_ENABLE_SOCKETCAN)
  target_sources(motor_control PRIVATE src/transport/socketcan_transport.cpp)
endif()

if(ament_cmake_FOUND)
  ament_export_targets(export_motor_control HAS_LIBRARY_TARGET)
  ament_export_dependencies(Threads)
  ament_package()
endif()

if(MSVC)
  target_compile_options(motor_control PRIVATE /W4 /permissive-)
else()
  target_compile_options(motor_control PRIVATE -Wall -Wextra -Wpedantic)
endif()

if(MOTOR_CONTROL_BUILD_EXAMPLES AND MOTOR_CONTROL_ENABLE_KVASER)
  find_package(OpenGL REQUIRED)
  find_package(Git REQUIRED)

  file(TO_CMAKE_PATH "$ENV{LOCALAPPDATA}" MOTOR_CONTROL_LOCALAPPDATA)
  set(MOTOR_CONTROL_DEPENDENCY_DIR
    "${MOTOR_CONTROL_LOCALAPPDATA}/motor-control-cmake-deps"
    CACHE PATH "Shared download directory for plotting dependencies"
  )

  function(motor_control_checkout_dependency name repository tag marker)
    set(source_dir "${MOTOR_CONTROL_DEPENDENCY_DIR}/${name}-src")
    if(NOT EXISTS "${source_dir}/${marker}")
      execute_process(
        COMMAND "${GIT_EXECUTABLE}" clone --depth 1 --branch "${tag}"
                "${repository}" "${source_dir}"
        RESULT_VARIABLE clone_result
      )
      if(NOT clone_result EQUAL 0 OR NOT EXISTS "${source_dir}/${marker}")
        message(FATAL_ERROR "Failed to download ${name} ${tag}")
      endif()
    endif()
    set("${name}_SOURCE_DIR" "${source_dir}" PARENT_SCOPE)
  endfunction()

  set(GLFW_BUILD_DOCS OFF CACHE BOOL "" FORCE)
  set(GLFW_BUILD_TESTS OFF CACHE BOOL "" FORCE)
  set(GLFW_BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
  set(GLFW_INSTALL OFF CACHE BOOL "" FORCE)

  motor_control_checkout_dependency(
    glfw https://github.com/glfw/glfw.git 3.4 CMakeLists.txt
  )
  motor_control_checkout_dependency(
    imgui_source https://github.com/ocornut/imgui.git v1.92.8 imgui.cpp
  )
  motor_control_checkout_dependency(
    implot_source https://github.com/epezent/implot.git v1.0 implot.cpp
  )
  add_subdirectory(
    "${glfw_SOURCE_DIR}"
    "${MOTOR_CONTROL_DEPENDENCY_DIR}/glfw-build"
    EXCLUDE_FROM_ALL
  )

  add_library(mc_imgui STATIC
    "${imgui_source_SOURCE_DIR}/imgui.cpp"
    "${imgui_source_SOURCE_DIR}/imgui_draw.cpp"
    "${imgui_source_SOURCE_DIR}/imgui_tables.cpp"
    "${imgui_source_SOURCE_DIR}/imgui_widgets.cpp"
    "${imgui_source_SOURCE_DIR}/backends/imgui_impl_glfw.cpp"
    "${imgui_source_SOURCE_DIR}/backends/imgui_impl_opengl3.cpp"
  )
  target_include_directories(mc_imgui PUBLIC
    "${imgui_source_SOURCE_DIR}"
    "${imgui_source_SOURCE_DIR}/backends"
  )
  target_link_libraries(mc_imgui PUBLIC glfw OpenGL::GL)

  add_library(mc_implot STATIC
    "${implot_source_SOURCE_DIR}/implot.cpp"
    "${implot_source_SOURCE_DIR}/implot_items.cpp"
  )
  target_include_directories(mc_implot PUBLIC
    "${implot_source_SOURCE_DIR}"
  )
  target_link_libraries(mc_implot PUBLIC mc_imgui)

  add_library(control_motor_plot STATIC
    examples/torque_plot.cpp
  )
  target_include_directories(control_motor_plot PUBLIC examples)
  target_link_libraries(control_motor_plot PRIVATE mc_implot)

  add_executable(monitor_motor examples/monitor_motor.cpp)
  target_include_directories(monitor_motor PRIVATE src)
  target_link_libraries(monitor_motor PRIVATE motor_control)

  add_executable(control_motor examples/control_motor.cpp)
  target_include_directories(control_motor PRIVATE src)
  target_link_libraries(control_motor PRIVATE motor_control control_motor_plot)
endif()

if(MOTOR_CONTROL_BUILD_EXAMPLES AND MOTOR_CONTROL_ENABLE_SOCKETCAN)
  add_executable(monitor_motor examples/monitor_motor_socketcan.cpp)
  target_include_directories(monitor_motor PRIVATE src)
  target_link_libraries(monitor_motor PRIVATE motor_control)

  add_executable(zero_position_motor examples/zero_position_motor.cpp)
  target_include_directories(zero_position_motor PRIVATE examples)
  target_link_libraries(zero_position_motor PRIVATE motor_control)
endif()

if(MOTOR_CONTROL_BUILD_TESTS)
  enable_testing()

  add_executable(motor_control_tests_frame_log_throttler
    tests/test_frame_log_throttler.cpp
  )
  target_include_directories(motor_control_tests_frame_log_throttler
    PRIVATE src
  )
  add_test(NAME frame_log_throttler
    COMMAND motor_control_tests_frame_log_throttler
  )

  add_executable(motor_control_tests_smoke tests/test_smoke.cpp)
  target_link_libraries(motor_control_tests_smoke PRIVATE motor_control)
  add_test(NAME smoke COMMAND motor_control_tests_smoke)

  add_executable(motor_control_tests_protocol tests/test_protocol.cpp)
  target_link_libraries(motor_control_tests_protocol PRIVATE motor_control)
  add_test(NAME protocol COMMAND motor_control_tests_protocol)

  add_executable(motor_control_tests_session tests/test_motor_session.cpp)
  target_link_libraries(motor_control_tests_session PRIVATE motor_control)
  add_test(NAME motor_session COMMAND motor_control_tests_session)

  add_executable(motor_control_tests_position_feedback tests/test_position_feedback.cpp)
  target_link_libraries(motor_control_tests_position_feedback PRIVATE motor_control)
  add_test(NAME position_feedback COMMAND motor_control_tests_position_feedback)

  add_executable(motor_control_tests_bus tests/test_motor_bus.cpp)
  target_link_libraries(motor_control_tests_bus PRIVATE motor_control)
  add_test(NAME motor_bus COMMAND motor_control_tests_bus)

  add_executable(mc_tests_trajectory
    tests/test_control_motor_trajectory.cpp
  )
  target_include_directories(mc_tests_trajectory
    PRIVATE examples
  )
  target_link_libraries(mc_tests_trajectory
    PRIVATE motor_control
  )
  add_test(NAME control_motor_trajectory
    COMMAND mc_tests_trajectory
  )

  add_executable(mc_tests_torque_sample_buffer
    tests/test_torque_sample_buffer.cpp
  )
  target_include_directories(mc_tests_torque_sample_buffer
    PRIVATE examples
  )
  target_link_libraries(mc_tests_torque_sample_buffer
    PRIVATE motor_control
  )
  add_test(NAME torque_sample_buffer
    COMMAND mc_tests_torque_sample_buffer
  )

  add_executable(motor_control_tests_zero_position_config
    tests/test_zero_position_motor_config.cpp
  )
  target_include_directories(motor_control_tests_zero_position_config
    PRIVATE examples
  )
  target_link_libraries(motor_control_tests_zero_position_config
    PRIVATE motor_control
  )
  add_test(NAME zero_position_config
    COMMAND motor_control_tests_zero_position_config
  )

  if(WIN32 AND MOTOR_CONTROL_ENABLE_KVASER)
    add_executable(motor_control_tests_kvaser_contract
      tests/test_kvaser_contract.cpp
    )
    target_include_directories(motor_control_tests_kvaser_contract PRIVATE src)
    target_link_libraries(motor_control_tests_kvaser_contract PRIVATE motor_control)
    add_test(NAME kvaser_contract COMMAND motor_control_tests_kvaser_contract)

    add_executable(mc_tests_kvaser_iteration
      tests/test_kvaser_worker_iteration.cpp
    )
    target_include_directories(mc_tests_kvaser_iteration PRIVATE src)
    target_link_libraries(mc_tests_kvaser_iteration PRIVATE motor_control)
    add_test(NAME kvaser_worker_iteration
      COMMAND mc_tests_kvaser_iteration)
  endif()

  if(CMAKE_SYSTEM_NAME STREQUAL "Linux" AND MOTOR_CONTROL_ENABLE_SOCKETCAN)
    add_executable(motor_control_tests_socketcan_timestamp
      tests/test_socketcan_timestamp.cpp
    )
    target_include_directories(motor_control_tests_socketcan_timestamp PRIVATE src)
    add_test(NAME socketcan_timestamp
      COMMAND motor_control_tests_socketcan_timestamp)

    add_executable(motor_control_tests_socketcan_send_retry
      tests/test_socketcan_send_retry.cpp
    )
    target_include_directories(motor_control_tests_socketcan_send_retry PRIVATE src)
    add_test(NAME socketcan_send_retry
      COMMAND motor_control_tests_socketcan_send_retry)

    add_executable(motor_control_tests_socketcan_contract
      tests/test_socketcan_contract.cpp
    )
    target_include_directories(motor_control_tests_socketcan_contract PRIVATE src)
    target_link_libraries(motor_control_tests_socketcan_contract PRIVATE motor_control)
    add_test(NAME socketcan_contract COMMAND motor_control_tests_socketcan_contract)

    add_executable(motor_control_tests_monitor_config
      tests/test_monitor_motor_config.cpp
    )
    target_include_directories(motor_control_tests_monitor_config PRIVATE examples)
    target_link_libraries(motor_control_tests_monitor_config PRIVATE motor_control)
    add_test(NAME monitor_motor_config COMMAND motor_control_tests_monitor_config)

    add_executable(motor_control_tests_monitor_status
      tests/test_monitor_motor_status.cpp
    )
    target_include_directories(motor_control_tests_monitor_status PRIVATE examples)
    target_link_libraries(motor_control_tests_monitor_status PRIVATE motor_control)
    add_test(NAME monitor_motor_status COMMAND motor_control_tests_monitor_status)

  endif()
endif()
