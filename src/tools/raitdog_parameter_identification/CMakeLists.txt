cmake_minimum_required(VERSION 3.8)
project(raitdog_parameter_identification)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(motor_control REQUIRED)
find_package(controller_interface REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(yaml-cpp REQUIRED)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

add_library(${PROJECT_NAME}_motorbus_runner STATIC
  src/single_module_identification.cpp
)
target_include_directories(${PROJECT_NAME}_motorbus_runner
  PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/src
)
target_compile_features(${PROJECT_NAME}_motorbus_runner PUBLIC cxx_std_17)
target_link_libraries(${PROJECT_NAME}_motorbus_runner
  PUBLIC motor_control::motor_control yaml-cpp
)

add_library(${PROJECT_NAME}_compensation_runner STATIC
  src/single_module_compensation.cpp
)
target_include_directories(${PROJECT_NAME}_compensation_runner
  PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/src
)
target_compile_features(${PROJECT_NAME}_compensation_runner PUBLIC cxx_std_17)
target_link_libraries(${PROJECT_NAME}_compensation_runner
  PUBLIC motor_control::motor_control yaml-cpp
)

add_library(${PROJECT_NAME}_controller SHARED
  src/RaitdogIdentificationController.cpp
)
target_include_directories(${PROJECT_NAME}_controller
  PUBLIC
    "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
    "$<INSTALL_INTERFACE:include>"
)
ament_target_dependencies(${PROJECT_NAME}_controller PUBLIC
  controller_interface
  hardware_interface
  pluginlib
  rclcpp
  rclcpp_lifecycle
)
pluginlib_export_plugin_description_file(
  controller_interface raitdog_identification_controller.xml
)

add_executable(single_module_identification
  src/single_module_identification_main.cpp
)
target_compile_features(single_module_identification PUBLIC cxx_std_17)
target_link_libraries(single_module_identification
  PRIVATE ${PROJECT_NAME}_motorbus_runner
)

add_executable(single_module_compensation_test
  src/single_module_compensation_main.cpp
)
target_compile_features(single_module_compensation_test PUBLIC cxx_std_17)
target_link_libraries(single_module_compensation_test
  PRIVATE ${PROJECT_NAME}_compensation_runner
)

install(
  TARGETS ${PROJECT_NAME}_motorbus_runner ${PROJECT_NAME}_compensation_runner
          ${PROJECT_NAME}_controller single_module_identification single_module_compensation_test
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY include/ DESTINATION include)
install(FILES raitdog_identification_controller.xml DESTINATION share/${PROJECT_NAME})
install(DIRECTORY config/ DESTINATION share/${PROJECT_NAME}/config)
install(DIRECTORY docs/ DESTINATION share/${PROJECT_NAME}/docs)

ament_python_install_package(raitdog_identification_core)

set(INSTALLED_IDENTIFY_SCRIPT "${CMAKE_CURRENT_BINARY_DIR}/identify_from_file.py")
configure_file(scripts/identify_from_file.py "${INSTALLED_IDENTIFY_SCRIPT}" COPYONLY)
file(CHMOD "${INSTALLED_IDENTIFY_SCRIPT}"
  PERMISSIONS OWNER_READ OWNER_WRITE OWNER_EXECUTE GROUP_READ GROUP_EXECUTE WORLD_READ WORLD_EXECUTE
)
install(
  PROGRAMS "${INSTALLED_IDENTIFY_SCRIPT}"
  DESTINATION lib/${PROJECT_NAME}
  RENAME identify_from_file
)
install(
  PROGRAMS scripts/plot_compensation_result.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME plot_compensation_result
)

# The CLI resolves its default config relative to the installed script.
install(
  DIRECTORY config/
  DESTINATION lib/${PROJECT_NAME}/config
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)
  ament_lint_auto_find_test_dependencies()
  ament_add_gtest(test_single_module_identification test/test_single_module_identification.cpp)
  target_link_libraries(test_single_module_identification ${PROJECT_NAME}_motorbus_runner)
  target_include_directories(test_single_module_identification PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src)
  ament_add_gtest(test_single_module_compensation test/test_single_module_compensation.cpp)
  target_link_libraries(test_single_module_compensation ${PROJECT_NAME}_compensation_runner)
  target_include_directories(test_single_module_compensation PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src)
  ament_add_gtest(test_robot_identification_controller test/test_robot_identification_controller.cpp)
  target_link_libraries(test_robot_identification_controller ${PROJECT_NAME}_controller)
  target_include_directories(test_robot_identification_controller PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
  ament_add_pytest_test(test_types test/test_types.py)
  ament_add_pytest_test(test_io test/test_io.py)
  ament_add_pytest_test(test_signal test/test_signal.py)
  ament_add_pytest_test(test_estimator test/test_estimator.py)
endif()

ament_package()
