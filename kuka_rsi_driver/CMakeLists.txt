cmake_minimum_required(VERSION 3.5)
project(kuka_rsi_driver)

# Default to C99
if(NOT CMAKE_C_STANDARD)
  set(CMAKE_C_STANDARD 99)
endif()

# Default to C++14
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(controller_manager_msgs REQUIRED)
find_package(Eigen3 REQUIRED NO_MODULE)
find_package(hardware_interface REQUIRED)
find_package(kuka_driver_interfaces REQUIRED)
find_package(kuka_drivers_core REQUIRED)
find_package(pluginlib REQUIRED)
find_package(std_msgs REQUIRED)
find_package(yaml-cpp REQUIRED)
# kuka-external-control-sdk is needed for the hardware interfaces. Set the environment variable
# KUKA_EXTERNAL_CONTROL_SDK=OFF to build without it: then only the robot manager nodes are built
# (for mock hardware). The same variable is the condition of the dependency in package.xml.
if("$ENV{KUKA_EXTERNAL_CONTROL_SDK}" STREQUAL "OFF")
  set(KUKA_EXTERNAL_CONTROL_SDK_DEFAULT OFF)
else()
  set(KUKA_EXTERNAL_CONTROL_SDK_DEFAULT ON)
endif()
option(KUKA_EXTERNAL_CONTROL_SDK "Build the hardware interfaces with kuka-external-control-sdk"
  ${KUKA_EXTERNAL_CONTROL_SDK_DEFAULT})
if(KUKA_EXTERNAL_CONTROL_SDK)
  find_package(kuka-external-control-sdk CONFIG REQUIRED)
endif()

include_directories(include)

# Shared library for robot_manager_base
add_library(robot_manager_base STATIC src/robot_manager_base.cpp)
target_link_libraries(robot_manager_base
  ${std_msgs_TARGETS}
  ${kuka_driver_interfaces_TARGETS}
  ${kuka_drivers_core_TARGETS}
  ${controller_manager_msgs_TARGETS}
)
target_link_libraries(robot_manager_base kuka_drivers_core::communication_helpers)

add_executable(robot_manager_node_extended src/robot_manager_node_extended.cpp)
target_link_libraries(robot_manager_node_extended PRIVATE robot_manager_base)

add_executable(robot_manager_node_rsi_only src/robot_manager_node_rsi_only.cpp)
target_link_libraries(robot_manager_node_rsi_only PRIVATE robot_manager_base)

# Create the library
if(KUKA_EXTERNAL_CONTROL_SDK)
  add_library(
    ${PROJECT_NAME} SHARED
    src/hardware_interface_rsi_base.cpp
    src/rsi_xml_configuration_parser.cpp
    src/hardware_interface_eki_rsi.cpp
    src/hardware_interface_rsi_only.cpp
    src/hardware_interface_mxa_rsi.cpp
  )

  # Causes the visibility macros to use dllexport rather than dllimport,
  # which is appropriate when building the dll but not consuming it.
  target_compile_definitions(${PROJECT_NAME} PRIVATE "KUKA_RSI_DRIVER_BUILDING_LIBRARY")
  # prevent pluginlib from using boost
  target_compile_definitions(${PROJECT_NAME} PUBLIC "PLUGINLIB__DISABLE_BOOST_FUNCTIONS")

  target_link_libraries(${PROJECT_NAME} ${hardware_interface_TARGETS} ${kuka_drivers_core_TARGETS})
  target_link_libraries(${PROJECT_NAME} Kuka::kuka-external-control-sdk yaml-cpp Eigen3::Eigen)

  pluginlib_export_plugin_description_file(hardware_interface eki_rsi_hardware_interface.xml)
  pluginlib_export_plugin_description_file(hardware_interface rsi_hardware_interface.xml)
  pluginlib_export_plugin_description_file(hardware_interface mxa_rsi_hardware_interface.xml)

  install(
    TARGETS ${PROJECT_NAME}
    DESTINATION lib/${PROJECT_NAME}
  )

  ament_export_libraries(
    ${PROJECT_NAME}
  )

else()
  message(STATUS "KUKA_EXTERNAL_CONTROL_SDK is OFF: hardware interfaces are not built, only the robot manager nodes.")
endif()


install(
  TARGETS robot_manager_base robot_manager_node_extended robot_manager_node_rsi_only
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(launch_testing_ament_cmake REQUIRED)
  find_package(ament_cmake_gmock REQUIRED)
  if(KUKA_EXTERNAL_CONTROL_SDK)
    add_launch_test(test/test_driver_startup_rsi_only.py)
    add_launch_test(test/test_driver_startup_eki_rsi.py)
    add_launch_test(test/test_driver_startup_mxa_rsi.py)
    add_launch_test(test/test_driver_startup_with_external_axis.py)
    add_launch_test(test/test_driver_activation.py)
    add_launch_test(test/test_driver_activation_dual_arm.py)
    ament_add_gmock(test_hardware_interface_exports test/test_hardware_interface_exports.cpp)
    target_link_libraries(test_hardware_interface_exports ${PROJECT_NAME})
    target_link_libraries(test_hardware_interface_exports
      ${hardware_interface_TARGETS}
      ${kuka_drivers_core_TARGETS}
    )
  else()
    message(STATUS "KUKA_EXTERNAL_CONTROL_SDK is OFF: hardware driver tests are skipped.")
  endif()

endif()

## EXPORTS
ament_export_include_directories(
  include
)

ament_export_dependencies(
  hardware_interface
  pluginlib
  rclcpp
  rclcpp_lifecycle
)

install(DIRECTORY config launch test
  DESTINATION share/${PROJECT_NAME})

install(PROGRAMS
  scripts/generate_krc_rsi_config.py
  scripts/rsi_monitor_node.py
  DESTINATION lib/${PROJECT_NAME})

ament_package()
