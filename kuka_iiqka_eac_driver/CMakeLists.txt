cmake_minimum_required(VERSION 3.5)
project(kuka_iiqka_eac_driver)

# Default to C99
if(NOT CMAKE_C_STANDARD)
  set(CMAKE_C_STANDARD 99)
endif()

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

list(APPEND CMAKE_PREFIX_PATH "~/.local/lib/cmake")

find_package(ament_cmake REQUIRED)
find_package(kuka_drivers_core REQUIRED)
find_package(kuka_driver_interfaces REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(std_msgs REQUIRED)
find_package(controller_manager_msgs REQUIRED)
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

# Always build the robot manager for mock hardware
add_executable(robot_manager_node
  src/robot_manager_node.cpp)
target_link_libraries(robot_manager_node
  ${std_msgs_TARGETS}
  ${kuka_drivers_core_TARGETS}
  ${kuka_driver_interfaces_TARGETS}
  ${controller_manager_msgs_TARGETS}
)
target_link_libraries(robot_manager_node kuka_drivers_core::communication_helpers)

install(TARGETS robot_manager_node
  DESTINATION lib/${PROJECT_NAME})

# Conditionally build the hardware interface
if(KUKA_EXTERNAL_CONTROL_SDK)
  add_library(${PROJECT_NAME} SHARED
    src/hardware_interface.cpp
  )

  # Causes the visibility macros to use dllexport rather than dllimport,
  # which is appropriate when building the dll but not consuming it.
  target_compile_definitions(${PROJECT_NAME} PRIVATE "KUKA_IIQKA_EAC_DRIVER_BUILDING_LIBRARY")

  target_link_libraries(${PROJECT_NAME} ${hardware_interface_TARGETS} ${kuka_drivers_core_TARGETS})
  target_link_libraries(${PROJECT_NAME} Kuka::kuka-external-control-sdk)

  pluginlib_export_plugin_description_file(hardware_interface hardware_interface.xml)

  install(TARGETS ${PROJECT_NAME}
      DESTINATION lib/${PROJECT_NAME})

  ament_export_libraries(
    ${PROJECT_NAME}
  )
else()
  message(STATUS "KUKA_EXTERNAL_CONTROL_SDK is OFF: hardware interfaces are not built, only the robot manager nodes.")
endif()

install(DIRECTORY config launch test
  DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(launch_testing_ament_cmake REQUIRED)
  if(KUKA_EXTERNAL_CONTROL_SDK)
    add_launch_test(test/test_driver_startup.py)
    add_launch_test(test/test_driver_activation.py)
  else()
    message(STATUS "KUKA_EXTERNAL_CONTROL_SDK is OFF: hardware driver tests are skipped.")
  endif()
endif()

ament_package()
