cmake_minimum_required(VERSION 3.16)
project(robot_sdk VERSION 0.1.0 LANGUAGES CXX)

# Enforce C++17 globally for this build
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# Build options
option(BUILD_EXAMPLES "Build robot_sdk example applications" ON)
option(BUILD_TESTING "Build robot_sdk unit tests" ON)

# Export compile_commands.json for IDE tooling
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# Standard dependencies
find_package(Threads REQUIRED)

# ROS 2 dependencies (linked PRIVATE into librobot_sdk.so so downstream
# consumers of robot_sdk::robot_sdk never inherit ROS 2 include directories)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(limo_msgs QUIET)
find_package(mycobot_interfaces QUIET)

include(GNUInstallDirs)
include(CMakePackageConfigHelpers)

# Helper supporting both ROS 2 Jazzy aggregate targets (<pkg>::<pkg>)
# and ROS 2 Foxy legacy target lists (${<pkg>_TARGETS} / ${<pkg>_LIBRARIES}).
function(robot_sdk_link_ros2_pkg target scope pkg)
    if(TARGET ${pkg}::${pkg})
        target_link_libraries(${target} ${scope} ${pkg}::${pkg})
    elseif(DEFINED ${pkg}_TARGETS AND NOT "${${pkg}_TARGETS}" STREQUAL "")
        target_link_libraries(${target} ${scope} ${${pkg}_TARGETS})
    else()
        target_include_directories(${target} ${scope} ${${pkg}_INCLUDE_DIRS})
        target_link_libraries(${target} ${scope} ${${pkg}_LIBRARIES})
    endif()
endfunction()

# ------------------------------------------------------------------------------
# Core Shared Library: librobot_sdk.so (robot_sdk::robot_sdk)
# ------------------------------------------------------------------------------
set(ROBOT_SDK_SOURCES
    src/transport/ros2_transport.cpp
    src/transport/mock_transport.cpp
    src/modules/modules.cpp
    src/robots/robot_base.cpp
    src/robots/limo_robot.cpp
    src/robots/bluerov2_robot.cpp
    src/robots/generic_robot.cpp
    src/robots/robot_factory.cpp
    src/control/motion_controller.cpp
    src/control/diff_drive_strategy.cpp
    src/control/ackermann_strategy.cpp
    src/control/holonomic3d_strategy.cpp
)

add_library(robot_sdk SHARED ${ROBOT_SDK_SOURCES})
add_library(robot_sdk::robot_sdk ALIAS robot_sdk)

target_include_directories(robot_sdk
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>
)

target_compile_features(robot_sdk PUBLIC cxx_std_17)
target_compile_options(robot_sdk PRIVATE -Wall -Wextra -Wpedantic)

set_target_properties(robot_sdk PROPERTIES
    POSITION_INDEPENDENT_CODE ON
    VERSION ${PROJECT_VERSION}
    SOVERSION ${PROJECT_VERSION_MAJOR}
    INSTALL_RPATH_USE_LINK_PATH TRUE
)

target_link_libraries(robot_sdk PUBLIC Threads::Threads)

# Link all ROS 2 packages strictly PRIVATE to prevent header leakage
robot_sdk_link_ros2_pkg(robot_sdk PRIVATE rclcpp)
robot_sdk_link_ros2_pkg(robot_sdk PRIVATE geometry_msgs)
robot_sdk_link_ros2_pkg(robot_sdk PRIVATE nav_msgs)
robot_sdk_link_ros2_pkg(robot_sdk PRIVATE sensor_msgs)
robot_sdk_link_ros2_pkg(robot_sdk PRIVATE std_msgs)
if(limo_msgs_FOUND)
    robot_sdk_link_ros2_pkg(robot_sdk PRIVATE limo_msgs)
    target_compile_definitions(robot_sdk PRIVATE ROBOT_SDK_HAS_LIMO_MSGS=1)
else()
    target_compile_definitions(robot_sdk PRIVATE ROBOT_SDK_HAS_LIMO_MSGS=0)
endif()
if(mycobot_interfaces_FOUND)
    robot_sdk_link_ros2_pkg(robot_sdk PRIVATE mycobot_interfaces)
    target_compile_definitions(robot_sdk PRIVATE ROBOT_SDK_HAS_MYCOBOT_INTERFACES=1)
else()
    target_compile_definitions(robot_sdk PRIVATE ROBOT_SDK_HAS_MYCOBOT_INTERFACES=0)
endif()

# ------------------------------------------------------------------------------
# Optional Escape-Hatch Interface Target: robot_sdk::ros2_native
# ------------------------------------------------------------------------------
add_library(ros2_native INTERFACE)
add_library(robot_sdk::ros2_native ALIAS ros2_native)
target_link_libraries(ros2_native INTERFACE robot_sdk)
robot_sdk_link_ros2_pkg(ros2_native INTERFACE rclcpp)

# ------------------------------------------------------------------------------
# Example Applications
# ------------------------------------------------------------------------------
if(BUILD_EXAMPLES)
    set(ROBOT_SDK_EXAMPLES
        velocity_demo
        waypoint_demo
        teleop_demo
        arm_demo
        arm_teleop_demo
        drive_and_grab_demo
        external_extension_demo
    )
    foreach(example_name IN LISTS ROBOT_SDK_EXAMPLES)
        add_executable(${example_name} examples/${example_name}.cpp)
        target_link_libraries(${example_name} PRIVATE robot_sdk::robot_sdk)
        target_compile_options(${example_name} PRIVATE -Wall -Wextra -Wpedantic)
    endforeach()
endif()

# ------------------------------------------------------------------------------
# Unit Tests (CTest, MockTransport-based, zero live ROS 2 runtime required)
# ------------------------------------------------------------------------------
if(BUILD_TESTING)
    enable_testing()

    set(ROBOT_SDK_TESTS
        test_transport_and_modules
        test_robots_and_factory
        test_motion_controller
    )
    foreach(test_name IN LISTS ROBOT_SDK_TESTS)
        add_executable(${test_name} tests/${test_name}.cpp)
        target_link_libraries(${test_name} PRIVATE robot_sdk::robot_sdk)
        target_compile_options(${test_name} PRIVATE -Wall -Wextra -Wpedantic)
        add_test(NAME ${test_name} COMMAND ${test_name})
    endforeach()
endif()

# ------------------------------------------------------------------------------
# Installation & CMake Package Export (find_package(robot_sdk) support)
# ------------------------------------------------------------------------------
install(
    TARGETS robot_sdk
    EXPORT robot_sdkTargets
    LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
    ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
    RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
)

install(
    DIRECTORY include/
    DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}
)

install(
    EXPORT robot_sdkTargets
    FILE robot_sdkTargets.cmake
    NAMESPACE robot_sdk::
    DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/robot_sdk
)

configure_package_config_file(
    ${CMAKE_CURRENT_SOURCE_DIR}/cmake/robot_sdkConfig.cmake.in
    ${CMAKE_CURRENT_BINARY_DIR}/robot_sdkConfig.cmake
    INSTALL_DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/robot_sdk
)

write_basic_package_version_file(
    ${CMAKE_CURRENT_BINARY_DIR}/robot_sdkConfigVersion.cmake
    VERSION ${PROJECT_VERSION}
    COMPATIBILITY SameMajorVersion
)

install(
    FILES
        ${CMAKE_CURRENT_BINARY_DIR}/robot_sdkConfig.cmake
        ${CMAKE_CURRENT_BINARY_DIR}/robot_sdkConfigVersion.cmake
    DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/robot_sdk
)

export(
    EXPORT robot_sdkTargets
    FILE ${CMAKE_CURRENT_BINARY_DIR}/robot_sdkTargets.cmake
    NAMESPACE robot_sdk::
)
