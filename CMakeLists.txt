cmake_minimum_required(VERSION 3.16)
project(o6n_hal_bridge LANGUAGES C CXX)
find_package(Threads REQUIRED)
set(SPDLOG_SOURCE_DIR "${CMAKE_SOURCE_DIR}/.o6n-sdk/spdlog-1.14.1" CACHE PATH "spdlog source tree")
if(NOT EXISTS "${SPDLOG_SOURCE_DIR}/CMakeLists.txt")
    message(FATAL_ERROR "Set SPDLOG_SOURCE_DIR to spdlog 1.14.1 source")
endif()
add_subdirectory("${SPDLOG_SOURCE_DIR}" "${CMAKE_BINARY_DIR}/spdlog" EXCLUDE_FROM_ALL)
if(NOT CMAKE_CROSSCOMPILING)
    list(APPEND CMAKE_PREFIX_PATH "${CMAKE_SOURCE_DIR}/.o6n-sdk/yaml-host/usr")
endif()
find_path(YAML_INCLUDE_DIR yaml.h REQUIRED)
find_library(YAML_LIBRARY NAMES libyaml.a yaml REQUIRED)
add_library(o6n_hal
    src/bus/ibus.cpp
    src/bus/uart3_bus.cpp
    src/bus/usb1_bus.cpp
    src/device/eyes_led.cpp
    src/device/idevice.cpp
    src/device/ft2915.cpp
    src/device/radxa_imu.cpp
    src/bus_manager.cpp
    src/device_manager.cpp
    src/safety_manager.cpp
    src/state_store.cpp
    src/command_store.cpp
    src/robot_hal.cpp
    src/config.cpp
)
target_include_directories(o6n_hal PUBLIC include)
target_compile_features(o6n_hal PUBLIC cxx_std_17)
target_link_libraries(o6n_hal PUBLIC Threads::Threads)
target_include_directories(o6n_hal PRIVATE "${YAML_INCLUDE_DIR}")
target_link_libraries(o6n_hal PUBLIC spdlog::spdlog_header_only PRIVATE "${YAML_LIBRARY}")

# Cyclone DDS 0.10.2。idlc 要在开发机上跑；头/库按主机、交叉各找各的。
find_program(IDLC_EXECUTABLE idlc HINTS "${CMAKE_SOURCE_DIR}/.o6n-sdk/host/bin" REQUIRED)
if(CMAKE_CROSSCOMPILING)
    find_path(DDS_INCLUDE_DIR dds/dds.h REQUIRED)
    find_path(DDS_FEATURES_DIR dds/features.h REQUIRED)
    find_library(DDS_LIBRARY ddsc REQUIRED)
else()
    find_path(DDS_INCLUDE_DIR dds/dds.h HINTS "${CMAKE_SOURCE_DIR}/.o6n-sdk/host/usr/include" REQUIRED)
    find_path(DDS_FEATURES_DIR dds/features.h
        HINTS "${CMAKE_SOURCE_DIR}/.o6n-sdk/host/usr/include/x86_64-linux-gnu"
              "${CMAKE_SOURCE_DIR}/.o6n-sdk/host/usr/include" REQUIRED)
    find_library(DDS_LIBRARY ddsc HINTS "${CMAKE_SOURCE_DIR}/.o6n-sdk/host/usr/lib/x86_64-linux-gnu" REQUIRED)
endif()
# libddsc 依赖的 iceoryx 也在同一目录，测试时得让加载器能找到。
get_filename_component(DDS_LIBRARY_DIR "${DDS_LIBRARY}" DIRECTORY)
set(idl_dir "${CMAKE_BINARY_DIR}/generated")
set(command_idl "${CMAKE_SOURCE_DIR}/idl/DeviceCommand.idl")
add_custom_command(
    OUTPUT "${idl_dir}/DeviceCommand.c" "${idl_dir}/DeviceCommand.h"
    COMMAND "${CMAKE_COMMAND}" -E make_directory "${idl_dir}"
    COMMAND "${IDLC_EXECUTABLE}" -o "${idl_dir}" "${command_idl}"
    DEPENDS "${command_idl}"
    VERBATIM)
set(state_idl "${CMAKE_SOURCE_DIR}/idl/RobotState.idl")
add_custom_command(
    OUTPUT "${idl_dir}/RobotState.c" "${idl_dir}/RobotState.h"
    COMMAND "${CMAKE_COMMAND}" -E make_directory "${idl_dir}"
    COMMAND "${IDLC_EXECUTABLE}" -o "${idl_dir}" "${state_idl}"
    DEPENDS "${state_idl}"
    VERBATIM)
add_library(o6n_dds src/dds/device_command_reader.cpp src/dds/robot_state_publisher.cpp
    "${idl_dir}/DeviceCommand.c" "${idl_dir}/RobotState.c")
target_include_directories(o6n_dds PUBLIC
    "${DDS_INCLUDE_DIR}" "${DDS_FEATURES_DIR}" "${idl_dir}" "${CMAKE_SOURCE_DIR}/include")
target_compile_features(o6n_dds PUBLIC cxx_std_17)
target_link_libraries(o6n_dds PUBLIC "${DDS_LIBRARY}")

add_executable(hal_bridge apps/hal_bridge.cpp apps/state_output.cpp apps/state_publish.cpp)
target_link_libraries(hal_bridge PRIVATE o6n_hal o6n_dds)
install(TARGETS hal_bridge RUNTIME DESTINATION bin)
install(FILES configs/o6n.yaml DESTINATION etc)
install(FILES configs/eyes_led.yaml DESTINATION etc)

add_executable(eyes_led_ctl apps/eyes_led_ctl.cpp)
target_link_libraries(eyes_led_ctl PRIVATE o6n_hal)
install(TARGETS eyes_led_ctl RUNTIME DESTINATION bin)

add_executable(uart3_monitor apps/uart3_monitor.cpp)
target_link_libraries(uart3_monitor PRIVATE o6n_hal)

add_executable(dds_command_pub apps/dds_command_pub.cpp)
target_link_libraries(dds_command_pub PRIVATE o6n_dds)
install(TARGETS dds_command_pub RUNTIME DESTINATION bin)

add_executable(dds_state_sub apps/dds_state_sub.cpp)
target_link_libraries(dds_state_sub PRIVATE o6n_dds)
install(TARGETS dds_state_sub RUNTIME DESTINATION bin)

include(CTest)
if(BUILD_TESTING)
    add_executable(eyes_io_smoke tests/eyes_io_smoke.cpp)
    target_link_libraries(eyes_io_smoke PRIVATE o6n_hal)
    add_executable(hal_smoke tests/hal_smoke.cpp)
    target_link_libraries(hal_smoke PRIVATE o6n_hal)
    add_test(NAME hal_smoke COMMAND hal_smoke)
    add_executable(test_command_store tests/test_command_store.cpp)
    target_link_libraries(test_command_store PRIVATE o6n_hal)
    add_test(NAME command_store COMMAND test_command_store)
    add_executable(test_device_command_dds tests/test_device_command_dds.cpp)
    target_link_libraries(test_device_command_dds PRIVATE o6n_dds)
    add_test(NAME device_command_dds COMMAND test_device_command_dds)
    set_tests_properties(device_command_dds PROPERTIES TIMEOUT 10
        ENVIRONMENT "LD_LIBRARY_PATH=${DDS_LIBRARY_DIR}:$ENV{LD_LIBRARY_PATH}")
    add_executable(test_dds_command_cycle tests/test_dds_command_cycle.cpp)
    target_link_libraries(test_dds_command_cycle PRIVATE o6n_hal o6n_dds)
    add_test(NAME dds_command_cycle COMMAND test_dds_command_cycle)
    set_tests_properties(dds_command_cycle PROPERTIES TIMEOUT 10
        ENVIRONMENT "LD_LIBRARY_PATH=${DDS_LIBRARY_DIR}:$ENV{LD_LIBRARY_PATH}")
    add_executable(test_robot_state_dds tests/test_robot_state_dds.cpp)
    target_link_libraries(test_robot_state_dds PRIVATE o6n_dds)
    add_test(NAME robot_state_dds COMMAND test_robot_state_dds)
    set_tests_properties(robot_state_dds PROPERTIES TIMEOUT 10
        ENVIRONMENT "LD_LIBRARY_PATH=${DDS_LIBRARY_DIR}:$ENV{LD_LIBRARY_PATH}")
    add_executable(uart3_smoke tests/uart3_smoke.cpp)
    target_link_libraries(uart3_smoke PRIVATE o6n_hal)
    add_test(NAME uart3_smoke COMMAND uart3_smoke)
    set_tests_properties(uart3_smoke PROPERTIES TIMEOUT 10)
    if(NOT CMAKE_CROSSCOMPILING)
        find_package(Python3 COMPONENTS Interpreter REQUIRED)
        add_test(NAME eyes_io_cycle COMMAND "${Python3_EXECUTABLE}"
                 "${CMAKE_SOURCE_DIR}/tests/eyes_io_cycle.py" $<TARGET_FILE:eyes_io_smoke>
                 "${CMAKE_SOURCE_DIR}/configs/eyes_led.yaml")
        set_tests_properties(eyes_io_cycle PROPERTIES TIMEOUT 10)
        add_test(NAME hal_process COMMAND "${Python3_EXECUTABLE}"
                 "${CMAKE_SOURCE_DIR}/tests/hal_process.py" $<TARGET_FILE:hal_bridge>)
        set_tests_properties(hal_process PROPERTIES TIMEOUT 15
            ENVIRONMENT "LD_LIBRARY_PATH=${DDS_LIBRARY_DIR}:$ENV{LD_LIBRARY_PATH}")
    endif()
endif()
