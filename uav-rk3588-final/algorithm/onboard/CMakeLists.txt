cmake_minimum_required(VERSION 3.10)
project(ego_onboard CXX)
set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
find_package(Eigen3 REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(LibXml2 REQUIRED)
# MAVLink 通信层：由 mavlink-gbp-release 的 mavgen 在构建目录生成官方 C 头文件
set(MAVLINK_GBP_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../../mavlink-gbp-release)
set(MAVLINK_GEN_DIR ${CMAKE_BINARY_DIR}/mavlink_generated)
if(NOT EXISTS "${MAVLINK_GEN_DIR}/common/mavlink.h")
  find_program(MAVLINK_PYTHON NAMES python3 python)
  if(NOT MAVLINK_PYTHON)
    message(FATAL_ERROR "python3 not found: required to run mavgen from ${MAVLINK_GBP_DIR}")
  endif()
  message(STATUS "Generating MAVLink C headers (common.xml) into ${MAVLINK_GEN_DIR}")
  execute_process(
    COMMAND ${CMAKE_COMMAND} -E env "PYTHONPATH=${MAVLINK_GBP_DIR}"
            ${MAVLINK_PYTHON} ${MAVLINK_GBP_DIR}/pymavlink/tools/mavgen.py
            --lang=C --wire-protocol=2.0 --output=${MAVLINK_GEN_DIR}
            ${MAVLINK_GBP_DIR}/message_definitions/v1.0/common.xml
    RESULT_VARIABLE MAVLINK_GEN_RESULT)
  if(NOT MAVLINK_GEN_RESULT EQUAL 0)
    message(FATAL_ERROR "mavgen failed (exit ${MAVLINK_GEN_RESULT})")
  endif()
endif()
set(CORE_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../ego_planner_core)
set(SENSOR_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../sensor)
set(MAVLINK_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../mavlink)
set(LIVOX_SDK2_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../../lidar/Livox-SDK2)
if(NOT EXISTS "${LIVOX_SDK2_DIR}/sdk_core/data_handler/data_handler.h")
  message(FATAL_ERROR "Livox SDK missing. Run: bash lidar/setup_sdk.sh (from project root)")
endif()
file(READ "${LIVOX_SDK2_DIR}/sdk_core/data_handler/data_handler.h" LIVOX_DATA_HANDLER_HEADER)
if(NOT LIVOX_DATA_HANDLER_HEADER MATCHES "AllowZeroMid360sPointCrc")
  message(FATAL_ERROR "Livox SDK project patch missing. Run: bash lidar/setup_sdk.sh")
endif()
include_directories(${EIGEN3_INCLUDE_DIR} include ${CORE_DIR}/include ${SENSOR_DIR}/include ${MAVLINK_DIR}/include ${MAVLINK_GEN_DIR} ${LIVOX_SDK2_DIR}/include)
file(GLOB CORE_SRC ${CORE_DIR}/src/*.cpp)
set(SENSOR_SRC ${SENSOR_DIR}/src/pose_buffer.cpp ${SENSOR_DIR}/src/scan_assembler.cpp)
add_library(mission_input src/mission_input.cpp)
target_include_directories(mission_input PRIVATE ${LIBXML2_INCLUDE_DIR})
target_link_libraries(mission_input PUBLIC ${LIBXML2_LIBRARIES})
add_subdirectory(${LIVOX_SDK2_DIR}/sdk_core ${CMAKE_CURRENT_BINARY_DIR}/livox_sdk2 EXCLUDE_FROM_ALL)
add_executable(onboard_main src/onboard_main.cpp src/offboard_pilot.cpp src/ego_planner_adapter.cpp src/serial_port.cpp src/config_file.cpp src/livox_source.cpp ${CORE_SRC} ${SENSOR_SRC} ${SENSOR_DIR}/src/livox_parser.cpp ${SENSOR_DIR}/src/frame_assembler.cpp)
target_include_directories(onboard_main PRIVATE ${LIVOX_SDK2_DIR}/3rdparty ${LIVOX_SDK2_DIR}/sdk_core)
target_link_libraries(onboard_main mission_input yaml-cpp pthread livox_lidar_sdk_static)

# 诊断工具：把 record-dir 里的 fcu_rx.bin / fcu_tx.bin 转成可读的 MAVLink 报文文本
add_executable(mavlink_decode tools/mavlink_decode.cpp)

# 轻量单测：飞控 LOCAL_POSITION_NED 零点与 HOME 不一致时的发点平移（气压漂移掉高回归）
add_executable(test_offboard_lpn_offset test/test_offboard_lpn_offset.cpp src/offboard_pilot.cpp ${SENSOR_SRC})
target_link_libraries(test_offboard_lpn_offset pthread)

