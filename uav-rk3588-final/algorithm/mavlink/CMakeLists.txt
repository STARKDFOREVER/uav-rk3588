cmake_minimum_required(VERSION 3.10)
project(ego_mavlink CXX)

set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(Eigen3 REQUIRED)

# MAVLink 通信层：由 mavlink-gbp-release 的 mavgen 生成官方 C 头文件到构建目录
set(MAVLINK_GBP_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../../mavlink-gbp-release)
set(MAVLINK_GEN_DIR ${CMAKE_BINARY_DIR}/mavlink_generated)
if(NOT EXISTS "${MAVLINK_GEN_DIR}/common/mavlink.h")
  find_program(MAVLINK_PYTHON NAMES python3 python)
  if(NOT MAVLINK_PYTHON)
    message(FATAL_ERROR "python3 not found: required to run mavgen from ${MAVLINK_GBP_DIR}")
  endif()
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

# fcu_interface.h 里用到了规划器的指令结构与感知侧位姿结构
set(CORE_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../ego_planner_core)
set(SENSOR_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../sensor)

include_directories(
  ${EIGEN3_INCLUDE_DIR}
  ${CMAKE_CURRENT_SOURCE_DIR}/include
  ${CORE_DIR}/include
  ${SENSOR_DIR}/include
)

# 纯头文件模块（官方生成编解码 + 语义层）
add_library(ego_mavlink INTERFACE)
target_include_directories(ego_mavlink INTERFACE ${CMAKE_CURRENT_SOURCE_DIR}/include ${MAVLINK_GEN_DIR})
