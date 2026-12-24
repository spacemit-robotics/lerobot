# Copyright 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
# SPDX-License-Identifier: Apache-2.0
# Compile the adapter and unit tests on the host, and link libvla on K3.

cmake_minimum_required(VERSION 3.18)
project(smolvla_llama LANGUAGES C CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(OpenCV REQUIRED COMPONENTS core imgproc imgcodecs videoio)
set(MOTOR_DIR "${CMAKE_CURRENT_LIST_DIR}/../../../../../peripherals/motor" CACHE PATH "SDK motor library")
set(SROBOTIS_PERIPHERALS_MOTOR_ENABLED_DRIVERS drv_uart_feetech CACHE STRING "" FORCE)
set(BUILD_TESTS OFF CACHE BOOL "" FORCE)
add_subdirectory("${MOTOR_DIR}" motor_build EXCLUDE_FROM_ALL)

set(SDK "${CMAKE_CURRENT_LIST_DIR}/../runtime")
# Legacy bundles carry their own engine. A downloaded SDK uses the Debian libraries.
if(IS_DIRECTORY "${SDK}/engine")
    set(ENGINE "${SDK}/engine/usr/lib")
else()
    set(ENGINE "/usr/lib")
endif()
if(NOT EXISTS "${SDK}/include/vla_service.h"
   OR NOT EXISTS "${SDK}/lib/libvla.so")
    message(FATAL_ERROR "Run tools/prepare_smolvla_k3.py to prepare the SO-101 C++ interface")
endif()

add_library(so101 STATIC so101_robot.cpp)
target_include_directories(so101
    PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}" ${OpenCV_INCLUDE_DIRS}
    PRIVATE "${MOTOR_DIR}/include"
)
# The motor driver registers itself from a constructor in the static archive.
target_link_libraries(so101 PUBLIC
    -Wl,--whole-archive motor -Wl,--no-whole-archive ${OpenCV_LIBS} pthread)
add_executable(so101_test ../test/so101_test.cpp)
target_link_libraries(so101_test PRIVATE so101)
enable_testing()
add_test(NAME so101_test COMMAND so101_test)

# Build the same adapter on the PC to catch compile errors, but never link RISC-V libraries there.
add_library(pipeline OBJECT smolvla_robot_pipeline.cpp smolvla_policy.cpp)
target_include_directories(pipeline PRIVATE "${SDK}/include")
target_link_libraries(pipeline PRIVATE so101)
foreach(target so101 pipeline so101_test)
    target_compile_options(${target} PRIVATE -Wall -Wextra -Wpedantic)
endforeach()
if(CMAKE_SYSTEM_PROCESSOR MATCHES "riscv64")
    foreach(lib IN ITEMS llama mtmd ggml ggml-base ggml-spacemit)
        if(NOT EXISTS "${ENGINE}/lib${lib}.so.1")
            message(FATAL_ERROR "Missing ${ENGINE}/lib${lib}.so.1. Check the K3 llama installation.")
        endif()
    endforeach()
    add_executable(smolvla_robot_pipeline $<TARGET_OBJECTS:pipeline>)
    target_link_libraries(smolvla_robot_pipeline PRIVATE so101 "${SDK}/lib/libvla.so")
    target_link_options(smolvla_robot_pipeline PRIVATE "-Wl,-rpath-link,${ENGINE}:${SDK}/lib")
endif()
