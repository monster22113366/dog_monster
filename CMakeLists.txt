cmake_minimum_required(VERSION 3.22)

#
# This file is generated only once,
# and is not re-generated if converter is called multiple times.
#
# User is free to modify the file as much as necessary
#

# Setup compiler settings
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)


# Define the build type
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Debug")
endif()

# Set the project name
set(CMAKE_PROJECT_NAME dog_test)

# Include toolchain file
include("cmake/gcc-arm-none-eabi.cmake")

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

# Enable CMake support for ASM and C languages
enable_language(C ASM)

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME})

set(APP_LEGS_CONTROLLER LEGACY CACHE STRING "LEGACY or NEXT")
set_property(CACHE APP_LEGS_CONTROLLER PROPERTY STRINGS LEGACY NEXT)
if(APP_LEGS_CONTROLLER STREQUAL "NEXT")
    set(APP_NEXT_QP_ITERATIONS 160 CACHE STRING "NEXT OSQP iteration limit, offline trial")
    if(NOT APP_NEXT_QP_ITERATIONS MATCHES "^[1-9][0-9]*$" OR APP_NEXT_QP_ITERATIONS GREATER 4000)
        message(FATAL_ERROR "APP_NEXT_QP_ITERATIONS must be 1..4000")
    endif()
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE APP_LEGS_NEXT=1 MWSHS_OBSERVE_IQ=1
                               APP_NEXT_QP_ITERATIONS=${APP_NEXT_QP_ITERATIONS})
elseif(NOT APP_LEGS_CONTROLLER STREQUAL "LEGACY")
    message(FATAL_ERROR "APP_LEGS_CONTROLLER must be LEGACY or NEXT")
endif()

# Optional overrides; defaults live in app_config.h.
foreach(flag APP_UART_BENCH_ENABLE APP_TELEMETRY_ENABLE APP_WHEEL_ENABLE APP_RC_ENABLE_DEFAULT APP_CHASSIS_IGNORE_LEGS)
    if(DEFINED ${flag})
        if(NOT "${${flag}}" MATCHES "^[01]$")
            message(FATAL_ERROR "${flag} must be 0 or 1")
        endif()
        list(APPEND app_overrides "-D${flag}=${${flag}}")
        target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE "${flag}=${${flag}}")
    endif()
endforeach()

if(DEFINED APP_UART_BENCH_RATE)
    if(NOT APP_UART_BENCH_RATE MATCHES "^(0|60000|100000)$")
        message(FATAL_ERROR "APP_UART_BENCH_RATE must be 0, 60000 or 100000")
    endif()
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE APP_UART_BENCH_RATE=${APP_UART_BENCH_RATE})
endif()
# HAL_UART_Transmit_DMA arms DMA before enabling UART requests. The UART7 BSP
# uses that point to remove HTIE safely even for a single remaining byte.
target_link_options(${CMAKE_PROJECT_NAME} PRIVATE "LINKER:--wrap=HAL_DMA_Start_IT")
set_property(TARGET ${CMAKE_PROJECT_NAME} APPEND PROPERTY LINK_DEPENDS
             "${CMAKE_SOURCE_DIR}/STM32H723XG_FLASH.ld")

# Resolve the source graph using the same definition/flag order as the C compiler.
set(app_config "${CMAKE_CURRENT_SOURCE_DIR}/USER_FILE/App/app_config.h")
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${app_config}")
set(probe "${CMAKE_CURRENT_BINARY_DIR}/CMakeFiles/telemetry_enabled.c")
file(WRITE "${probe}" [=[
#include "app_config.h"
#if APP_TELEMETRY_ENABLE == 1
R06_TELEMETRY 1
#elif APP_TELEMETRY_ENABLE == 0
R06_TELEMETRY 0
#else
#error Invalid APP_TELEMETRY_ENABLE
#endif
]=])
string(TOUPPER "${CMAKE_BUILD_TYPE}" build_type)
separate_arguments(app_c_flags NATIVE_COMMAND "${CMAKE_C_FLAGS} ${CMAKE_C_FLAGS_${build_type}}")
execute_process(COMMAND "${CMAKE_C_COMPILER}" ${app_overrides} "-I${CMAKE_CURRENT_SOURCE_DIR}/USER_FILE/App"
                ${app_c_flags} -E -P "${probe}"
                OUTPUT_VARIABLE probe_output OUTPUT_STRIP_TRAILING_WHITESPACE
                COMMAND_ERROR_IS_FATAL ANY)
if(NOT probe_output MATCHES "R06_TELEMETRY ([01])$")
    message(FATAL_ERROR "Compiler did not report the effective APP_TELEMETRY_ENABLE")
endif()
set(telemetry_enabled "${CMAKE_MATCH_1}")

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

# Add sources to executable
if(APP_LEGS_CONTROLLER STREQUAL "LEGACY")
    set(legacy_kin USER_FILE/Componnet/leg/leg_kin.c)
endif()
set(USER_SOURCES
    USER_FILE/Bsp/bsp_can.c
    USER_FILE/Bsp/bsp_dwt.c
    USER_FILE/Bsp/bsp_imu.c
    USER_FILE/Bsp/bsp_tim.c
    USER_FILE/Bsp/bsp_uart.c
    USER_FILE/Bsp/bsp_uart_callbacks.c
    USER_FILE/App/app_uart_bench.c
    USER_FILE/Bsp/bsp_sbus.c
    USER_FILE/App/app_motorSHS.c
    USER_FILE/App/app_motorQZB.c
    USER_FILE/App/app_legs.c
    USER_FILE/App/app_chassis.c
    USER_FILE/App/app_imu.c
    USER_FILE/App/app_rc.c
    USER_FILE/App/app_ctrl.c
    USER_FILE/App/app_scheduler.c
    USER_FILE/Componnet/pid/pid.c
    ${legacy_kin}
    USER_FILE/Componnet/vmc/vmc.c
    USER_FILE/Componnet/gait/gait.c
    USER_FILE/Componnet/att/att_est.c
    USER_FILE/Componnet/sbus/sbus.c
    USER_FILE/Componnet/motor_Communication_Protocol/mw_canSHS.c
    USER_FILE/Componnet/motor_Communication_Protocol/mw_canQZB.c
    USER_FILE/Componnet/wheel/wheel_mix.c
)
if(APP_LEGS_CONTROLLER STREQUAL "NEXT")
    add_subdirectory(USER_FILE/Componnet/control)
    target_link_libraries(${CMAKE_PROJECT_NAME} dog_ctrl_next)
    list(APPEND USER_SOURCES USER_FILE/App/app_legs_next.c)
    set_property(SOURCE USER_FILE/App/app_legs_next.c USER_FILE/App/app_legs.c USER_FILE/App/app_ctrl.c
                 APPEND PROPERTY COMPILE_FLAGS " -fstack-usage")
endif()
if(telemetry_enabled)
    list(APPEND USER_SOURCES USER_FILE/App/telemetry.c
         USER_FILE/Componnet/rtt/SEGGER_RTT.c USER_FILE/Componnet/rtt/SEGGER_RTT_ASM_ARMv7M.S)
endif()
target_sources(${CMAKE_PROJECT_NAME} PRIVATE ${USER_SOURCES})

# 仅对用户代码启用 -Og，保持可调试；CubeMX 生成代码与 HAL 仍按 CMAKE_BUILD_TYPE。
set_source_files_properties(${USER_SOURCES} PROPERTIES COMPILE_OPTIONS "-Og")

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    USER_FILE/Bsp
    USER_FILE/App
    USER_FILE/Componnet/rtt
    USER_FILE/Componnet/pid
    USER_FILE/Componnet/leg
    USER_FILE/Componnet/vmc
    USER_FILE/Componnet/gait
    USER_FILE/Componnet/att
    USER_FILE/Componnet/sbus
    USER_FILE/Componnet/motor_Communication_Protocol
    USER_FILE/Componnet/wheel
)

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    MWSHS_BUS_NUM=2
)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx

    # Add user defined libraries
)

set(telemetry_tools "${CMAKE_CURRENT_SOURCE_DIR}/tools/telemetry")
set(telemetry_out "${CMAKE_CURRENT_BINARY_DIR}/telemetry")
set(telemetry_outputs "${telemetry_out}/telemetry_generated.c"
    "${telemetry_out}/telemetry_generated.h" "${telemetry_out}/schema.json")
if(telemetry_enabled)
    find_package(Python3 REQUIRED COMPONENTS Interpreter)
    if(APP_LEGS_CONTROLLER STREQUAL "NEXT")
        set(next_registry "${telemetry_tools}/telemetry_next.json")
        set(next_registry_arg --extra-config "${next_registry}")
    endif()
    add_custom_command(OUTPUT ${telemetry_outputs}
        COMMAND "${Python3_EXECUTABLE}" "${telemetry_tools}/generate.py"
                --compile-commands "${CMAKE_BINARY_DIR}/compile_commands.json" --out "${telemetry_out}" ${next_registry_arg}
        DEPENDS "${telemetry_tools}/generate.py" "${telemetry_tools}/protocol.py" "${telemetry_tools}/telemetry_config.json"
                USER_FILE/App/app_config.h "${CMAKE_BINARY_DIR}/compile_commands.json" ${next_registry}
        VERBATIM)
    target_sources(${CMAKE_PROJECT_NAME} PRIVATE "${telemetry_out}/telemetry_generated.c")
    set_source_files_properties("${telemetry_out}/telemetry_generated.c" PROPERTIES COMPILE_OPTIONS "-Og")
    target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE "${telemetry_out}")
else()
    # Retire the previous schema when reconfiguring an existing build directory.
    file(REMOVE ${telemetry_outputs})
endif()
