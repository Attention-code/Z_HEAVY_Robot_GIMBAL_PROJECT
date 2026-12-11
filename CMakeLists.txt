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

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS ON)


# Define the build type
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Debug")
endif()

# Set the project name
set(CMAKE_PROJECT_NAME Z_HEAVY_Robot_GIMBAL_PROJECT)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

# Enable CMake support for ASM, C and C++ languages
enable_language(C CXX ASM)

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME})

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

# Add sources to executable
file(GLOB_RECURSE USER_SOURCES CONFIGURE_DEPENDS
    ${CMAKE_CURRENT_SOURCE_DIR}/USERS/Application/*.c
    ${CMAKE_CURRENT_SOURCE_DIR}/USERS/BSP/*.c
    ${CMAKE_CURRENT_SOURCE_DIR}/USERS/BSP/*.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/USERS/Components/*.c
)
target_sources(${CMAKE_PROJECT_NAME} PRIVATE ${USER_SOURCES})

# ROBOT：工程适配层（robot_port / robot_config / robot_adapter / robot_task）
file(GLOB ROBOT_SOURCES CONFIGURE_DEPENDS
    ${CMAKE_CURRENT_SOURCE_DIR}/ROBOT/*.c
)
target_sources(${CMAKE_PROJECT_NAME} PRIVATE ${ROBOT_SOURCES})

# SEGGER RTT：bsp_log 的输出后端（OpenOCD/DAPLink 通过 SWD 读取）
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/SystemView/SEGGER/SEGGER_RTT.c
    # SEGGER_SYSVIEW 已禁用：其 FreeRTOS 跟踪钩子读未配置的 RTT DOWN 通道
    # 导致 memcpy 越界 HardFault，且与 bsp_log 抢 RTT 通道。需要 SystemView
    # 时恢复下面三行并在 FreeRTOSConfig.h 恢复 SEGGER_SYSVIEW_FreeRTOS.h。
    # ${CMAKE_CURRENT_SOURCE_DIR}/SystemView/SEGGER/SEGGER_SYSVIEW.c
    # ${CMAKE_CURRENT_SOURCE_DIR}/SystemView/Sample/FreeRTOSV10/SEGGER_SYSVIEW_FreeRTOS.c
    # ${CMAKE_CURRENT_SOURCE_DIR}/SystemView/Sample/FreeRTOSV10/Config/Cortex-M/SEGGER_SYSVIEW_Config_FreeRTOS.c
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/USERS/Application/Task/Inc
    ${CMAKE_CURRENT_SOURCE_DIR}/USERS/Application/app
    ${CMAKE_CURRENT_SOURCE_DIR}/USERS/BSP/bsp_adc
    ${CMAKE_CURRENT_SOURCE_DIR}/USERS/BSP/bsp_can
    ${CMAKE_CURRENT_SOURCE_DIR}/USERS/BSP/bsp_dwt
    ${CMAKE_CURRENT_SOURCE_DIR}/USERS/BSP/bsp_gpio
    ${CMAKE_CURRENT_SOURCE_DIR}/USERS/BSP/bsp_led
    ${CMAKE_CURRENT_SOURCE_DIR}/USERS/BSP/bsp_log
    ${CMAKE_CURRENT_SOURCE_DIR}/USERS/BSP/bsp_mcu
    ${CMAKE_CURRENT_SOURCE_DIR}/USERS/BSP/bsp_pwm
    ${CMAKE_CURRENT_SOURCE_DIR}/USERS/BSP/bsp_spi
    ${CMAKE_CURRENT_SOURCE_DIR}/USERS/BSP/bsp_tick
    ${CMAKE_CURRENT_SOURCE_DIR}/USERS/BSP/bsp_uart
    ${CMAKE_CURRENT_SOURCE_DIR}/USERS/Components/Algorithm/alg_crc
    ${CMAKE_CURRENT_SOURCE_DIR}/USERS/Components/Algorithm/alg_kalman_filter
    ${CMAKE_CURRENT_SOURCE_DIR}/USERS/Components/Algorithm/alg_lpf
    ${CMAKE_CURRENT_SOURCE_DIR}/USERS/Components/Algorithm/pid
    ${CMAKE_CURRENT_SOURCE_DIR}/USERS/Components/Algorithm/alg_quaternion
    ${CMAKE_CURRENT_SOURCE_DIR}/USERS/Components/Algorithm/alg_ramp
    ${CMAKE_CURRENT_SOURCE_DIR}/USERS/Components/Algorithm/alg_rls
    ${CMAKE_CURRENT_SOURCE_DIR}/USERS/Components/Algorithm/alg_smc
    ${CMAKE_CURRENT_SOURCE_DIR}/USERS/Components/Module/bmi088
    ${CMAKE_CURRENT_SOURCE_DIR}/USERS/Components/Module/image_transmission
    ${CMAKE_CURRENT_SOURCE_DIR}/USERS/Components/Module/ix6_remote
    ${CMAKE_CURRENT_SOURCE_DIR}/USERS/Components/Module/minipc
    ${CMAKE_CURRENT_SOURCE_DIR}/USERS/Components/Module/motor
    ${CMAKE_CURRENT_SOURCE_DIR}/USERS/Components/Module/referee
    ${CMAKE_CURRENT_SOURCE_DIR}/SystemView/SEGGER
    ${CMAKE_CURRENT_SOURCE_DIR}/SystemView/Config
    ${CMAKE_CURRENT_SOURCE_DIR}/SystemView/Sample/FreeRTOSV10
    ${CMAKE_CURRENT_SOURCE_DIR}/Middlewares/ST/ARM/DSP/Inc
)

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined symbols
    # RTT 上行缓冲：通道 0 文本日志 + 通道 1~8 波形（4 轮目标/反馈）
    SEGGER_RTT_MAX_NUM_UP_BUFFERS=9
)

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# C++ for embedded: no exceptions, no RTTI
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -fno-exceptions -fno-rtti -fno-use-cxa-atexit")

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx
    ${CMAKE_CURRENT_SOURCE_DIR}/Middlewares/ST/ARM/DSP/Lib/arm_cortexM7lfdp_math.lib

    # Add user defined libraries
)
