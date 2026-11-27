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
set(CMAKE_PROJECT_NAME opto)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

# Enable CMake support for ASM and C languages
enable_language(C ASM)

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME})

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    # ---- 应用层（从原 MDK 工程迁移，与 CubeMX 生成代码同目录）----
    Core/Src/f103_uart.c        # F103 驱动板（USART2 + DMA 发送）
    Core/Src/optical_flow.c     # 光流 UP-F7（USART1）
    Core/Src/imu10.c            # 10轴 IMU（USART3）
    Core/Src/vision.c           # K230 视觉（UART5）
    Core/Src/mecanum.c          # 麦轮正/逆运动学（纯数学）
    Core/Src/motor.c            # 四轮速度下发
    Core/Src/nav_ekf.c          # 融合定位（TIM6 中断 100Hz）
    Core/Src/oled.c             # SSD1306 驱动（硬件 I2C1，帧缓冲 + 脏页刷新）
    Core/Src/font.c             # 字库：ASCII 16x8 + 中文 16x16
    Core/Src/servo.c            # 双杆围栏舵机（TIM2 PWM）
    Core/Src/robot_state.c      # 整车状态机
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined include paths
)

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined symbols
)

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx

    # Add user defined libraries
)

# ---- 额外产出 .hex / .bin，方便用 STM32CubeProgrammer 或 ST-LINK Utility 烧录 ----
add_custom_command(TARGET ${CMAKE_PROJECT_NAME} POST_BUILD
    COMMAND ${CMAKE_OBJCOPY} -O ihex   $<TARGET_FILE:${CMAKE_PROJECT_NAME}> ${CMAKE_PROJECT_NAME}.hex
    COMMAND ${CMAKE_OBJCOPY} -O binary $<TARGET_FILE:${CMAKE_PROJECT_NAME}> ${CMAKE_PROJECT_NAME}.bin
    COMMENT "Generating ${CMAKE_PROJECT_NAME}.hex / .bin"
)
