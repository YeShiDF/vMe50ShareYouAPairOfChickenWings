# ============================================================
# STM32F103 工程 CMake 入口
# 宏定义(STM32F103xE / USE_HAL_DRIVER)、HAL 源文件、链接库
# 全部来自 cmake/stm32cubemx/CMakeLists.txt（CubeMX 生成）
# ============================================================
cmake_minimum_required(VERSION 3.22)
project(new_error C ASM)

set(CMAKE_CXX_STANDARD 14)

# 先建目标，再由 cmake/stm32cubemx 往里塞源文件
add_executable(new_error
        Core/Inc/servo.h
        Core/Src/servo.c
        Core/Inc/cmd_queue.h
        Core/Src/cmd_queue.c
        Core/Inc/app.h
        Core/Src/app.c)

add_subdirectory(cmake/stm32cubemx)

# ---------- 用户自己的源文件（CubeMX 不管这部分）----------
target_sources(new_error PRIVATE
    Core/Src/uart.c
)
