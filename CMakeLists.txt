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
set(CMAKE_PROJECT_NAME robotic_arm)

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
# 分层目录（与 CubeMX 生成的 Core/ 分开，重新生成代码不会互相覆盖）：
#   bsp/          板级：can / uart / LED
#   device/       器件：motor / telemetry
#   dsp/          算法：pid 等（按需添加）
#   application/  应用：global_data 等共享数据
#   task/         任务：线程入口函数（只调用其它层 API，不实现控制逻辑）
# 每个模块的文件直接放在模块目录下（不设 Inc/Src），新增模块不用改这里。
#
# 注意：改动本文件或增删目录后，CLion 需要重新加载项目模型，
#       否则界面会整片标红（但 Build 正常）。
#       操作：Tools → CMake → Reload CMake Project
file(GLOB_RECURSE USER_SOURCES CONFIGURE_DEPENDS
    ${CMAKE_CURRENT_SOURCE_DIR}/bsp/*/*.c
    ${CMAKE_CURRENT_SOURCE_DIR}/device/*/*.c
    ${CMAKE_CURRENT_SOURCE_DIR}/dsp/*/*.c
    ${CMAKE_CURRENT_SOURCE_DIR}/task/*/*.c
    ${CMAKE_CURRENT_SOURCE_DIR}/application/*.c
)
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    ${USER_SOURCES}
)

# Add include paths
# 注意：task/ 下既有 all_task.h 又有子目录，直接写 task/* 会把头文件也当成 -I 路径，
#       所以这里先过滤出真正的目录再加进去。
file(GLOB TASK_ENTRIES CONFIGURE_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/task/*)
set(TASK_INCLUDE_DIRS "")
foreach(entry ${TASK_ENTRIES})
    if(IS_DIRECTORY ${entry})
        list(APPEND TASK_INCLUDE_DIRS ${entry})
    endif()
endforeach()

file(GLOB USER_INCLUDE_DIRS CONFIGURE_DEPENDS
    ${CMAKE_CURRENT_SOURCE_DIR}/bsp/*
    ${CMAKE_CURRENT_SOURCE_DIR}/device/*
    ${CMAKE_CURRENT_SOURCE_DIR}/dsp/*
    ${CMAKE_CURRENT_SOURCE_DIR}/task
    ${CMAKE_CURRENT_SOURCE_DIR}/application
)
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    ${USER_INCLUDE_DIRS}
    ${TASK_INCLUDE_DIRS}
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
