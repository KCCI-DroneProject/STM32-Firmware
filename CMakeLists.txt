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
set(CMAKE_PROJECT_NAME KCCI-Drone)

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

# CubeMX가 다시 만드는 링커 파일 대신 직접 관리하는 파일을 쓴다. 툴체인 파일도 다시 만들어지므로 여기서 경로만 바꾼다.
string(REPLACE "STM32H743xx_FLASH.ld" "KDrone_FLASH.ld" CMAKE_EXE_LINKER_FLAGS "${CMAKE_EXE_LINKER_FLAGS}")
set_property(TARGET ${CMAKE_PROJECT_NAME} APPEND PROPERTY LINK_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/KDrone_FLASH.ld")

# 링크가 끝난 뒤 부트로더가 검사할 앱 크기와 CRC32를 elf에 채운다.
find_package(Python3 REQUIRED COMPONENTS Interpreter)
set(APP_INFO_SCRIPT "${CMAKE_CURRENT_SOURCE_DIR}/scripts/fill_app_info.py")
set_property(TARGET ${CMAKE_PROJECT_NAME} APPEND PROPERTY LINK_DEPENDS "${APP_INFO_SCRIPT}")
add_custom_command(TARGET ${CMAKE_PROJECT_NAME} POST_BUILD
    COMMAND Python3::Interpreter "${APP_INFO_SCRIPT}" "$<TARGET_FILE:${CMAKE_PROJECT_NAME}>"
    VERBATIM
)
# SD_Driver는 AXI SRAM 전용 버퍼를 사용하는 KSd.c에서 제공한다.
set_source_files_properties(FATFS/Target/sd_diskio.c PROPERTIES HEADER_FILE_ONLY TRUE)
# 마운트마다 힙을 사용하는 기본 동기화 구현 대신 KSd.c의 정적 세마포어를 사용한다.
set_source_files_properties(Middlewares/Third_Party/FatFs/src/option/syscall.c
    TARGET_DIRECTORY FatFs PROPERTIES HEADER_FILE_ONLY TRUE)
# 카드 초기화 중 HAL의 기본 데이터 대기 한도(UINT32_MAX ms)를 제한한다.
set_source_files_properties(Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_sd.c
    TARGET_DIRECTORY STM32_Drivers PROPERTIES COMPILE_DEFINITIONS SDMMC_SWDATATIMEOUT=1000U)

set_property(TARGET ${CMAKE_PROJECT_NAME} APPEND PROPERTY LINK_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/STM32H743xx_FLASH.ld")

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

# K-Drone 소스 폴더 목록 — 폴더를 새로 만들면 여기에 추가한다.
# CONFIGURE_DEPENDS: 폴더 안에 파일을 추가·삭제하면 다음 빌드 때 자동으로 재구성된다.
file(GLOB KDRONE_SOURCES CONFIGURE_DEPENDS
    K-Drone/App/Src/*.c
    K-Drone/Commands/Src/*.c
    K-Drone/Drivers/Src/*.c
    K-Drone/Flight/Src/*.c
    K-Drone/Tasks/Src/*.c
    K-Drone/Utils/Src/*.c
)

# K-Drone 헤더 폴더 목록 — 폴더를 새로 만들면 여기에 추가한다.
set(KDRONE_INCLUDE_DIRS
    K-Drone/App/Inc
    K-Drone/Drivers/Inc
    K-Drone/System
    K-Drone/Flight/Inc
    K-Drone/Tasks/Inc
    K-Drone/Utils/Inc
)

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user sources here
    ${KDRONE_SOURCES}
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined include paths
    ${KDRONE_INCLUDE_DIRS}
)

# 미리 컴파일할 표준 헤더 (모든 C 소스에 자동 포함된다)
target_precompile_headers(${CMAKE_PROJECT_NAME} PRIVATE
    <errno.h>
    <stdarg.h>
    <stdbool.h>
    <stdint.h>
    <stdio.h>
    <stdlib.h>
    <string.h>
    <strings.h>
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
