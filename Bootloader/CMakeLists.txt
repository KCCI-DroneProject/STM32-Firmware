cmake_minimum_required(VERSION 3.22)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

project(KBootloader C ASM)

# 툴체인 파일은 팀 앱 기준이므로 링커 스크립트와 map 파일 이름을 빼고, 아래에서 프로그램마다 지정한다.
string(REGEX REPLACE " -T \"[^\"]*\"" "" CMAKE_EXE_LINKER_FLAGS "${CMAKE_EXE_LINKER_FLAGS}")
string(REGEX REPLACE " -Wl,-Map=[^ ]*" "" CMAKE_EXE_LINKER_FLAGS "${CMAKE_EXE_LINKER_FLAGS}")

set(FIRMWARE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/..")
set(LINKER_DIR "${CMAKE_CURRENT_SOURCE_DIR}/Linker")

# 부트로더와 테스트 앱이 함께 쓰는 소스
set(COMMON_SOURCES
    Common/KLed.c
    ${FIRMWARE_DIR}/Core/Src/system_stm32h7xx.c
    ${FIRMWARE_DIR}/startup_stm32h743xx.s
)

# name: 실행 파일 이름. Linker/<name>_FLASH.ld의 메모리 범위에 링크한다. 나머지 인자는 전용 소스다.
function(kboot_add_program name)
    set(MEMORY_SCRIPT "${LINKER_DIR}/${name}_FLASH.ld")
    set(SECTIONS_SCRIPT "${LINKER_DIR}/KSections.ld")

    add_executable(${name} ${ARGN} ${COMMON_SOURCES})
    # K-Drone/System: 앱과 함께 쓰는 KAppInfo.h
    target_include_directories(${name} PRIVATE Common ${FIRMWARE_DIR}/K-Drone/System)
    target_include_directories(${name} SYSTEM PRIVATE
        ${FIRMWARE_DIR}/Drivers/CMSIS/Include
        ${FIRMWARE_DIR}/Drivers/CMSIS/Device/ST/STM32H7xx/Include
    )
    # USE_PWR_LDO_SUPPLY: 스타트업의 ExitRun0Mode()가 팀 앱과 같은 방식으로 전원을 설정하게 한다.
    target_compile_definitions(${name} PRIVATE STM32H743xx USE_PWR_LDO_SUPPLY)
    target_link_options(${name} PRIVATE
        "-T${MEMORY_SCRIPT}"
        "-T${SECTIONS_SCRIPT}"
        "-Wl,-Map=${name}.map"
    )
    # 링커 파일만 고쳐도 다시 링크한다.
    set_target_properties(${name} PROPERTIES LINK_DEPENDS "${MEMORY_SCRIPT};${SECTIONS_SCRIPT}")
endfunction()

# KFlash, KAppImage는 앱과 함께 쓴다.
kboot_add_program(KBoot
    Boot/main.c
    Boot/KBoot.c
    ${FIRMWARE_DIR}/K-Drone/Drivers/Src/KFlash.c
    ${FIRMWARE_DIR}/K-Drone/Utils/Src/KAppImage.c
)
target_include_directories(KBoot PRIVATE ${FIRMWARE_DIR}/K-Drone/Drivers/Inc ${FIRMWARE_DIR}/K-Drone/Utils/Inc)
# 앱 자리를 지우고 쓰는 것은 부트로더에만 허용한다.
target_compile_definitions(KBoot PRIVATE K_FLASH_ALLOW_APP)

kboot_add_program(KTestApp TestApp/main.c)
