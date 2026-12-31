cmake_minimum_required(VERSION 3.22)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

project(KBootloader C ASM)

# 툴체인 파일은 팀 앱 기준이므로 링커 스크립트와 map 파일 이름을 빼고, 아래에서 따로 지정한다.
string(REGEX REPLACE " -T \"[^\"]*\"" "" CMAKE_EXE_LINKER_FLAGS "${CMAKE_EXE_LINKER_FLAGS}")
string(REGEX REPLACE " -Wl,-Map=[^ ]*" "" CMAKE_EXE_LINKER_FLAGS "${CMAKE_EXE_LINKER_FLAGS}")

set(FIRMWARE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/..")
set(LINKER_SCRIPT "${CMAKE_CURRENT_SOURCE_DIR}/Linker/KBoot_FLASH.ld")
# 결과물(.elf, .bin, .map)은 앱과 섞이지 않게 저장소 루트의 build/<Debug|Release>/bootloader에 둔다.
get_filename_component(OUTPUT_DIR "${FIRMWARE_DIR}/build/${CMAKE_BUILD_TYPE}/bootloader" ABSOLUTE)
file(MAKE_DIRECTORY "${OUTPUT_DIR}")

# K-Drone, Core, 스타트업 소스는 앱과 함께 쓴다.
add_executable(KBoot
    Boot/main.c
    Boot/KBoot.c
    ${FIRMWARE_DIR}/K-Drone/Drivers/Src/KFlash.c
    ${FIRMWARE_DIR}/K-Drone/Drivers/Src/KLed.c
    ${FIRMWARE_DIR}/K-Drone/Utils/Src/KAppImage.c
    ${FIRMWARE_DIR}/Core/Src/system_stm32h7xx.c
    ${FIRMWARE_DIR}/startup_stm32h743xx.s
)

target_include_directories(KBoot PRIVATE
    ${FIRMWARE_DIR}/K-Drone/Drivers/Inc
    ${FIRMWARE_DIR}/K-Drone/Common
    ${FIRMWARE_DIR}/K-Drone/Utils/Inc
)
target_include_directories(KBoot SYSTEM PRIVATE
    ${FIRMWARE_DIR}/Drivers/CMSIS/Include
    ${FIRMWARE_DIR}/Drivers/CMSIS/Device/ST/STM32H7xx/Include
)

target_compile_definitions(KBoot PRIVATE
    STM32H743xx
    # 스타트업의 ExitRun0Mode()가 팀 앱과 같은 방식으로 전원을 설정하게 한다.
    USE_PWR_LDO_SUPPLY
    # 앱 자리를 지우고 쓰는 것은 부트로더에만 허용한다.
    K_FLASH_ALLOW_APP
)

target_link_options(KBoot PRIVATE "-T${LINKER_SCRIPT}" "-Wl,-Map=${OUTPUT_DIR}/KBoot.map")
set_target_properties(KBoot PROPERTIES
    # 링커 파일만 고쳐도 다시 링크한다.
    LINK_DEPENDS "${LINKER_SCRIPT}"
    RUNTIME_OUTPUT_DIRECTORY "${OUTPUT_DIR}"
)
add_custom_command(TARGET KBoot POST_BUILD
    COMMAND ${CMAKE_OBJCOPY} -O binary "$<TARGET_FILE:KBoot>" "${OUTPUT_DIR}/KBoot.bin"
    VERBATIM
)
