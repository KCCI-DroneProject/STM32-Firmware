// 단계 구성, 빌드 시점, 알림은 Pi5-JenkinsServer의 vars/kdronePipeline.groovy가 정한다.
@Library('kdrone') _

kdronePipeline(
    project: 'STM32-Firmware',
    timeout: 10,
    clean: ['build', 'Bootloader/build'],
    // 부트로더는 따로 빌드하지만 결과물(KBoot)은 build/<Debug|Release>/bootloader에 나온다.
    debug: '''
        cmake --preset Debug
        cmake --build --preset Debug
        arm-none-eabi-objcopy -O binary build/Debug/KCCI-Drone.elf build/Debug/KCCI-Drone.bin
        cmake -S Bootloader --preset Debug
        cmake --build Bootloader/build/Debug
    ''',
    release: '''
        cmake --preset Release
        cmake --build --preset Release
        arm-none-eabi-objcopy -O binary build/Release/KCCI-Drone.elf build/Release/KCCI-Drone.bin
        cmake -S Bootloader --preset Release
        cmake --build Bootloader/build/Release
    ''',
    // 정기 빌드처럼 Debug를 빌드하지 않으면 Release만 올라간다.
    upload: 'build/Release/KCCI-Drone.elf, build/Release/KCCI-Drone.bin, build/Release/KCCI-Drone.map, ' +
        'build/Release/bootloader/KBoot.elf, build/Release/bootloader/KBoot.bin, build/Release/bootloader/KBoot.map, ' +
        'build/Debug/KCCI-Drone.elf, build/Debug/KCCI-Drone.bin, build/Debug/KCCI-Drone.map, ' +
        'build/Debug/bootloader/KBoot.elf, build/Debug/bootloader/KBoot.bin, build/Debug/bootloader/KBoot.map',
    // CubeMX가 만든 HAL, 미들웨어 경고는 뺀다.
    warningExcludes: ['.*/Drivers/.*', '.*/Middlewares/.*']
)