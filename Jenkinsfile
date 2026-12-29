// 단계 구성, 빌드 시점, 알림은 Pi5-JenkinsServer의 vars/kdronePipeline.groovy가 정한다.
@Library('kdrone') _

kdronePipeline(
    project: 'STM32-Firmware',
    timeout: 10,
    clean: ['build'],
    debug: '''
        cmake --preset Debug
        cmake --build --preset Debug
        arm-none-eabi-objcopy -O binary build/Debug/KCCI-Drone.elf build/Debug/KCCI-Drone.bin
    ''',
    release: '''
        cmake --preset Release
        cmake --build --preset Release
        arm-none-eabi-objcopy -O binary build/Release/KCCI-Drone.elf build/Release/KCCI-Drone.bin
    ''',
    // 정기 빌드처럼 Debug를 빌드하지 않으면 Release만 올라간다.
    upload: 'build/Release/KCCI-Drone.elf, build/Release/KCCI-Drone.bin, build/Release/KCCI-Drone.map, ' +
        'build/Debug/KCCI-Drone.elf, build/Debug/KCCI-Drone.bin, build/Debug/KCCI-Drone.map',
    // CubeMX가 만든 HAL, 미들웨어 경고는 뺀다.
    warningExcludes: ['.*/Drivers/.*', '.*/Middlewares/.*']
)