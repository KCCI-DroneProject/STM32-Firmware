// 에이전트 PATH에 cmake(3.22 이상), ninja, arm-none-eabi-gcc가 있어야 한다.
// kdrone* 함수는 Pi5-JenkinsServer의 vars/에 있다.
@Library('kdrone') _

pipeline {
    agent any
    options {
        disableConcurrentBuilds()
        buildDiscarder(logRotator(numToKeepStr: '20'))
        timeout(time: 10, unit: 'MINUTES')
    }
    stages {
        stage('Clean') {
            steps {
                kdroneNotify 'STM32-Firmware', 'started'
                // 이전 빌드의 CMake 캐시가 결과에 영향을 주지 않게 한다.
                dir('build') { deleteDir() }
                // Debug와 Release 출력을 모두 모아 경고를 기록한다. 여기서 한 번만 비운다.
                writeFile file: 'build.log', text: ''
            }
        }
        stage('Debug') {
            steps {
                kdroneSh '''
                    cmake --preset Debug
                    cmake --build --preset Debug
                '''
            }
        }
        stage('Release') {
            steps {
                kdroneSh '''
                    cmake --preset Release
                    cmake --build --preset Release
                '''
            }
        }
    }
    post {
        // CubeMX가 만든 HAL, 미들웨어 경고는 뺀다.
        always  { kdroneWarnings excludes: ['.*/Drivers/.*', '.*/Middlewares/.*'] }
        success { archiveArtifacts artifacts: 'build/*/KCCI-Drone.elf, build/*/KCCI-Drone.map', fingerprint: true }
        cleanup { kdroneNotify 'STM32-Firmware' }
    }
}