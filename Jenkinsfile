// 에이전트 PATH에 cmake(3.22 이상), ninja, arm-none-eabi-gcc가 있어야 한다.
def run(String command)
{
    if (isUnix())
    {
        sh command
    }
    else
    {
        bat command
    }
}

pipeline {
    agent any

    options {
        timeout(time: 10, unit: 'MINUTES')
    }

    stages {
        stage('Clean') {
            steps {
                // 이전 빌드의 CMake 캐시가 결과에 영향을 주지 않게 한다.
                dir('build') {
                    deleteDir()
                }
            }
        }

        stage('Debug') {
            steps {
                run 'cmake --preset Debug'
                run 'cmake --build --preset Debug'
            }
        }

        stage('Release') {
            steps {
                run 'cmake --preset Release'
                run 'cmake --build --preset Release'
            }
        }
    }

    post {
        success {
            archiveArtifacts artifacts: 'build/*/KCCI-Drone.elf, build/*/KCCI-Drone.map', fingerprint: true
        }
    }
}
