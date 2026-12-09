// 에이전트 PATH에 cmake(3.22 이상), ninja, arm-none-eabi-gcc, jq가 있어야 한다.
// recordIssues는 Jenkins에 Warnings NG 플러그인(warnings-ng)이 있어야 한다.
def runCommand(String command)
{
    if (isUnix())
    {
        // pipefail이 없으면 빌드가 실패해도 tee 때문에 성공으로 끝난다.
        sh """#!/bin/bash
            set -o pipefail
            ${command} 2>&1 | tee -a build.log
        """
    }
    else
    {
        bat command
    }
}

pipeline {
    agent any

    options {
        disableConcurrentBuilds()
        buildDiscarder(logRotator(numToKeepStr: '20'))
        timeout(time: 10, unit: 'MINUTES')
    }

    environment {
        SLACKBOT_URL = 'http://10.10.16.76:8080'   // Pi5 주소. 컨테이너 안이라 localhost는 안 된다.
        PROJECT = 'STM32-Firmware'                 // 알림 제목에 보이는 이름
    }

    stages {
        stage('Clean') {
            steps {
                // 이전 빌드의 CMake 캐시가 결과에 영향을 주지 않게 한다.
                dir('build') {
                    deleteDir()
                }
                // Debug와 Release 출력을 모두 모아 경고를 기록한다. 여기서 한 번만 비운다.
                writeFile file: 'build.log', text: ''
            }
        }

        stage('Debug') {
            steps {
                runCommand 'cmake --preset Debug'
                runCommand 'cmake --build --preset Debug'
            }
        }

        stage('Release') {
            steps {
                runCommand 'cmake --preset Release'
                runCommand 'cmake --build --preset Release'
            }
        }
    }

    post {
        always {
            // 컴파일러 경고를 파일별로 정리한다. CubeMX가 만든 HAL, 미들웨어 경고는 뺀다.
            recordIssues tools: [gcc(pattern: 'build.log')],
                         filters: [excludeFile('.*/Drivers/.*'), excludeFile('.*/Middlewares/.*')]
        }

        success {
            archiveArtifacts artifacts: 'build/*/KCCI-Drone.elf, build/*/KCCI-Drone.map', fingerprint: true
        }

        // cleanup은 success보다 나중에 실행되므로 산출물 보관 실패까지 반영된 결과를 알린다.
        cleanup {
            // currentBuild는 Groovy 값이라 환경 변수로 넘긴다.
            withEnv(["BUILD_STATUS=${currentBuild.currentResult}"]) {
                withCredentials([string(credentialsId: 'slackbot-notify-token', variable: 'NOTIFY_TOKEN')]) {
                    sh '''#!/bin/bash
                        message=""
                        if [ "$BUILD_STATUS" = FAILURE ] && [ -f build.log ]; then
                            # 오류 줄과 바로 아래 설명만 뽑는다. 없으면 로그 끝부분을 보낸다.
                            errors=$(grep -E -A 3 'error:|CMake Error|undefined reference|multiple definition' build.log || tail -n 20 build.log)
                            errors=$(printf '%s' "${errors//"$WORKSPACE/"/}" | head -c 3500 | iconv -c -f UTF-8 -t UTF-8)
                            message=$(printf '```\\n%s\\n```' "$errors")
                        fi

                        jq -n --arg status "$BUILD_STATUS" --arg project "$PROJECT" --arg branch "${GIT_BRANCH#origin/}" \
                              --arg commit "$GIT_COMMIT" --arg repo "$GIT_URL" \
                              --arg url "$BUILD_URL" --arg message "$message" \
                              '{type:"build", status:($status|ascii_downcase), project:$project, branch:$branch, commit:$commit, repo:$repo, url:$url, message:$message}' |
                        curl -fsS -m 10 -X POST "$SLACKBOT_URL/notify" \
                             -H "Authorization: Bearer $NOTIFY_TOKEN" \
                             -H "Content-Type: application/json" \
                             --data-binary @- || echo "Slack 알림 전송 실패 (빌드 결과에는 영향 없음)"

                        # 다음 빌드가 체크아웃에서 실패했을 때 이번 오류를 다시 보내지 않게 지운다.
                        rm -f build.log
                    '''
                }
            }
        }
    }
}