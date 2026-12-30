#include "KAppInfo.h"

#include "KDefine.h"

/* 빌드 후 스크립트가 채우기 전의 값. 앱 크기로 쓸 수 없는 값이라 부트로더가 거부한다. */
#define K_APP_INFO_UNSET 0xFFFFFFFFU

/* 코드에서 읽지 않으므로 used가 없으면 컴파일러가 지운다. 위치는 KDrone_FLASH.ld가 정한다. */
static const KAppInfo appInfo __attribute__((section(".app_info"), used)) = {
    .size = K_APP_INFO_UNSET,
    .crc = K_APP_INFO_UNSET,
    .version = K_STM_VERSION,
};
