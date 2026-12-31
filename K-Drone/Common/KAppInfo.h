#pragma once

#include <stdint.h>

/* 앱이 저장하고 부트로더가 읽는 앱 정보. 둘이 같은 형식을 쓰도록 이 파일을 함께 include한다. */

/* 앱 시작 주소(0x08040000) + 벡터 테이블 크기(0x298). KDrone_FLASH.ld의 .app_info 위치와 같아야 한다. */
#define K_APP_INFO_ADDRESS      0x08040298U
#define K_APP_INFO_VERSION_SIZE 16U

typedef struct
{
    /* size와 crc는 링크가 끝나야 알 수 있어 빌드 후 스크립트가 채운다. */
    uint32_t size; /* 벡터 테이블부터 앱 끝까지의 바이트 수 */
    uint32_t crc;  /* 이 4바이트를 뺀 앱 전체의 CRC32 */
    char version[K_APP_INFO_VERSION_SIZE];
} KAppInfo;

_Static_assert(sizeof(KAppInfo) == 24U, "KAppInfo layout is shared with the bootloader");
