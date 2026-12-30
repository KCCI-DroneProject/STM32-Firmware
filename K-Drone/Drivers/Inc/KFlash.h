#pragma once

#include <stdbool.h>
#include <stdint.h>

/* 내장 Flash를 지우고 쓴다. 앱과 부트로더가 함께 쓰므로 HAL과 FreeRTOS에 의존하지 않는다. */

/* 새 앱을 임시로 저장하는 공간 (뱅크 2). 앱과 부트로더 모두 지우고 쓸 수 있다. */
#define K_FLASH_STAGING_ADDRESS 0x08100000U
#define K_FLASH_STAGING_SIZE    (768U * 1024U)
/* 앱이 실행되는 공간 (뱅크 1). K_FLASH_ALLOW_APP을 정의한 부트로더에서만 지우고 쓸 수 있다. */
#define K_FLASH_APP_ADDRESS     0x08040000U
#define K_FLASH_APP_SIZE        (768U * 1024U)

#define K_FLASH_SECTOR_SIZE (128U * 1024U) /* 지우는 단위 */
#define K_FLASH_WRITE_SIZE  32U            /* 쓰는 단위 */
#define K_FLASH_WRITE_WORDS (K_FLASH_WRITE_SIZE / sizeof(uint32_t))

/* 두 함수 모두 끝날 때까지 기다린다. 허용하지 않는 주소거나 Flash 오류, 타임아웃이 나면 false를 반환한다.
   여러 태스크에서 동시에 호출하면 안 된다. */

/* address에서 시작하는 섹터 하나를 지운다. address는 섹터의 시작 주소여야 한다. */
bool KFlash_EraseSector(uint32_t address);
/* 32바이트를 쓴다. address는 32의 배수이고, 지운 뒤 아직 쓰지 않은 자리여야 한다. */
bool KFlash_Write(uint32_t address, const uint32_t data[K_FLASH_WRITE_WORDS]);
