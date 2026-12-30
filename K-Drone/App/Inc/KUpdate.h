#pragma once

#include <stdbool.h>
#include <stdint.h>

/* 새 앱을 받아 임시 저장 공간에 쓴다. 데이터를 어디서 받았는지(USB, UART)는 알지 못한다.
   Begin → Write 반복 → Finish 순서로 한 태스크에서만 호출한다. */

/* 해제 상태이고 모터가 모두 멈춰 있는지 확인한다. Begin을 부르기 전에 확인한다. */
bool KUpdate_IsAllowed(void);

/* 받을 크기를 정하고 필요한 섹터를 지운다. 끝날 때까지 기다린다. (섹터마다 약 1초)
   이미 받는 중이었으면 처음부터 다시 시작한다. */
bool KUpdate_Begin(uint32_t size);
/* 받은 데이터를 이어서 쓴다. length는 아무 값이나 된다. Begin에서 정한 크기를 넘거나 쓰지 못하면
   업데이트를 취소하고 false를 반환한다. */
bool KUpdate_Write(const uint8_t *data, uint32_t length);
/* 모두 받았는지, 정상인 앱인지 확인한다. true면 다음 부팅 때 부트로더가 설치한다. false면 업데이트를 취소한다. */
bool KUpdate_Finish(void);
/* 받는 중이면 그만두고 지금까지 받은 앱을 못 쓰게 지운다. (약 1초) 받는 중이 아니면 아무것도 하지 않는다. */
void KUpdate_Cancel(void);
