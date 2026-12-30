#pragma once

#include <stdbool.h>

/* 임시 저장 공간에 정상인 새 앱이 있으면 앱 자리로 복사한다. 없으면 아무것도 바꾸지 않는다.
   복사에 실패하면 새 앱을 남겨 둔 채 재부팅해 다시 시도한다. 결과는 KBoot_IsAppValid()로 확인한다. */
void KBoot_InstallUpdate(void);
/* 앱의 스택 주소, 시작 주소, 크기를 검사하고 앱 전체의 CRC32를 빌드 때 저장한 값과 비교한다. */
bool KBoot_IsAppValid(void);
/* 앱으로 점프하고 돌아오지 않는다. KBoot_IsAppValid()가 true일 때만 호출한다. */
void KBoot_JumpToApp(void);
