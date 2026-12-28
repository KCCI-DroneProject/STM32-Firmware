#pragma once

#include <stdbool.h>

/* 앱의 스택 주소, 시작 주소, 크기를 검사하고 앱 전체의 CRC32를 빌드 때 저장한 값과 비교한다. */
bool KBoot_IsAppValid(void);
/* 앱으로 점프하고 돌아오지 않는다. KBoot_IsAppValid()가 true일 때만 호출한다. */
void KBoot_JumpToApp(void);
