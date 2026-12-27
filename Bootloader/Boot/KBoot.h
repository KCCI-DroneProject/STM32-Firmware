#pragma once

#include <stdbool.h>

/* 앱 벡터 테이블의 스택 주소와 시작 주소만 검사한다. 앱 전체가 온전한지는 알 수 없다. */
bool KBoot_IsAppValid(void);
/* 앱으로 점프하고 돌아오지 않는다. KBoot_IsAppValid()가 true일 때만 호출한다. */
void KBoot_JumpToApp(void);
