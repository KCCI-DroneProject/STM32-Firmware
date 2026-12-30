#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "KAppInfo.h"

/* Flash에 저장된 앱 전체를 검사한다. 앱과 부트로더가 같은 기준으로 판단하도록 함께 쓴다. */

/* address에 저장된 앱의 스택 주소, 시작 주소, 크기를 확인하고 CRC32를 빌드 때 저장한 값과 비교한다.
   앱 전체를 읽으므로 시간이 걸린다. */
bool KAppImage_IsValid(uint32_t address);
/* address에 저장된 앱의 정보. 내용은 KAppImage_IsValid()가 true일 때만 믿을 수 있다. */
const KAppInfo *KAppImage_GetInfo(uint32_t address);
