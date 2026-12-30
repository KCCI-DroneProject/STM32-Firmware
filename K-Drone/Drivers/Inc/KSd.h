#pragma once

#include "ff.h"

/* SDMMC1 인터럽트에서 저장 태스크로 전달하는 전송 결과 */
typedef enum
{
    K_SD_READ,
    K_SD_WRITE,
    K_SD_ERROR
} KSdEvent;

/* 마운트와 파일 입출력은 AppTask에서 수행한다. 이미 마운트된 경우 그대로 사용한다. */
FRESULT KSd_Mount(void);
/* 모든 파일을 닫은 뒤 소유 태스크에서 호출한다. */
bool KSd_Unmount(void);
bool KSd_HasFault(void);
