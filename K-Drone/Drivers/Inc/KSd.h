#pragma once

#include <stdbool.h>

/* SDMMC1 인터럽트에서 저장 태스크로 전달하는 전송 결과 */
typedef enum
{
    K_SD_READ,
    K_SD_WRITE,
    K_SD_ERROR
} KSdEvent;

/* 모든 파일을 닫은 뒤 소유 태스크에서 호출한다. */
bool KSd_Unmount(void);
bool KSd_HasFault(void);
