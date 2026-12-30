#pragma once

/* SDMMC1 인터럽트에서 저장 태스크로 전달하는 전송 결과 */
typedef enum
{
    K_SD_READ,
    K_SD_WRITE,
    K_SD_ERROR
} KSdEvent;
