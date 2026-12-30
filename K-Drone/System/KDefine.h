#pragma once

/* Version */
#define K_STM_VERSION "0.2.0"
#define K_BANNER                                                                                                  \
    "----------------------------------------------------------------------------",                               \
    " ___  __              ________  ________  ________  ________   _______",                                     \
    "|\\  \\|\\  \\           |\\   ___ \\|\\   __  \\|\\   __  \\|\\   ___  \\|\\  ___ \\",                      \
    "\\ \\  \\/  /|_  _______\\ \\  \\_|\\ \\ \\  \\|\\  \\ \\  \\|\\  \\ \\  \\\\ \\  \\ \\   __/|",             \
    " \\ \\   ___  \\|\\_______\\ \\  \\ \\\\ \\ \\   _  _\\ \\  \\\\\\  \\ \\  \\\\ \\  \\ \\  \\_|/__",         \
    "  \\ \\  \\\\ \\  \\|_______|\\ \\  \\_\\\\ \\ \\  \\\\  \\\\ \\  \\\\\\  \\ \\  \\\\ \\  \\ \\  \\_|\\ \\", \
    "   \\ \\__\\\\ \\__\\         \\ \\_______\\ \\__\\\\ _\\\\ \\_______\\ \\__\\\\ \\__\\ \\_______\\",        \
    "    \\|__| \\|__|          \\|_______|\\|__|\\|__|\\|_______|\\|__| \\|__|\\|_______|",                      \
    "----------------------------------------------------------------------------"

/* System */
// DEBUG는 Debug 빌드에서만 CMake(cmake/stm32cubemx)가 정의한다.
#ifdef DEBUG
#define K_DEBUG 1
#else
#define K_DEBUG 0
#endif

#define KAPP_PERIOD_MS     1
/* 재부팅 전에 안내 문구와 종료 로그가 PC로 전송될 시간 */
#define K_SYS_DFU_DELAY_MS 100

/* USB 수신 큐가 가득 차면 새로 들어오는 바이트를 버린다. */
#define K_USB_RX_QUEUE_SIZE  128
#define K_USB_TX_BUFFER_SIZE 128
#define K_USB_TX_TIMEOUT_MS  100

/* SDMMC1 기본 속도 모드에서 80 MHz / (2 × 2) = 20 MHz로 동작한다. */
#define K_SD_CLOCK_DIV     2U
/* 논리 섹터 크기, AXI SRAM 버퍼의 섹터 수와 전송 1회당 타임아웃 */
#define K_SD_BLOCK_SIZE    512U
#define K_SD_BUFFER_BLOCKS 8U
#define K_SD_TIMEOUT_MS    1000U
/* SD 터미널 명령에서 사용할 8.3 형식의 파일 경로 */
#define K_SD_TEXT_PATH "0:/KCCI.TXT"
#define K_SD_TEST_PATH "0:/KTEST.BIN"

/* 명령 줄과 인자 길이는 문자열 종료 문자를 포함한다. */
#define K_CMD_LINE_SIZE   64
#define K_CMD_TOKEN_SIZE  12 /* "-2147483648"까지 수용 */
#define K_CMD_OUTPUT_SIZE 128

/* 동시에 켤 수 있는 반복 출력 개수 */
#define K_CMD_REPEAT_COUNT 4

/* 긴 로그는 자르고, 버퍼가 가득 차면 누락된 줄 수만 센다. */
#define K_LOG_BUFFER_SIZE    128
#define K_LOG_BUFFER_LINES   64
#define K_LOG_DROP_REPORT_MS 1000

/* 모터 시험 기본값과 출력 제한 */
#define K_MOTOR_DEFAULT_MS    500
#define K_MOTOR_MAX_MS        50000
#define K_MOTOR_IDLE_THROTTLE 148

/* 배터리 PT-B4200N-FX50 (14.8V 4200mAh 4S1P). 방전된 배터리는 전압으로 셀 수를 구하면 틀리므로 고정한다. */
#define K_BATTERY_CELL_COUNT   4U
#define K_BATTERY_CAPACITY_MAH 4200.0f

/* 모터 준비·정지 시간, 전송 주기와 타임아웃 */
#define K_MOTOR_READY_MS        3000U
#define K_MOTOR_STOP_MS         100U
#define K_MOTOR_FRAME_MS        2U
#define K_MOTOR_MAX_GAP_MS      50U
#define K_MOTOR_LINK_TIMEOUT_MS 400U
#define DSHOT_DMA_TIMEOUT_MS    1U
