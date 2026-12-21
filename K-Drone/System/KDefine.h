#pragma once

/* Version */
#define K_STM_VERSION "0.1.0"

/* System */
// DEBUG는 Debug 빌드에서만 CMake(cmake/stm32cubemx)가 정의한다.
#ifdef DEBUG
#define K_DEBUG             1
#else
#define K_DEBUG             0
#endif


#define K_MOTOR_COUNT       4

/* CLI */
#define K_CLI_UART          huart2 // PA2 TX / PA3 RX
