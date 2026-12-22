#pragma once

#include "KCmd.h"

/* "gpio" 명령 그룹의 정보를 반환한다. KCmd.c의 GROUPS에 등록한다. */
KCmdGroup KGpioCmd_Get(void);
