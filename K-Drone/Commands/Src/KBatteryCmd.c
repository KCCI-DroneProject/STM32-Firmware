#include "KCmd.h"

#include "KBattery.h"

/* 펌웨어가 값을 갱신하는 주기(100ms 평균)와 같다. */
#define K_BATT_CMD_PRINT_MS 100

static const char *KBatteryCmd_GetStateName(const KBatteryState state)
{
    static const char *const names[] = {
        [K_BATTERY_NOT_DETECTED] = "none",
        [K_BATTERY_OK] = "ok",
        [K_BATTERY_SAG] = "sag",
        [K_BATTERY_LOW] = "low",
        [K_BATTERY_CRITICAL] = "critical",
    };
    return names[state];
}

/* 대시보드(Tools/KDashboard.py)가 읽는 형식이다. 바꾸면 BATT_PATTERN도 고친다. */
static void KBatteryCmd_Print(void)
{
    KBatteryStatus status;
    KBattery_GetStatus(&status);
    KCmd_Printf("BATT,pack=%lu,cell=%lu,soc=%u,used=%lu,curr=%lu,pin=%lu,state=%s,fail=%lu\r\n",
                (unsigned long)status.packMv, (unsigned long)status.cellMv, status.percent,
                (unsigned long)status.usedMah, (unsigned long)status.currentMa, (unsigned long)status.currentPinMv,
                KBatteryCmd_GetStateName(status.state), (unsigned long)status.failCount);
}

K_COMMAND_GROUP(batt, "battery voltage, current and remaining capacity")

K_RELEASE_COMMAND(batt, stat, "", "print voltage, remaining percent, used mAh, current and state")
{
    KBatteryStatus status;
    KBattery_GetStatus(&status);
    KCmd_Printf("batt: pack=%lumV cell=%lumV soc=%u%% used=%lumAh state=%s\r\n", (unsigned long)status.packMv,
                (unsigned long)status.cellMv, status.percent, (unsigned long)status.usedMah,
                KBatteryCmd_GetStateName(status.state));
    KCmd_Printf("batt: curr=%lumA curr_pin=%lumV fail=%lu\r\n", (unsigned long)status.currentMa,
                (unsigned long)status.currentPinMv, (unsigned long)status.failCount);
    return true;
}

K_RELEASE_COMMAND(batt, stream, "", "start or stop battery values (mV, mA, mAh) every 100ms")
{
    KCmd_ToggleRepeat(KBatteryCmd_Print, K_BATT_CMD_PRINT_MS);
    return true;
}
