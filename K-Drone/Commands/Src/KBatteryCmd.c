#include "KCmd.h"

#include "KBattery.h"

K_COMMAND_GROUP(batt, "battery voltage, current and remaining capacity")

K_RELEASE_COMMAND(batt, stat, "", "print voltage, remaining percent, used mAh, current and state")
{
    static const char *const names[] = {
        [K_BATTERY_NOT_DETECTED] = "none",
        [K_BATTERY_OK] = "ok",
        [K_BATTERY_SAG] = "sag",
        [K_BATTERY_LOW] = "low",
        [K_BATTERY_CRITICAL] = "critical",
    };
    KBatteryStatus status;
    KBattery_GetStatus(&status);
    KCmd_Printf("batt: pack=%lumV cell=%lumV soc=%u%% used=%lumAh state=%s\r\n", (unsigned long)status.packMv,
                (unsigned long)status.cellMv, status.percent, (unsigned long)status.usedMah, names[status.state]);
    KCmd_Printf("batt: curr=%lumA curr_pin=%lumV fail=%lu\r\n", (unsigned long)status.currentMa,
                (unsigned long)status.currentPinMv, (unsigned long)status.failCount);
    return true;
}
