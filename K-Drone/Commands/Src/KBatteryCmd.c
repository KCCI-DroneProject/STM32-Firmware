#include "KCmd.h"

#include "KBattery.h"

K_COMMAND_GROUP(batt, "battery voltage")

K_RELEASE_COMMAND(batt, stat, "", "print pack and cell voltage, current sensor pin voltage, state")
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
    KCmd_Printf("batt: pack=%lumV cell=%lumV curr_pin=%lumV state=%s fail=%lu\r\n", (unsigned long)status.packMv,
                (unsigned long)status.cellMv, (unsigned long)status.currentPinMv, names[status.state],
                (unsigned long)status.failCount);
    return true;
}
