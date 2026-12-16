#include "processLSP.h"
#include "pidSail.h"
#include "telemetry.h"
#include "sensorWind.h"
#include "arbiterTail.h"

#include <stdlib.h>

TaskHandle_t processLSP_task;

static int16_t aoa_zone(int16_t wind_abs);
static int16_t sail_target(int16_t wind, bool ease);
static bool bearing_away(int16_t wind, bool easing);

HardwareInit_e processLSP_hardwareInit(void)
{
    processLSP_printf("processLSP_hardwareInit start");
    processLSP_printf("processLSP_hardwareInit complete");
    return HARDWARE_INIT_SUCCESS;
}

RtosInit_e processLSP_rtosInit(void)
{
    processLSP_printf("processLSP_rtosInit start");
    processLSP_printf("processLSP_rtosInit complete");
    return RTOS_INIT_SUCCESS;
}

// the handler picks the main sail angle based on the wind direction and the sailing zone
void processLSP_handler(void *argument){
    processLSP_printf("processLSP_handler start");
    TickType_t lastWakeup = xTaskGetTickCount();
    bool have_target = false;
    int16_t last_target = 0;
    uint32_t loop_count = 0;
    uint32_t seen_mode_changes = arbiterTail_getModeChanges();

    // loop that runs at 2 Hz, reads the wind and picks a main sail angle
    for (;;){
        if (!xTaskDelayUntil(&lastWakeup, configTICK_RATE_HZ / PROCESS_LSP_FREQUENCY))
        {
            continue;
        }
        // Another mode might have changed target before switching back, LSP needs to reset PIDs target 
        uint32_t mode_changes = arbiterTail_getModeChanges();
        if (mode_changes != seen_mode_changes) {
            seen_mode_changes = mode_changes;
            have_target = false;
        }

        // Only plan the sail in AUTO; in SEMI the ground station sets the target
        if (arbiterTail_getMode() != ARBITER_MODE_AUTO) {
            have_target = false;
            continue;
        }

        // No wind reading, or none since the vane stopped reading: leave pidSail on its last target
        TelemetryWind_t wind;
        if (telemetry_getWind(&wind) != TELEMETRY_OK || (HAL_GetTick() - wind.timestamp) > SENSOR_WIND_STALE)
        {
            continue;
        }

        static bool easing = false;
        easing = bearing_away(wind.ang_wind, easing);
        int16_t target = sail_target(wind.ang_wind, easing);

        // Only send a new target when it moved more than the deadband, or when switching back to auto_mode
        if (!have_target || abs(ANG_WRAP_180(target - last_target)) > PROCESS_LSP_DEADBAND) {
            pidSail_setTarget(target);
            last_target = target;
            have_target = true;
        }

        // print everything once a second
        if (++loop_count % PROCESS_LSP_FREQUENCY == 0) {
            processLSP_printf("wind %d sail target %d", wind.ang_wind, last_target);
        }
    }
}

// AoA for how far the wind isoff the bow and 
static int16_t aoa_zone(int16_t off_bow)
{
    if (off_bow < SAILZONE_CLOSEHAULED_MIN) { return PROCESS_LSP_AOA_IRONS; }
    if (off_bow < SAILZONE_CLOSEREACH__MIN) { return PROCESS_LSP_AOA_CLOSEHAULED; }
    if (off_bow < SAILZONE_BEAMREACH___MIN) { return PROCESS_LSP_AOA_CLOSEREACH; }
    if (off_bow < SAILZONE_BROADREACH__MIN) { return PROCESS_LSP_AOA_BEAMREACH; }
    if (off_bow < SAILZONE_TRAININGRUN_MIN) { return PROCESS_LSP_AOA_BROADREACH; }
    if (off_bow < SAILZONE_RUNNING_____MIN) { return PROCESS_LSP_AOA_TRAININGRUN; }
    return PROCESS_LSP_AOA_RUNNING;
}

// Point the sail at the wind, then move it back toward the bow by the zone's AoA
static int16_t sail_target(int16_t wind, bool ease)
{
    int16_t aoa = ease ? 0 : aoa_zone(abs(wind));
    if (wind >= 0) { return ANG_WRAP_180(wind - aoa); } // smaller angle is closer to the bow
    return ANG_WRAP_180(wind + aoa);                    // wind from port so the AoA moves the sail to the bow
}

 // True while the rudder is turning the bow away from the wind hard enough that the sail should be eased
static bool bearing_away(int16_t wind, bool easing)
{
    TelemetryRudder_t rudder;
    if (telemetry_getRudder(&rudder) != TELEMETRY_OK) { return false; }
    if (abs(wind) >= PROCESS_LSP_BEARAWAY_MAX_WIND)   { return false; }

    // away from the wind = rudder turn has the opposite sign to the wind side
    int16_t away = (wind >= 0) ? -rudder.ang_turn : rudder.ang_turn;
    int16_t threshold = easing ? PROCESS_LSP_BEARAWAY_OFF : PROCESS_LSP_BEARAWAY_ON;
    return away > threshold;
}