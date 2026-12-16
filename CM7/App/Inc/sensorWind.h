#ifndef SENSOR_WIND_H
#define SENSOR_WIND_H

#include "system.h"
#include "sharedSensor.h"

#define SENSOR_WIND_TASK "[SWIND---]"
#define SENSOR_WIND_TASK_PRIORITY osPriorityNormal

#ifdef CM7_SENSOR_WIND_DEBUG
#define SENSOR_WIND_TASK_HEAP (RTOS_MIN_STACK+128)
#define sensorWind_printf(fmt, ...) DEBUG_PRINTF(SENSOR_WIND_TASK, fmt, ##__VA_ARGS__)
#else
#define SENSOR_WIND_TASK_HEAP (RTOS_MIN_STACK+0)
#define sensorWind_printf(...) ((void)0)
#endif

#define SENSOR_WIND_FREQUENCY 5u // Hz, This is mostly limited by the UART timeout, max is about 40Hz
#define SENSOR_WIND_WINDOW 20u // num readings
#define SENSOR_WIND_STALE 1000u // ms before data is considered stale, several 5 Hz reads
_Static_assert(SENSOR_WIND_FREQUENCY > 0u && SENSOR_WIND_FREQUENCY <= 40u, "SENSOR_WIND_FREQUENCY must be 1-30Hz");
#if (SYSTEM_TICK_RATE_HZ % SENSOR_WIND_FREQUENCY) != 0u
#warning "SENSOR_WIND_FREQUENCY does not divide the tick rate, the period will be rounded down"
#endif

extern TaskHandle_t sensorWind_task;

HardwareInit_e sensorWind_hardwareInit(void);
RtosInit_e sensorWind_rtosInit(void);
void sensorWind_handler(void *argument);

bool sensorWind_getMetadata(MetadataWind_t *metadata);

#endif // SENSOR_WIND_H