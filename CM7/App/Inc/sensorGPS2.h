#ifndef SENSOR_GPS2_H
#define SENSOR_GPS2_H

#include "system.h"
#include "sharedSensor.h"

#define SENSOR_GPS2_TASK "[SGPS----]"
#define SENSOR_GPS2_TASK_PRIORITY osPriorityLow

#ifdef CM7_SENSOR_GPS_DEBUG
#define SENSOR_GPS2_TASK_HEAP (RTOS_MIN_STACK+512)
#define sensorGPS2_printf(fmt, ...) DEBUG_PRINTF(SENSOR_GPS2_TASK, fmt, ##__VA_ARGS__)
#else
#define SENSOR_GPS2_TASK_HEAP (RTOS_MIN_STACK+512)
#define sensorGPS2_printf(...) ((void)0)
#endif

#define SENSOR_GPS2_FREQUENCY 10u // Hz, we don't actually use or set this value, the GPS module itself naturally functions at about 10Hz
#define SENSOR_GPS2_WINDOW 3u // num readings
#define SENSOR_GPS2_STALE 5000u // ms before data is considered stale

extern TaskHandle_t sensorGPS2_task;

HardwareInit_e sensorGPS2_hardwareInit(void);
RtosInit_e sensorGPS2_rtosInit(void);
void sensorGPS2_handler(void *argument);

bool sensorGPS2_getMetadata(MetadataGPS2_t *metadata);

#endif