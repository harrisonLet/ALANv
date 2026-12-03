#ifndef SENSOR_IMU_H
#define SENSOR_IMU_H

#include "system.h"
#include "sharedSensor.h"

#define SENSOR_IMU_TASK "[SIMU----]"
#define SENSOR_IMU_TASK_PRIORITY osPriorityNormal

#ifdef CM7_SENSOR_IMU_DEBUG
#define SENSOR_IMU_TASK_HEAP (RTOS_MIN_STACK+512)
#define sensorIMU_printf(fmt, ...) DEBUG_PRINTF(SENSOR_IMU_TASK, fmt, ##__VA_ARGS__)
#else
#define SENSOR_IMU_TASK_HEAP (RTOS_MIN_STACK+64)
#define sensorIMU_printf(...) ((void)0)
#endif

#define SENSOR_IMU_FREQUENCY 50U // Hz, this value is maxed at 100Hz because of limitations in the BNO055 chip (see data sheet pg 33)
#define SENSOR_IMU_WINDOW 10u // num readings
#define SENSOR_IMU_STALE 200u // ms before data is considered stale
_Static_assert(SENSOR_IMU_FREQUENCY > 0u && SENSOR_IMU_FREQUENCY <= 100u, "SENSOR_IMU_FREQUENCY must be 1-100Hz");
#if (SYSTEM_TICK_RATE_HZ % SENSOR_IMU_FREQUENCY) != 0u
#warning "SENSOR_IMU_FREQUENCY does not divide the tick rate, the period will be rounded down"
#endif

extern TaskHandle_t sensorIMU_task;

typedef enum { // The calibration status register is actually split into 4 fields
    BNO055_CALIB_NONE        = 0x00, // 0b00000000
    BNO055_CALIB_MAG_SUCCESS = 0x03, // 0b00000011
    BNO055_CALIB_ACC_SUCCESS = 0x0C, // 0b00001100
    BNO055_CALIB_GYR_SUCCESS = 0x30, // 0b00110000
    BNO055_CALIB_SYS_SUCCESS = 0xC0, // 0b11000000
    BNO055_CALIB_SUCCESS     = 0xFF  // 0b11111111
} BNO055CalibState_e;
typedef enum { // The self-test result register is split into 4 fields
    BNO055_ST_RESULT_ACC_SUCCESS = 0x01, // 0b00000001
    BNO055_ST_RESULT_MAG_SUCCESS = 0x02, // 0b00000010
    BNO055_ST_RESULT_GYR_SUCCESS = 0x04, // 0b00000100
    BNO055_ST_RESULT_SYS_SUCCESS = 0x08, // 0b00001000
    BNO055_ST_RESULT_FUL_SUCCESS = 0x0F  // 0b00001111
} BNO055STResult_e;

HardwareInit_e sensorIMU_hardwareInit(void);
RtosInit_e sensorIMU_rtosInit(void);
void sensorIMU_handler(void *argument);

bool sensorIMU_getMetadata(MetadataIMU_t *metadata);

#endif // SENSOR_IMU_H