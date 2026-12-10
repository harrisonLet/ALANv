#pragma once

#include "main.h"

#include "stm32h7xx.h"
#include "stm32h755xx.h"
#include "stm32h7xx_hal.h"
#include "stm32h7xx_hal_def.h"
#include "stm32h7xx_hal_gpio.h"
#include "stm32h7xx_hal_i2c.h"
#include "stm32h7xx_hal_uart.h"
#include "stm32h7xx_nucleo.h"

#include "FreeRTOS.h"
#include "task.h"
#include "cmsis_os2.h"

#include <stdlib.h>
#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>

#include "shared_configuration.h"

// Set in main.c before anything else runs. Warm = the watchdog or the reset button: the sensors kept power, so the
// sail encoder keeps its power-up zero and the servos skip the boot sweep. Cold = power cycle or a new flash
extern bool reset_was_warm;
extern bool reset_by_watchdog;  // IWDG1 caused the last reset (it also sets the pin flag, so a button press is warm without this)
extern bool boot_cm4_timeout;   // the CM4 did not answer the dual-core boot handshake
void fault_printLast(void);     // stm32h7xx_it.c: after a warm reset, prints the fault that caused it

#define STM32H755_CLOCK_RATE 64000000
#define SYSTEM_TICK_RATE_HZ 1000u // configTICK_RATE_HZ contains a cast, so it cannot be used in #if checks
_Static_assert(SYSTEM_TICK_RATE_HZ == configTICK_RATE_HZ, "SYSTEM_TICK_RATE_HZ must match configTICK_RATE_HZ");
#define RAD2DEG 57.29577951308232f
#define DEG2RAD 0.017453292519943295f

#define TWO_PI_F 6.28318530718f
#define PI_F 3.14159265359f

// Formats the whole line into one buffer and writes it under a mutex so tasks cannot interleave output
void debug_printf(const char *tag, const char *fmt, ...) __attribute__((format(printf, 2, 3)));
#define DEBUG_PRINTF(tag, fmt, ...) debug_printf(tag, fmt "\r\n", ##__VA_ARGS__)

#define ANG_WRAP_180(angle) ((int16_t)(((((angle) + 180) % 360 + 360) % 360) - 180))
#define ANG_WRAP_360(angle) ((uint16_t)((((angle) % 360) + 360) % 360))

#define RTOS_MIN_STACK 128

typedef enum {
    HARDWARE_INIT_SUCCESS = 0x0,
    HARDWARE_INIT_FAIL    = 0x1
} HardwareInit_e;

typedef enum {
    RTOS_INIT_SUCCESS = 0x0,
    RTOS_INIT_FAIL    = 0x1
} RtosInit_e;