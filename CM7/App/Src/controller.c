#include "main.h"
#include "projdefs.h"
#include "system.h"
#include "controller.h"
#include "shared_configuration.h"
#include "ipc.h"
#include "telemetry.h"

#include "servoShared.h"
#include "servoSail.h"
#include "servoRudder.h"
#include "arbiterRudder.h"
#include "pidHeading.h"
#include "arbiterTail.h"
#include "pidSail.h"
#include "processLSP.h"

#include "sensorBattery.h"
#include "sensorEncoder.h"
#include "sensorGPS2.h"
#include "sensorIMU.h"
#include "sensorWind.h"
#include "fusionOrientation.h"
#include "ipcCM7.h"
#include "navigationRoute.h"
#include "navigationTask.h"
#include "console.h"
#ifdef CM7_COMMANDER_ENABLE
#include "commander.h"
#endif

#include "semphr.h"

#define MAX_TASKS 100
#define CPU_MAX_TASKS 24 // app tasks + IDLE + timer service

TaskHandle_t task_live;

static TaskHandle_t all_tasks[MAX_TASKS];
static uint16_t all_stack[MAX_TASKS]; // stack size in words, for reporting usage
static int task_count;
#ifdef CM7_LIVE_DEBUG_STACK
volatile uint16_t stackHWM[MAX_TASKS];
#endif

HardwareInit_e live_hardwareInit();
RtosInit_e live_rtosInit();
void live_handler(void *argument);

/////////////////////////////////////////////////////////////////////////////////////////
// Init Functions
/////////////////////////////////////////////////////////////////////////////////////////

// The boat still starts: the failed sensor's data reads invalid in telemetry, and the tasks that use it hold off
static void init_check(HardwareInit_e result, const char *name)
{
    if (result != HARDWARE_INIT_SUCCESS) { cm7_printf("ERROR: %s hardware init failed", name); }
}

void hardware_init(void) {
    if (boot_cm4_timeout) { cm7_printf("ERROR: CM4 did not answer the boot handshake, expect no radio"); }
    cm7_printf("Reset: %s", !reset_was_warm ? "cold" : reset_by_watchdog ? "warm, watchdog" : "warm, reset button");
    fault_printLast();
    #ifdef CM7_LIVE_ENABLE
    cm7_printf("live_hardwareInit");
    live_hardwareInit();
    #endif
    #ifdef CM7_TELEMETRY_ENABLE
    cm7_printf("telemetry_hardwareInit");
    telemetry_hardwareInit();
    #endif

    #ifdef CM7_SENSOR_BATTERY_ENABLE
    cm7_printf("sensorBattery_hardwareInit");
    init_check(sensorBattery_hardwareInit(), "battery");
    #endif
    #ifdef CM7_SENSOR_ENCODER_ENABLE
    cm7_printf("sensorEncoder_hardwareInit");
    init_check(sensorEncoder_hardwareInit(), "encoder");
    #endif
    #ifdef CM7_SENSOR_GPS_ENABLE
    cm7_printf("sensorGPS2_hardwareInit");
    init_check(sensorGPS2_hardwareInit(), "GPS");
    #endif
    #ifdef CM7_SENSOR_IMU_ENABLE
    cm7_printf("sensorIMU_hardwareInit");
    init_check(sensorIMU_hardwareInit(), "IMU");
    #endif
    #ifdef CM7_SENSOR_WIND_ENABLE
    cm7_printf("sensorWind_hardwareInit");
    init_check(sensorWind_hardwareInit(), "wind");
    #endif
    #if defined(CM7_FUSION_ORIENTATION_ENABLE) && defined(CM7_SENSOR_IMU_ENABLE) && defined(CM7_SENSOR_GPS_ENABLE)
    cm7_printf("fusionOrientation_hardwareInit");
    fusionOrientation_hardwareInit();
    #endif



    #if defined(CM7_SERVO_SAIL_ENABLE) || defined(CM7_SERVO_RUDDER_ENABLE)
    servoShared_hardwareInit();
    #endif

    #ifdef CM7_SERVO_SAIL_ENABLE
    servoSail_hardwareInit();
    #endif
    
    #ifdef CM7_SERVO_RUDDER_ENABLE
    servoRudder_hardwareInit();
    #endif

    #if defined(CM7_ARBITER_RUDDER_ENABLE) && defined(CM7_SERVO_RUDDER_ENABLE)
    arbiterRudder_hardwareInit();
    #endif

    #if defined(CM7_PID_HEADING_ENABLE) && defined(CM7_ARBITER_RUDDER_ENABLE)
    pidHeading_hardwareInit();
    #endif

    #if defined(CM7_ARBITER_TAIL_ENABLE) && defined(CM7_SERVO_SAIL_ENABLE)
    arbiterTail_hardwareInit();
    #endif

    #if defined(CM7_PID_SAIL_ENABLE) && defined(CM7_ARBITER_TAIL_ENABLE)
    pidSail_hardwareInit();
    #endif

    #if defined(CM7_PROCESS_LSP_ENABLE) && defined(CM7_PID_SAIL_ENABLE)
    processLSP_hardwareInit();
    #endif

    #ifdef CM7_CONSOLE_ENABLE
    console_hardwareInit();
    #endif

    #ifdef IPC_ENABLE
    cm7_printf("ipc_init");
    ipc_init(); // Common Shared Memory (SRAM4) init
    #endif
}

/**
  * @brief  Initialize the Real-Time Operating System and all of its components.
  * @retval None
  */
static int32_t totalStack; // words, for the allocation report

// Creates a task and records it for the stack/heap monitor; halts if creation fails.
static void create_task(TaskFunction_t fn, const char *name, uint16_t stackWords, UBaseType_t priority, TaskHandle_t *handle)
{
    cm7_printf("create_task %s", name);
    if (task_count >= MAX_TASKS) { Error_Handler(); }
    if (xTaskCreate(fn, name, stackWords, NULL, priority, handle) != pdPASS) { Error_Handler(); }
    totalStack += stackWords;
    all_tasks[task_count] = *handle;
    all_stack[task_count] = stackWords;
    task_count++;
}

void rtos_init()
{
    // Route mutex, before any task that might commit or copy a route
    if (!navigationRoute_init()) { Error_Handler(); }

    #ifdef CM7_LIVE_ENABLE
    cm7_printf("live_rtosInit");
    if (live_rtosInit() != RTOS_INIT_SUCCESS) { Error_Handler(); }
    create_task(live_handler, LIVE_TASK, LIVE_TASK_HEAP, LIVE_TASK_PRIORITY, &task_live);
    #endif
    #ifdef CM7_TELEMETRY_ENABLE
    cm7_printf("telemetry_rtosInit");
    if (telemetry_rtosInit() != RTOS_INIT_SUCCESS) { Error_Handler(); }
    create_task(telemetry_handler, TELEMETRY_TASK, TELEMETRY_TASK_HEAP, TELEMETRY_TASK_PRIORITY, &telemetry_task);
    #endif

    #ifdef CM7_SENSOR_BATTERY_ENABLE
    cm7_printf("sensorBattery_rtosInit");
    if (sensorBattery_rtosInit() != RTOS_INIT_SUCCESS) { Error_Handler(); }
    create_task(sensorBattery_handler, SENSOR_BATTERY_TASK, SENSOR_BATTERY_TASK_HEAP, SENSOR_BATTERY_TASK_PRIORITY, &sensorBattery_task);
    #endif
    #ifdef CM7_SENSOR_ENCODER_ENABLE
    cm7_printf("sensorEncoder_rtosInit");
    if (sensorEncoder_rtosInit() != RTOS_INIT_SUCCESS) { Error_Handler(); }
    create_task(sensorEncoder_handler, SENSOR_ENCODER_TASK, SENSOR_ENCODER_TASK_HEAP, SENSOR_ENCODER_TASK_PRIORITY, &sensorEncoder_task);
    #endif
    #ifdef CM7_SENSOR_GPS_ENABLE
    cm7_printf("sensorGPS_rtosInit");
    if (sensorGPS2_rtosInit() != RTOS_INIT_SUCCESS) { Error_Handler(); }
    create_task(sensorGPS2_handler, SENSOR_GPS2_TASK, SENSOR_GPS2_TASK_HEAP, SENSOR_GPS2_TASK_PRIORITY, &sensorGPS2_task);
    #endif
    #ifdef CM7_SENSOR_IMU_ENABLE
    cm7_printf("sensorIMU_rtosInit");
    if (sensorIMU_rtosInit() != RTOS_INIT_SUCCESS) { Error_Handler(); }
    create_task(sensorIMU_handler, SENSOR_IMU_TASK, SENSOR_IMU_TASK_HEAP, SENSOR_IMU_TASK_PRIORITY, &sensorIMU_task);
    #endif
    #ifdef CM7_SENSOR_WIND_ENABLE
    cm7_printf("sensorWind_rtosInit");
    if (sensorWind_rtosInit() != RTOS_INIT_SUCCESS) { Error_Handler(); }
    create_task(sensorWind_handler, SENSOR_WIND_TASK, SENSOR_WIND_TASK_HEAP, SENSOR_WIND_TASK_PRIORITY, &sensorWind_task);
    #endif
    #if defined(CM7_FUSION_ORIENTATION_ENABLE) && defined(CM7_SENSOR_IMU_ENABLE) && defined(CM7_SENSOR_GPS_ENABLE)
    cm7_printf("fusionOrientation_rtosInit");
    if (fusionOrientation_rtosInit() != RTOS_INIT_SUCCESS) { Error_Handler(); }
    create_task(fusionOrientation_handler, FUSION_ORIENTATION_TASK, FUSION_ORIENTATION_TASK_HEAP, FUSION_ORIENTATION_TASK_PRIORITY, &fusionOrientation_task);
    #endif

    #if defined(CM7_ARBITER_RUDDER_ENABLE) && defined(CM7_SERVO_RUDDER_ENABLE)
    cm7_printf("arbiterRudder_rtosInit");
    if (arbiterRudder_rtosInit() != RTOS_INIT_SUCCESS) { Error_Handler(); }
    create_task(arbiterRudder_handler, ARBITER_RUDDER_TASK, ARBITER_RUDDER_TASK_HEAP, ARBITER_RUDDER_TASK_PRIORITY, &arbiterRudder_task);
    #endif

    #if defined(CM7_PID_HEADING_ENABLE) && defined(CM7_ARBITER_RUDDER_ENABLE)
    cm7_printf("pidHeading_rtosInit");
    if (pidHeading_rtosInit() != RTOS_INIT_SUCCESS) { Error_Handler(); }
    create_task(pidHeading_handler, PID_HEADING_TASK, PID_HEADING_TASK_HEAP, PID_HEADING_TASK_PRIORITY, &pidHeading_task);
    #endif

    #if defined(CM7_ARBITER_TAIL_ENABLE) && defined(CM7_SERVO_SAIL_ENABLE)
    cm7_printf("arbiterTail_rtosInit");
    if (arbiterTail_rtosInit() != RTOS_INIT_SUCCESS) { Error_Handler(); }
    create_task(arbiterTail_handler, ARBITER_TAIL_TASK, ARBITER_TAIL_TASK_HEAP, ARBITER_TAIL_TASK_PRIORITY, &arbiterTail_task);
    #endif

    #if defined(CM7_PID_SAIL_ENABLE) && defined(CM7_ARBITER_TAIL_ENABLE)
    cm7_printf("pidSail_rtosInit");
    if (pidSail_rtosInit() != RTOS_INIT_SUCCESS) { Error_Handler(); }
    create_task(pidSail_handler, PID_SAIL_TASK, PID_SAIL_TASK_HEAP, PID_SAIL_TASK_PRIORITY, &pidSail_task);
    #endif

    #if defined(CM7_PROCESS_LSP_ENABLE) && defined(CM7_PID_SAIL_ENABLE)
    cm7_printf("processLSP_rtosInit");
    if (processLSP_rtosInit() != RTOS_INIT_SUCCESS) { Error_Handler(); }
    create_task(processLSP_handler, PROCESS_LSP_TASK, PROCESS_LSP_TASK_HEAP, PROCESS_LSP_TASK_PRIORITY, &processLSP_task);
    #endif

    #if defined(CM7_NAVIGATION_ENABLE) && defined(CM7_PID_HEADING_ENABLE)
    cm7_printf("navigationTask_rtosInit");
    if (navigationTask_rtosInit() != RTOS_INIT_SUCCESS) { Error_Handler(); }
    create_task(navigationTask_handler, NAVIGATION_TASK, NAVIGATION_TASK_HEAP, NAVIGATION_TASK_PRIORITY, &navigationTask_task);
    #endif

    #if defined(CM7_COMMANDER_ENABLE) && defined(IPC_ENABLE)
    cm7_printf("commander_rtos_init");
    if (commander_rtos_init() != RTOS_INIT_SUCCESS) { Error_Handler(); }
    create_task(commander_handler, COMMANDER_TASK, CM7_COMMANDER_HEAP, COMMANDER_TASK_PRIORITY, &commander_task);
    #endif

    #ifdef CM7_CONSOLE_ENABLE
    create_task(console_handler, CONSOLE_TASK, CONSOLE_TASK_HEAP, CONSOLE_TASK_PRIORITY, &task_console);
    #endif

    #ifdef CM7_DEBUG
    cm7_printf("Total stack allocated: %u B / %u B\r\n", (unsigned)(totalStack * 4), (unsigned)configTOTAL_HEAP_SIZE);
    #endif
}

/////////////////////////////////////////////////////////////////////////////////////////
// Live Functions
/////////////////////////////////////////////////////////////////////////////////////////

HardwareInit_e live_hardwareInit()
{
    live_printf("live_hardwareInit start");

    live_printf("    - init GPIO pins");
    __HAL_RCC_GPIOB_CLK_ENABLE();
    GPIO_InitTypeDef GPIO_InitStruct = {0};
    GPIO_InitStruct.Pin = GPIO_PIN_0;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

    live_printf("live_hardwareInit complete");
    return HARDWARE_INIT_SUCCESS;
}

RtosInit_e live_rtosInit()
{
    live_printf("live_rtosInit start");
    live_printf("live_rtosInit complete");
    return RTOS_INIT_SUCCESS;
}

void live_handler(void *argument)
{
    live_printf("live_handler start");
    #ifdef CM7_LIVE_DEBUG_CPU
    static TaskStatus_t status[CPU_MAX_TASKS];
    static TaskHandle_t prevHandle[CPU_MAX_TASKS];
    static uint32_t prevRun[CPU_MAX_TASKS];
    static uint32_t prevTotal;
    UBaseType_t prevCount = 0;
    #endif
    for(;;)
    {
        #ifdef CM7_LIVE_DEBUG_CPU
        {
            uint32_t total;
            UBaseType_t n = uxTaskGetSystemState(status, CPU_MAX_TASKS, &total);
            uint32_t dTotal = total - prevTotal; // unsigned, so counter wrap is handled
            if (n > 0 && dTotal > 0 && prevCount > 0) {
                for (UBaseType_t i = 0; i < n; i++) {
                    uint32_t dRun = status[i].ulRunTimeCounter;
                    for (UBaseType_t j = 0; j < prevCount; j++) {
                        if (prevHandle[j] == status[i].xHandle) { dRun -= prevRun[j]; break; }
                    }
                    // hundredths of a percent, 64-bit so the multiply can't overflow
                    unsigned pm = (unsigned)(((uint64_t)dRun * 10000u) / dTotal);
                    if (strcmp(status[i].pcTaskName, "IDLE") == 0) {
                        liveCpu_printf("idle %u.%02u%% (busy %u.%02u%%)", pm / 100, pm % 100,
                                       (10000u - pm) / 100, (10000u - pm) % 100);
                    } else {
                        liveCpu_printf("%s: %u.%02u%%", status[i].pcTaskName, pm / 100, pm % 100);
                    }
                }
            }
            prevCount = (n < CPU_MAX_TASKS) ? n : CPU_MAX_TASKS;
            for (UBaseType_t i = 0; i < prevCount; i++) {
                prevHandle[i] = status[i].xHandle;
                prevRun[i] = status[i].ulRunTimeCounter;
            }
            prevTotal = total;
        }
        #endif

        #ifdef CM7_LIVE_DEBUG_STACK
        for (int i = 0; i < task_count; i++) {
            stackHWM[i] = (uint16_t)uxTaskGetStackHighWaterMark(all_tasks[i]);
            // Current depth: stack end minus the saved stack pointer. pxTopOfStack is the first member of the TCB,
            // and is only updated at a context switch, so for other tasks it is their depth when last switched out.
            TaskStatus_t info;
            vTaskGetInfo(all_tasks[i], &info, pdFALSE, eRunning);
            StackType_t *end = info.pxStackBase + all_stack[i];
            StackType_t *top = (all_tasks[i] == xTaskGetCurrentTaskHandle())
                             ? (StackType_t *)__get_PSP()
                             : *(StackType_t **)all_tasks[i];
            liveStack_printf("%s: now %u, peak %u / %u words", pcTaskGetName(all_tasks[i]),
                        (unsigned)(end - top), (unsigned)(all_stack[i] - stackHWM[i]), (unsigned)all_stack[i]);
        }
        liveStack_printf("total Free: %u B", (unsigned)xPortGetMinimumEverFreeHeapSize());
        #endif

        HAL_GPIO_TogglePin(GPIOB, GPIO_PIN_0);
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}

/////////////////////////////////////////////////////////////////////////////////////////
// FreeRTOS Fault Hooks
/////////////////////////////////////////////////////////////////////////////////////////

// Runs whenever no task is ready. If a fault stops the scheduler, or a task hogs the CPU for 2 s, the watchdog
// started in main.c resets the board
void vApplicationIdleHook(void)
{
    IWDG1->KR = 0xAAAA;
}

// Both trap into the fault handler, which records this hook's address and the current task (for a stack overflow,
// the task that overflowed) for the boot print, then the watchdog resets the board. No __BKPT: with the debug-enable
// bit left set after a flash, it halts the core for good and the halted core freezes the watchdog
void vApplicationStackOverflowHook(TaskHandle_t xTask, char *pcTaskName)
{
    (void)xTask;
    (void)pcTaskName;
    __builtin_trap();
}

void vApplicationMallocFailedHook(void)
{
    __builtin_trap();
}
