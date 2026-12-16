/*
 * ipcCM7.h - CM7 side of the IPC (shared layout and status codes in ipc.h)
 *
 * Rules:
 *   - Call every function here from ONE task only (the comms task).
 *     HAL_HSEM_FastTake succeeds if this core already holds the HSEM, so it
 *     cannot keep two CM7 tasks apart.
 *   - ipc_init() (ipc.h) runs in hardware_init(). ipc_cm7_init() runs later,
 *     inside the comms task.
 *   - This module defines HSEM1_IRQHandler and HAL_HSEM_FreeCallback. Do not
 *     define HAL_HSEM_FreeCallback anywhere else in the CM7 image; extend this one.
 *   - Errors are printed with the IPC_TASK tag.
 */

#ifndef IPC_CM7_H
#define IPC_CM7_H

#include <stdbool.h>
#include "ipc.h"

#define IPC_TASK "[IPC]"

#ifdef IPC_DEBUG
#define ipc_printf(fmt, ...) DEBUG_PRINTF(IPC_TASK, fmt, ##__VA_ARGS__)
#else
#define ipc_printf(...) ((void)0)
#endif

/**
  * @brief  Arm the HSEM 2 doorbell interrupt and record the calling task as the one to wake.
  * @retval None
  * @note   Call once from the comms task before it first waits.
  *         Not from hardware_init(): no task exists yet.
  */
void ipc_cm7_init(void);

#endif
