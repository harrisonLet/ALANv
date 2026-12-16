/*
 * ipcCM4.h - CM4 side of the IPC (shared layout and status codes in ipc.h)
 *
 * Rules:
 *   - Call ipc_cm4_attach() first, after HAL_Init(). Only use the other
 *     functions if it returned OK.
 *   - Call push/read from the main loop only, never from an interrupt handler.
 *   - printf does not reach the UART while both cores run, so report
 *     failures through the LoRa telemetry flags or the debugger.
 */

#ifndef IPC_CM4_H
#define IPC_CM4_H

#include <stdbool.h>
#include "ipc.h"

/**
  * @brief  Wait for the CM7's ipc_init() to finish and check both cores share the same layout.
  * @param  timeout_ms  How long to wait, in milliseconds (uses HAL_GetTick).
  * @retval IPC_STATUS_OK                Shared memory ready.
  * @retval IPC_STATUS_TIMEOUT           CM7 never initialized, or ipc_shared is not at 0x38000000 in both images.
  * @retval IPC_STATUS_VERSION_MISMATCH  Cores built from different ipc.h, reflash both.
  */
ipc_status_t ipc_cm4_attach(uint32_t timeout_ms);

#endif
