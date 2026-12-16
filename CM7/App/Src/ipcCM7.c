#include "ipcCM7.h"

#include "shared_configuration.h"
#include "system.h"

// Check and define Hardware Semaphore for Data Signaling
#define HSEM_DOORBELL_MASK (__HAL_HSEM_SEMID_TO_MASK(IPC_HSEM_CMD_BELL))
#define DOORBELL_IRQ_PRIORITY (6U)

static TaskHandle_t command_task = NULL;

void ipc_cm7_init(void) {
    command_task = xTaskGetCurrentTaskHandle();
    
    // Set up Interrut Callbacks for HSEM 2 (CM4's command doorbell)
    __HAL_HSEM_CLEAR_FLAG(HSEM_DOORBELL_MASK);
    HAL_HSEM_ActivateNotification(HSEM_DOORBELL_MASK);
    HAL_NVIC_SetPriority(HSEM1_IRQn, DOORBELL_IRQ_PRIORITY, 0);
    HAL_NVIC_EnableIRQ(HSEM1_IRQn);
}

/**
  * @brief  CM7's HSEM interrupt line. HAL clears and disables the notifications that fired,
  *         then calls HAL_HSEM_FreeCallback().
  * @retval None
  */
void HSEM1_IRQHandler(void) {
    HAL_HSEM_IRQHandler();
}

/**
  * @brief  Re-arm the doorbell and wake the comms task. Runs in interrupt context.
  * @param  SemMask  Mask of the semaphores that were released.
  * @retval None
  */
void HAL_HSEM_FreeCallback(uint32_t SemMask) {
    if (SemMask & HSEM_DOORBELL_MASK) {
        HAL_HSEM_ActivateNotification(HSEM_DOORBELL_MASK);

        // Try and Unblock Command Handler Task
        BaseType_t cmdTaskUnblocked = pdFALSE;
        vTaskNotifyGiveFromISR(command_task, &cmdTaskUnblocked);

        // Request context switch from RTOS if task is unblocked
        portYIELD_FROM_ISR(cmdTaskUnblocked); 
    }
}
