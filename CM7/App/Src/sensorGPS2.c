/////////////////////////////////////////////////////////////////////////////////////////
//
/////////////////////////////////////////////////////////////////////////////////////////

#include "sensorGPS.h"
#include "fusionOrientation.h"

#include "main.h"
#include "projdefs.h"
#include "queue.h"
#include "sharedSensor.h"

#include <ctype.h>
#include <errno.h>

/////////////////////////////////////////////////////////////////////////////////////////

#define SENSOR_GPS_DMA_BUFFER_SIZE 256u
#define SENSOR_GPS_IRQ_PRIORITY 6u // must be >= configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY
#define SENSOR_GPS_BAUD_BOOT 9600u
#define SENSOR_GPS_BAUD 115200u

#define UBX_MAX_PAYLOAD 128u

static const uint8_t ubx_cfg_payload[] = {
    0x00,             // version
    0x01,             // layers: RAM only
    0x00, 0x00,       // reserved
    0x07,0x00,0x91,0x20, 0x01,                 // CFG-MSGOUT-UBX_NAV_PVT_UART1 (0x20910007) = 1
    0x02,0x00,0x74,0x10, 0x00,                 // CFG-UART1OUTPROT-NMEA (0x10740002) = 0
    0x01,0x00,0x21,0x30, 0x64,0x00,            // CFG-RATE-MEAS (0x30210001) = 100 ms (10 Hz)
    0x01,0x00,0x52,0x40, 0x00,0xC2,0x01,0x00   // CFG-UART1-BAUDRATE (0x40520001) = 115200
};

typedef enum { 
    UBX_SYNC1, 
    UBX_SYNC2, 
    UBX_CLASS, 
    UBX_ID, 
    UBX_LEN1, 
    UBX_LEN2, 
    UBX_PAYLOAD, 
    UBX_CK_A, 
    UBX_CK_B 
} UbxState_e;


/////////////////////////////////////////////////////////////////////////////////////////

TaskHandle_t sensorGPS2_task;

/////////////////////////////////////////////////////////////////////////////////////////

static UART_HandleTypeDef uart_handler;
static DMA_HandleTypeDef uart_dma_handler;

// Circular DMA target. Must live in AXI SRAM since DMA1 cannot access DTCM.
// If the D-cache is ever enabled, this region must be made non-cacheable (MPU)
// or invalidated before reading.
static uint8_t uart_dma_buf[SENSOR_GPS_DMA_BUFFER_SIZE] __attribute__((section(".axi_sram"), aligned(32)));
static volatile uint16_t uart_dma_head = 0; // next write position, updated in ISR
static uint16_t uart_dma_tail = 0;          // next read position, owned by the consumer task
static volatile uint32_t uart_dma_error = 0; // HAL error code set by the ISR, non-zero means reception must be restarted

static UbxState_e ubx_state = UBX_SYNC1;
static uint8_t  ubx_cls = 0;
static uint8_t  ubx_id = 0;
static uint16_t ubx_len = 0;
static uint16_t ubx_idx = 0;
static uint8_t  ubx_payload[UBX_MAX_PAYLOAD + 8] = {0};
static uint8_t  ubx_ck_a = 0;
static uint8_t  ubx_ck_b = 0;

static QueueHandle_t metadata_queue;

static uint8_t metadata_sequence = 0;

static HardwareInit_e hardwareInit_clocks(void);
static HardwareInit_e hardwareInit_gpio(void);
static HardwareInit_e hardwareInit_initUart(uint32_t baud);
static HardwareInit_e hardwareInit_dma(void);
static HardwareInit_e hardwareInit_nvic(void);
static HardwareInit_e hardwareInit_gps(void);
static HardwareInit_e hardwareInit_deinitUart(void);

static RtosInit_e rtosInit_metadata(void);

static void ubxFeed(uint8_t);
static void ubxDispatch(uint8_t cls, uint8_t id, const uint8_t *p, uint16_t len);
static void ubxDispatch_navPVT(const uint8_t *p, uint16_t len);

static HAL_StatusTypeDef uartDMAHandler_start(void);

static inline void ubxCkAdd(uint8_t c) {
    ubx_ck_a += c;
    ubx_ck_b += ubx_ck_a;
}
static HAL_StatusTypeDef ubxSend(uint8_t cls, uint8_t id, const uint8_t *payload, uint16_t len) {
    if (len > UBX_MAX_PAYLOAD) { return HAL_ERROR; }
    
    uint8_t frame[6 + UBX_MAX_PAYLOAD + 2];
    frame[0] = 0xB5; frame[1] = 0x62;
    frame[2] = cls;  frame[3] = id;
    frame[4] = len & 0xFF; frame[5] = len >> 8;
    memcpy(&frame[6], payload, len);

    ubx_ck_a = 0; ubx_ck_b = 0;
    for (uint16_t i = 2; i < 6 + len; i++) { ubxCkAdd(frame[i]); }
    frame[6 + len]     = ubx_ck_a; 
    frame[6 + len + 1] = ubx_ck_b;

    return HAL_UART_Transmit(&uart_handler, frame, 8 + len, 100); // blocks until sent
}

 __attribute__((unused)) static uint8_t  rdU8(const uint8_t p[1])  { return p[0]; }
 __attribute__((unused)) static int8_t   rdI8(const uint8_t p[1])  { return p[0]; }
 __attribute__((unused)) static uint16_t rdU16(const uint8_t p[2]) { return (uint16_t)p[0] | ((uint16_t)p[1] << 8); }
 __attribute__((unused)) static int16_t  rdI16(const uint8_t p[2]) { return (int16_t)rdU16(p); }
 __attribute__((unused)) static uint32_t rdU32(const uint8_t p[4]) { return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24); }
 __attribute__((unused)) static int32_t  rdI32(const uint8_t p[4]) { return (int32_t)rdU32(p); }

/////////////////////////////////////////////////////////////////////////////////////////

HardwareInit_e sensorGPS2_hardwareInit(void) {
    sensorGPS_printf("sensorGPS_hardwareInit start");
    HardwareInit_e ret = HARDWARE_INIT_SUCCESS;

    ret += hardwareInit_clocks();
    ret += hardwareInit_gpio();
    ret += hardwareInit_initUart(SENSOR_GPS_BAUD_BOOT);
    
    for (uint8_t i = 0; i < 5; i++) { HAL_Delay(1000); sensorGPS_printf("  ."); }
    hardwareInit_gps(); // It is possible that the gps module is already at 115200 baud so this is just a best effort, the second gps init is the one that really matters
    ret += hardwareInit_deinitUart();
    ret += hardwareInit_initUart(SENSOR_GPS_BAUD);
    ret += hardwareInit_gps();
    
    ret += hardwareInit_dma();
    ret += hardwareInit_nvic();

    sensorGPS_printf("sensorGPS_hardwareInit complete");
    return ret;
}
static HardwareInit_e hardwareInit_clocks(void) {
    sensorGPS_printf("  - init hardware clocks");
    __HAL_RCC_GPIOF_CLK_ENABLE();
    __HAL_RCC_UART7_CLK_ENABLE();
    __HAL_RCC_DMA1_CLK_ENABLE();
    return HARDWARE_INIT_SUCCESS;
}
static HardwareInit_e hardwareInit_gpio(void) {
    sensorGPS_printf("  - init hardware GPIO pins");
    GPIO_InitTypeDef GPIO_InitStruct = {0};
    GPIO_InitStruct.Pin       = GPIO_PIN_6 | GPIO_PIN_7;
    GPIO_InitStruct.Mode      = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull      = GPIO_PULLUP;
    GPIO_InitStruct.Speed     = GPIO_SPEED_FREQ_LOW;
    GPIO_InitStruct.Alternate = GPIO_AF7_UART7;
    HAL_GPIO_Init(GPIOF, &GPIO_InitStruct);
    return HARDWARE_INIT_SUCCESS;
}
static HardwareInit_e hardwareInit_initUart(uint32_t baud) {
    sensorGPS_printf("  - init uart communication peripheral");
    // --
    // The below code forces the peripheral clock to use the D2PCLK1 source for UART2,
    // UART3, UART4, UART5, UART7, and UART8 peripherals. It shouldn't be necessary,
    // since D2PCLK1 is the default clock source for these UART peripherals, but I've
    // included the code incase it becomes a problem in the future.
    //
    // RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};
    // PeriphClkInit.PeriphClockSelection       = RCC_PERIPHCLK_USART234578;
    // PeriphClkInit.Usart234578ClockSelection  = RCC_USART234578CLKSOURCE_D2PCLK1;
    // if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK) { Error_Handler(); }
    // --
    uart_handler.Instance          = UART7;
    uart_handler.Init.BaudRate     = baud;
    uart_handler.Init.WordLength   = UART_WORDLENGTH_8B;
    uart_handler.Init.StopBits     = UART_STOPBITS_1;
    uart_handler.Init.Parity       = UART_PARITY_NONE;
    uart_handler.Init.Mode         = UART_MODE_TX_RX;
    uart_handler.Init.HwFlowCtl    = UART_HWCONTROL_NONE;
    uart_handler.Init.OverSampling = UART_OVERSAMPLING_16;
    if (HAL_UART_Init(&uart_handler) != HAL_OK) {
        sensorGPS_printf("    ERROR: UART init failed");
        return HARDWARE_INIT_FAIL;
    }
    sensorGPS_printf("    UART7 initialized: SYSCLK:%lu, APB1:%lu, expected baud rate: %lu", 
        HAL_RCC_GetSysClockFreq(), HAL_RCC_GetPCLK1Freq(), baud);
    return HARDWARE_INIT_SUCCESS;
}

static HardwareInit_e hardwareInit_gps(void) {
    sensorGPS_printf("  - GPS Module init");
    if (ubxSend(0x06, 0x8A, ubx_cfg_payload, sizeof(ubx_cfg_payload)) != HAL_OK) {
        sensorGPS_printf("    ERROR: UBX send failed");
        return HARDWARE_INIT_FAIL;
    }
    HAL_Delay(100);
    return HARDWARE_INIT_SUCCESS;
}
static HardwareInit_e hardwareInit_deinitUart(void) {
    sensorGPS_printf("  - deinit UART");
    HAL_UART_DeInit(&uart_handler);
    return HARDWARE_INIT_SUCCESS;
}

static HardwareInit_e hardwareInit_dma(void) {
    sensorGPS_printf("  - init dma receive channel");
    uart_dma_handler.Instance                 = DMA1_Stream0;
    uart_dma_handler.Init.Request             = DMA_REQUEST_UART7_RX;
    uart_dma_handler.Init.Direction           = DMA_PERIPH_TO_MEMORY;
    uart_dma_handler.Init.PeriphInc           = DMA_PINC_DISABLE;
    uart_dma_handler.Init.MemInc              = DMA_MINC_ENABLE;
    uart_dma_handler.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
    uart_dma_handler.Init.MemDataAlignment    = DMA_MDATAALIGN_BYTE;
    uart_dma_handler.Init.Mode                = DMA_CIRCULAR;
    uart_dma_handler.Init.Priority            = DMA_PRIORITY_LOW;
    uart_dma_handler.Init.FIFOMode            = DMA_FIFOMODE_DISABLE;
    if (HAL_DMA_Init(&uart_dma_handler) != HAL_OK) {
        sensorGPS_printf("    ERROR: DMA init failed");
        return HARDWARE_INIT_FAIL;
    }
    __HAL_LINKDMA(&uart_handler, hdmarx, uart_dma_handler);
    return HARDWARE_INIT_SUCCESS;
}
static HardwareInit_e hardwareInit_nvic(void) {
    sensorGPS_printf("  - init NVIC");
    HAL_NVIC_SetPriority(DMA1_Stream0_IRQn, SENSOR_GPS_IRQ_PRIORITY, 0);
    HAL_NVIC_EnableIRQ(DMA1_Stream0_IRQn);
    HAL_NVIC_SetPriority(UART7_IRQn, SENSOR_GPS_IRQ_PRIORITY, 0);
    HAL_NVIC_EnableIRQ(UART7_IRQn);
    return HARDWARE_INIT_SUCCESS;
}



RtosInit_e sensorGPS2_rtosInit(void) {
    sensorGPS_printf("sensorGPS_rtosInit start");

    RtosInit_e ret = RTOS_INIT_SUCCESS;
    ret = rtosInit_metadata();

    sensorGPS_printf("sensorGPS_rtosInit complete");
    return ret;
}
static RtosInit_e rtosInit_metadata(void) {
    sensorGPS_printf("  - init metadata");
    if ((metadata_queue = xQueueCreate(1, sizeof(MetadataGPS2_t))) == NULL)
    {
        sensorGPS_printf("ERROR: Failed to create queue for metadata");
        return RTOS_INIT_FAIL;
    }
    return RTOS_INIT_SUCCESS;
}



void sensorGPS2_handler(void *argument) {
    sensorGPS_printf("sensorGPS_handler running");
    
    // The loop below restarts the reception if this fails, so a failure here must not hang the task
    HAL_StatusTypeDef start_status = uartDMAHandler_start(); // start UART DMA reception after GPS module stabilizes
    if (start_status != HAL_OK) {
        sensorGPS_printf("UART DMA start failed (HAL status %d), will retry", (int)start_status);
        uart_dma_error = HAL_UART_ERROR_DMA;
    }
    else { sensorGPS_printf("UART DMA reception started"); }

    for (;;) {
        // Error handling for UART DMA. The HAL has already stopped the DMA before the error callback runs.
        if (uart_dma_error) {
            sensorGPS_printf("UART DMA error detected: 0x%lx", (unsigned long)uart_dma_error);
            uart_dma_error = 0; // Clear first so an error during the restart is not lost
            HAL_UART_AbortReceive(&uart_handler);
            HAL_StatusTypeDef status = uartDMAHandler_start();
            if (status != HAL_OK) {
                sensorGPS_printf("UART DMA restart failed (HAL status %d), retrying", (int)status);
                uart_dma_error = HAL_UART_ERROR_DMA;
                vTaskDelay(pdMS_TO_TICKS(100));
                continue;
            }
        }
        
         if (ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(SENSOR_GPS_STALE)) == 0) {
            sensorGPS_printf("GPS stale");
            MetadataGPS2_t md;
            xQueuePeek(metadata_queue, &md, 0);
            md.valid = VALIDITY_UNTRUSTED_VALUE_STATIC;
            xQueueOverwrite(metadata_queue, &md);
         }
         else {
            uint16_t head = uart_dma_head;
            while (uart_dma_tail != head) {
                ubxFeed(uart_dma_buf[uart_dma_tail]);
                uart_dma_tail = (uart_dma_tail + 1) % SENSOR_GPS_DMA_BUFFER_SIZE;
            }
         }
    }
}

static void ubxFeed(uint8_t c) {
    switch (ubx_state) {
    case UBX_SYNC1: if (c == 0xB5) ubx_state = UBX_SYNC2; break;
    case UBX_SYNC2: ubx_state = (c == 0x62) ? UBX_CLASS : (c == 0xB5 ? UBX_SYNC2 : UBX_SYNC1); break;
    case UBX_CLASS:
        ubx_cls = c; 
        ubx_ck_a = c;
        ubx_ck_b = c;
        ubx_state = UBX_ID; 
        break;
    case UBX_ID:
        ubx_id = c;
        ubxCkAdd(c);
        ubx_state = UBX_LEN1; 
        break;
    case UBX_LEN1:
        ubx_len = c; 
        ubxCkAdd(c);
        ubx_state = UBX_LEN2; 
        break;
    case UBX_LEN2:
        ubx_len |= (uint16_t)c << 8; 
        ubxCkAdd(c);
        ubx_idx = 0;
        if (ubx_len > sizeof(ubx_payload)) { 
            sensorGPS_printf("WARNING: UBX payload too big, skipping.");
            ubx_state = UBX_SYNC1; 
        }
        else { ubx_state = (ubx_len == 0) ? UBX_CK_A : UBX_PAYLOAD; }
        break;
    case UBX_PAYLOAD:
        ubx_payload[ubx_idx++] = c; 
        ubxCkAdd(c);
        if (ubx_idx == ubx_len) ubx_state = UBX_CK_A;
        break;
    case UBX_CK_A: 
        if (c != ubx_ck_a) {
            sensorGPS_printf("UBX CK_A mismatch, discarding.");
            ubx_state = UBX_SYNC1;
        } else { ubx_state = UBX_CK_B; }
        break;
    case UBX_CK_B:
        if (c == ubx_ck_b) { ubxDispatch(ubx_cls, ubx_id, ubx_payload, ubx_len); }
        ubx_state = UBX_SYNC1;
        break;
    }
}

static void ubxDispatch(uint8_t cls, uint8_t id, const uint8_t *p, uint16_t len) {
    if (cls == 0x01 && id == 0x07) ubxDispatch_navPVT(p, len);
}
static void ubxDispatch_navPVT(const uint8_t *p, uint16_t len) {
    if (len < 92) { sensorGPS_printf("navPVT too short, discarding."); return; } // navPVT is 92 bytes

    sensorGPS_printf("navPVT received, decoding...");
    MetadataGPS2_t metadata = {0};

    sensorGPS_printf("  Extracting time data...");
    metadata.time.year =  rdU16(p+4);
    metadata.time.month = rdU8(p+6);
    metadata.time.day =   rdU8(p+7);
    metadata.time.hour =  rdU8(p+8);
    metadata.time.min =   rdU8(p+9);
    metadata.time.sec =   rdU8(p+10);
    metadata.time.valid.date = (p[11] >> 0) & 0x1;
    metadata.time.valid.time = (p[11] >> 1) & 0x1;
    metadata.time.valid.full = (p[11] >> 2) & 0x1;
    metadata.time.valid.mag =  (p[11] >> 3) & 0x1;
    metadata.time.accuracy = rdU32(p+12);

    sensorGPS_printf("  Extracting position...");
    metadata.pos.lon = rdI32(p+24);
    metadata.pos.lat = rdI32(p+28);
    metadata.pos.alt = rdI32(p+32);
    metadata.pos.accuracy_horizontal = rdU32(p+40);
    metadata.pos.accuracy_vertical   = rdU32(p+44);
    metadata.pos.pDOP = rdU16(p+76);

    sensorGPS_printf("  Extracting velocity...");
    metadata.vel.north =  rdI32(p+48);
    metadata.vel.east =   rdI32(p+52);
    metadata.vel.down =   rdI32(p+56);
    metadata.vel.ground = rdI32(p+60);
    metadata.vel.accuracy = rdU32(p+68);

    sensorGPS_printf("  Extracting heading...");
    metadata.heading.heading = rdI32(p+64);
    metadata.heading.accuracy = rdU32(p+72);

    sensorGPS_printf("  Extracting weird data...");
    metadata.pos.valid.fix =          (p[21] >> 0) & 0x1;
    metadata.pos.valid.differential = (p[21] >> 1) & 0x1;
    metadata.pos.valid.invalid =      (p[78] >> 0) & 0x1;
    metadata.fixType = p[20];
    metadata.satellites = rdU8(p+23);

    sensorGPS_printf("  Saving Metadata...");
    metadata.timestamp = HAL_GetTick();
    metadata.valid = (!metadata.pos.valid.invalid && metadata.pos.valid.fix) ? VALIDITY_VALID : VALIDITY_INVALID_GPS;
    metadata.sequence = metadata_sequence++;

    #ifdef CM7_SENSOR_GPS_DEBUG
    char metadata_str[METADATA_GPS_STR_SIZE];
    sensorGPS_printf("%s", MetadataGPS_toString(&metadata, metadata_str));
    #endif
    xQueueOverwrite(metadata_queue, &metadata);
}

static HAL_StatusTypeDef uartDMAHandler_start(void) {
    uart_dma_head = 0;
    uart_dma_tail = 0;

    // The UART is enabled before reception starts, so bytes received since then leave a stale
    // overrun/framing flag and data in the receiver. Clear them or an error fires immediately.
    __HAL_UART_CLEAR_FLAG(&uart_handler, UART_CLEAR_OREF | UART_CLEAR_FEF | UART_CLEAR_NEF | UART_CLEAR_PEF | UART_CLEAR_IDLEF);
    __HAL_UART_SEND_REQ(&uart_handler, UART_RXDATA_FLUSH_REQUEST);

    #ifdef RENODE_SIM
    return HAL_UART_Receive_IT(&uart_handler, &sim_rx_byte, 1);
    #else
    return HAL_UARTEx_ReceiveToIdle_DMA(&uart_handler, uart_dma_buf, SENSOR_GPS_DMA_BUFFER_SIZE);
    #endif
}

/////////////////////////////////////////////////////////////////////////////////////////

// // Called on DMA half-transfer, transfer-complete, and UART idle line
// void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t size) {
//     if (huart->Instance != UART7) { return; }

//     uart_dma_head = size % SENSOR_GPS_DMA_BUFFER_SIZE;
//     if (sensorGPS2_task != NULL)
//     {
//         BaseType_t woken = pdFALSE;
//         vTaskNotifyGiveFromISR(sensorGPS2_task, &woken);
//         portYIELD_FROM_ISR(woken);
//     }
// }

// // Overrun, framing, noise, or DMA errors stop the reception. The HAL has already aborted the DMA at
// // this point, so only record the error and wake the task, which restarts the reception.
// void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart) {
//     if (huart->Instance != UART7) { return; }

//     uart_dma_error = huart->ErrorCode != HAL_UART_ERROR_NONE ? huart->ErrorCode : HAL_UART_ERROR_DMA;
//     if (sensorGPS2_task != NULL)
//     {
//         BaseType_t woken = pdFALSE;
//         vTaskNotifyGiveFromISR(sensorGPS2_task, &woken);
//         portYIELD_FROM_ISR(woken);
//     }
// }

// void UART7_IRQHandler(void) { HAL_UART_IRQHandler(&uart_handler); }
// void DMA1_Stream0_IRQHandler(void) { HAL_DMA_IRQHandler(&uart_dma_handler); }

/////////////////////////////////////////////////////////////////////////////////////////

bool sensorGPS2_getMetadata(MetadataGPS2_t *metadata) { return (metadata_queue != NULL) && xQueuePeek(metadata_queue, metadata, 0) == pdTRUE; }