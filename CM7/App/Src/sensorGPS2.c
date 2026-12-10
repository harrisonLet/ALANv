/////////////////////////////////////////////////////////////////////////////////////////
//
/////////////////////////////////////////////////////////////////////////////////////////

#include "sensorGPS2.h"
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
#define UBX_NAV_PVT_MIN_LEN 84u // u-blox 7 (protocol 14) sends 84 bytes, u-blox 8 and later send 92

// This receiver is a u-blox 7 (protocol 14), which has no CFG-VALSET. It is set up with the legacy messages instead.
// UBX-CFG-RATE: 200 ms measurement period (5 Hz), one navigation solution per measurement, GPS time reference
static const uint8_t ubx_cfg_rate[] = { 0xC8,0x00, 0x01,0x00, 0x01,0x00 };
// UBX-CFG-MSG: UBX-NAV-PVT (01 07) output rate per port {I2C, UART1, UART2, USB, SPI, reserved}, on for UART1 only
static const uint8_t ubx_cfg_msg_pvt[] = { 0x01,0x07, 0,1,0,0,0,0 };
// UBX-CFG-PRT for UART1: 8N1, 115200 baud, accepts UBX and NMEA, outputs UBX only (turns NMEA off).
// Sent last, because the baud rate takes effect as soon as it is received.
static const uint8_t ubx_cfg_prt[] = {
    0x01,                   // portID: UART1
    0x00,                   // reserved
    0x00,0x00,              // txReady: disabled
    0xD0,0x08,0x00,0x00,    // mode: 8 bit, no parity, 1 stop bit
    0x00,0xC2,0x01,0x00,    // baudRate: 115200
    0x03,0x00,              // inProtoMask: UBX + NMEA
    0x01,0x00,              // outProtoMask: UBX
    0x00,0x00,              // flags
    0x00,0x00               // reserved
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
static volatile uint32_t gps_last_msg_ms = 0; // tick of the last decoded NAV-PVT, 0 = none yet

#define GPS_RESTART_BACKOFF_MIN_MS 10u    // wait before restarting reception after a UART error, doubles on each repeat
#define GPS_RESTART_BACKOFF_MAX_MS 1000u
#define GPS_ERROR_LOG_PERIOD_MS 2000u     // UART errors can repeat every few ms on a bad line, so log them sparingly
#define GPS_RECONFIG_PERIOD_MS 10000u     // while stale, set the receiver up again this often

static HardwareInit_e hardwareInit_clocks(void);
static HardwareInit_e hardwareInit_gpio(void);
static HardwareInit_e hardwareInit_initUart(uint32_t baud);
static HardwareInit_e hardwareInit_dma(void);
static HardwareInit_e hardwareInit_nvic(void);
static HardwareInit_e hardwareInit_deinitUart(void);
static bool gpsConfigure(void);
static void gpsReconfigure(void);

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

// Sends a UBX message and waits for the receiver's UBX-ACK-ACK / UBX-ACK-NAK for it. The receiver keeps
// streaming NMEA meanwhile, so the reply is picked out of that stream.
static HAL_StatusTypeDef ubxSendAck(uint8_t cls, uint8_t id, const uint8_t *payload, uint16_t len, uint32_t timeout_ms) {
    __HAL_UART_CLEAR_FLAG(&uart_handler, UART_CLEAR_OREF | UART_CLEAR_FEF | UART_CLEAR_NEF | UART_CLEAR_PEF);
    __HAL_UART_SEND_REQ(&uart_handler, UART_RXDATA_FLUSH_REQUEST);
    if (ubxSend(cls, id, payload, len) != HAL_OK) { return HAL_ERROR; }

    uint8_t window[8] = {0}; // the last 8 bytes seen: B5 62 05 0x 02 00 cls id
    uint32_t start = HAL_GetTick();
    while (HAL_GetTick() - start < timeout_ms) {
        uint8_t c;
        if (HAL_UART_Receive(&uart_handler, &c, 1, 2) != HAL_OK) { continue; }
        __HAL_UART_CLEAR_FLAG(&uart_handler, UART_CLEAR_OREF | UART_CLEAR_FEF | UART_CLEAR_NEF | UART_CLEAR_PEF);

        memmove(window, window + 1, sizeof(window) - 1);
        window[sizeof(window) - 1] = c;
        if (window[0] == 0xB5 && window[1] == 0x62 && window[2] == 0x05 && window[4] == 0x02 && window[5] == 0x00 &&
            window[6] == cls && window[7] == id) {
            return (window[3] == 0x01) ? HAL_OK : HAL_ERROR; // 01 = ACK, 00 = NAK
        }
    }
    return HAL_TIMEOUT;
}

 __attribute__((unused)) static uint8_t  rdU8(const uint8_t p[1])  { return p[0]; }
 __attribute__((unused)) static int8_t   rdI8(const uint8_t p[1])  { return p[0]; }
 __attribute__((unused)) static uint16_t rdU16(const uint8_t p[2]) { return (uint16_t)p[0] | ((uint16_t)p[1] << 8); }
 __attribute__((unused)) static int16_t  rdI16(const uint8_t p[2]) { return (int16_t)rdU16(p); }
 __attribute__((unused)) static uint32_t rdU32(const uint8_t p[4]) { return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24); }
 __attribute__((unused)) static int32_t  rdI32(const uint8_t p[4]) { return (int32_t)rdU32(p); }

/////////////////////////////////////////////////////////////////////////////////////////

HardwareInit_e sensorGPS2_hardwareInit(void) {
    sensorGPS2_printf("sensorGPS_hardwareInit start");
    HardwareInit_e ret = HARDWARE_INIT_SUCCESS;

    ret += hardwareInit_clocks();
    ret += hardwareInit_gpio();
    ret += hardwareInit_initUart(SENSOR_GPS_BAUD_BOOT);
    
    HAL_Delay(1000); // the receiver is ready about 1 s after power-up, and a miss is retried at the final baud below

    // The receiver is at its boot baud after a power-up, but already at the final baud if only this MCU was reset.
    // Configuring at the boot baud gets no reply in that case, so try the final baud too.
    bool configured = gpsConfigure();
    ret += hardwareInit_deinitUart();
    ret += hardwareInit_initUart(SENSOR_GPS_BAUD);
    if (!configured) {
        sensorGPS2_printf("  - no reply at %lu baud, trying %lu baud", (unsigned long)SENSOR_GPS_BAUD_BOOT, (unsigned long)SENSOR_GPS_BAUD);
        configured = gpsConfigure();
    }
    if (!configured) { sensorGPS2_printf("  ERROR: GPS module did not accept its configuration"); ret += HARDWARE_INIT_FAIL; }
    ret += hardwareInit_dma();
    ret += hardwareInit_nvic();

    sensorGPS2_printf("sensorGPS_hardwareInit complete");
    return ret;
}
static HardwareInit_e hardwareInit_clocks(void) {
    sensorGPS2_printf("  - init hardware clocks");
    __HAL_RCC_GPIOF_CLK_ENABLE();
    __HAL_RCC_UART7_CLK_ENABLE();
    __HAL_RCC_DMA1_CLK_ENABLE();
    return HARDWARE_INIT_SUCCESS;
}
static HardwareInit_e hardwareInit_gpio(void) {
    sensorGPS2_printf("  - init hardware GPIO pins");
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
    sensorGPS2_printf("  - init uart communication peripheral");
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
        sensorGPS2_printf("    ERROR: UART init failed");
        return HARDWARE_INIT_FAIL;
    }
    sensorGPS2_printf("    UART7 initialized: SYSCLK:%lu, APB1:%lu, expected baud rate: %lu", 
        HAL_RCC_GetSysClockFreq(), HAL_RCC_GetPCLK1Freq(), baud);
    return HARDWARE_INIT_SUCCESS;
}

// Configures the receiver over UART at the current baud: 5 Hz, NAV-PVT on, NMEA off, final baud rate.
// Returns true if the receiver acknowledged the settings. The port message is last because it changes the baud,
// so its reply comes at the new rate and is not waited for.
static bool gpsConfigure(void) {
    sensorGPS2_printf("  - GPS module config");
    HAL_StatusTypeDef r = ubxSendAck(0x06, 0x08, ubx_cfg_rate, sizeof(ubx_cfg_rate), 1000);
    if (r != HAL_OK) { sensorGPS2_printf("    CFG-RATE not acknowledged (HAL status %d)", (int)r); return false; }
    r = ubxSendAck(0x06, 0x01, ubx_cfg_msg_pvt, sizeof(ubx_cfg_msg_pvt), 1000);
    if (r != HAL_OK) { sensorGPS2_printf("    CFG-MSG not acknowledged (HAL status %d)", (int)r); return false; }
    if (ubxSend(0x06, 0x00, ubx_cfg_prt, sizeof(ubx_cfg_prt)) != HAL_OK) { sensorGPS2_printf("    CFG-PRT send failed"); return false; }
    HAL_Delay(100);
    sensorGPS2_printf("    module configured");
    return true;
}

static HardwareInit_e hardwareInit_deinitUart(void) {
    sensorGPS2_printf("  - deinit UART");
    HAL_UART_DeInit(&uart_handler);
    return HARDWARE_INIT_SUCCESS;
}

static HardwareInit_e hardwareInit_dma(void) {
    sensorGPS2_printf("  - init dma receive channel");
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
        sensorGPS2_printf("    ERROR: DMA init failed");
        return HARDWARE_INIT_FAIL;
    }
    __HAL_LINKDMA(&uart_handler, hdmarx, uart_dma_handler);
    return HARDWARE_INIT_SUCCESS;
}
static HardwareInit_e hardwareInit_nvic(void) {
    sensorGPS2_printf("  - init NVIC");
    HAL_NVIC_SetPriority(DMA1_Stream0_IRQn, SENSOR_GPS_IRQ_PRIORITY, 0);
    HAL_NVIC_EnableIRQ(DMA1_Stream0_IRQn);
    HAL_NVIC_SetPriority(UART7_IRQn, SENSOR_GPS_IRQ_PRIORITY, 0);
    HAL_NVIC_EnableIRQ(UART7_IRQn);
    return HARDWARE_INIT_SUCCESS;
}



RtosInit_e sensorGPS2_rtosInit(void) {
    sensorGPS2_printf("sensorGPS_rtosInit start");

    RtosInit_e ret = RTOS_INIT_SUCCESS;
    ret = rtosInit_metadata();

    sensorGPS2_printf("sensorGPS_rtosInit complete");
    return ret;
}
static RtosInit_e rtosInit_metadata(void) {
    sensorGPS2_printf("  - init metadata");
    if ((metadata_queue = xQueueCreate(1, sizeof(MetadataGPS2_t))) == NULL)
    {
        sensorGPS2_printf("ERROR: Failed to create queue for metadata");
        return RTOS_INIT_FAIL;
    }

    // Seed the queue so readers get "no fix yet" instead of a failed read before the first message
    MetadataGPS2_t metadata = {0};
    metadata.valid = VALIDITY_INVALID_GPS_NO_FIX;
    metadata.timestamp = HAL_GetTick();
    metadata.sequence = metadata_sequence++;
    xQueueOverwrite(metadata_queue, &metadata);
    return RTOS_INIT_SUCCESS;
}



void sensorGPS2_handler(void *argument) {
    sensorGPS2_printf("sensorGPS_handler running");
    
    // The loop below restarts the reception if this fails, so a failure here must not hang the task
    HAL_StatusTypeDef start_status = uartDMAHandler_start(); // start UART DMA reception after GPS module stabilizes
    if (start_status != HAL_OK) {
        sensorGPS2_printf("UART DMA start failed (HAL status %d), will retry", (int)start_status);
        uart_dma_error = HAL_UART_ERROR_DMA;
    }
    else { sensorGPS2_printf("UART DMA reception started"); }

    gps_last_msg_ms = HAL_GetTick(); // the stale timer starts now, not at boot
    uint32_t seen_msg_ms = gps_last_msg_ms;
    uint32_t backoff_ms = 0;
    uint32_t last_log_ms = 0;
    uint32_t suppressed = 0;
    bool stale_published = false;
    uint32_t reconfig_ms = HAL_GetTick();
    for (;;) {
        // Error handling for UART DMA. The HAL has already stopped the DMA before the error callback runs.
        // Repeated errors (wrong baud, noisy or disconnected line) back off, so a dead GPS can never keep this
        // task and the UART interrupt busy.
        if (uart_dma_error) {
            uint32_t err = uart_dma_error;
            uart_dma_error = 0; // Clear first so an error during the restart is not lost

            uint32_t now = HAL_GetTick();
            if (now - last_log_ms >= GPS_ERROR_LOG_PERIOD_MS) {
                sensorGPS2_printf("UART DMA error 0x%lx (%lu more since last log), restart in %lu ms", (unsigned long)err, (unsigned long)suppressed, (unsigned long)backoff_ms);
                last_log_ms = now;
                suppressed = 0;
            } else { suppressed++; }

            backoff_ms = (backoff_ms == 0) ? GPS_RESTART_BACKOFF_MIN_MS : (backoff_ms * 2 > GPS_RESTART_BACKOFF_MAX_MS ? GPS_RESTART_BACKOFF_MAX_MS : backoff_ms * 2);
            HAL_UART_AbortReceive(&uart_handler);
            vTaskDelay(pdMS_TO_TICKS(backoff_ms));

            if (uartDMAHandler_start() != HAL_OK) {
                uart_dma_error = HAL_UART_ERROR_DMA; // try again after a longer wait
                continue;
            }
        }

        if (ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(SENSOR_GPS2_STALE)) != 0) {
            uint16_t head = uart_dma_head;
            while (uart_dma_tail != head) {
                ubxFeed(uart_dma_buf[uart_dma_tail]);
                uart_dma_tail = (uart_dma_tail + 1) % SENSOR_GPS_DMA_BUFFER_SIZE;
            }
        }

        // A message was decoded since last time, so the link works again
        if (gps_last_msg_ms != seen_msg_ms) {
            seen_msg_ms = gps_last_msg_ms;
            backoff_ms = 0;
            stale_published = false;
        }

        // Stale is judged by the time since the last decoded message, not by the wait timing out, because
        // UART errors keep waking this task and would otherwise hide it
        if (!stale_published && (HAL_GetTick() - gps_last_msg_ms) > SENSOR_GPS2_STALE) {
            sensorGPS2_printf("GPS stale");
            MetadataGPS2_t md = {0};
            xQueuePeek(metadata_queue, &md, 0); // keeps the last data when there is any
            md.valid = VALIDITY_INVALID_GPS_STALE;
            md.timestamp = HAL_GetTick();
            md.sequence = metadata_sequence++;
            xQueueOverwrite(metadata_queue, &md);
            stale_published = true;
        }

        // A receiver that lost power on its own comes back at its boot baud sending NMEA, which this UART can't read
        if (stale_published && (HAL_GetTick() - reconfig_ms) > GPS_RECONFIG_PERIOD_MS) {
            reconfig_ms = HAL_GetTick();
            gpsReconfigure();
        }
    }
}

// The boot setup again, at the boot baud only: at the final baud the receiver would not be stale.
// No ack wait: at 9600 baud the ack queues behind up to ~0.7 s of NMEA, and this task busy-waiting that long (twice)
// starves the idle task and trips the 2 s watchdog. Data arriving at the final baud is the real check: if none does,
// the GPS stays stale and this runs again in GPS_RECONFIG_PERIOD_MS
static void gpsReconfigure(void) {
    sensorGPS2_printf("GPS stale, configuring the receiver again");
    HAL_NVIC_DisableIRQ(UART7_IRQn);
    HAL_UART_AbortReceive(&uart_handler);
    hardwareInit_deinitUart();
    hardwareInit_initUart(SENSOR_GPS_BAUD_BOOT);
    ubxSend(0x06, 0x08, ubx_cfg_rate, sizeof(ubx_cfg_rate));
    ubxSend(0x06, 0x01, ubx_cfg_msg_pvt, sizeof(ubx_cfg_msg_pvt));
    ubxSend(0x06, 0x00, ubx_cfg_prt, sizeof(ubx_cfg_prt));   // last: it switches the receiver to the final baud
    HAL_Delay(100);
    hardwareInit_deinitUart();
    hardwareInit_initUart(SENSOR_GPS_BAUD);
    __HAL_LINKDMA(&uart_handler, hdmarx, uart_dma_handler);
    HAL_NVIC_EnableIRQ(UART7_IRQn);
    uart_dma_error = 0;
    if (uartDMAHandler_start() != HAL_OK) { uart_dma_error = HAL_UART_ERROR_DMA; } // the loop retries it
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
            sensorGPS2_printf("WARNING: UBX payload too big, skipping.");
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
            sensorGPS2_printf("UBX CK_A mismatch, discarding.");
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
    if (len < UBX_NAV_PVT_MIN_LEN) { sensorGPS2_printf("navPVT too short, discarding."); return; }

    sensorGPS2_printf("navPVT received, decoding...");
    MetadataGPS2_t metadata = {0};

    sensorGPS2_printf("  Extracting time data...");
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

    sensorGPS2_printf("  Extracting position...");
    metadata.pos.lon = rdI32(p+24);
    metadata.pos.lat = rdI32(p+28);
    metadata.pos.alt = rdI32(p+32);
    metadata.pos.accuracy_horizontal = rdU32(p+40);
    metadata.pos.accuracy_vertical   = rdU32(p+44);
    metadata.pos.pDOP = rdU16(p+76);

    sensorGPS2_printf("  Extracting velocity...");
    metadata.vel.north =  rdI32(p+48);
    metadata.vel.east =   rdI32(p+52);
    metadata.vel.down =   rdI32(p+56);
    metadata.vel.ground = rdI32(p+60);
    metadata.vel.accuracy = rdU32(p+68);

    sensorGPS2_printf("  Extracting heading...");
    metadata.heading.heading = rdI32(p+64);
    metadata.heading.accuracy = rdU32(p+72);

    sensorGPS2_printf("  Extracting weird data...");
    metadata.pos.valid.fix =          (p[21] >> 0) & 0x1;
    metadata.pos.valid.differential = (p[21] >> 1) & 0x1;
    metadata.pos.valid.invalid =      (len >= 92) ? ((p[78] >> 0) & 0x1) : 0; // the invalid-position flag only exists from protocol 15
    metadata.fixType = p[20];
    metadata.satellites = rdU8(p+23);

    sensorGPS2_printf("  Saving Metadata...");
    metadata.timestamp = HAL_GetTick();
    metadata.valid = (!metadata.pos.valid.invalid && metadata.pos.valid.fix && metadata.fixType == GNSSFIX_3D) ? VALIDITY_VALID : VALIDITY_INVALID_GPS;
    metadata.sequence = metadata_sequence++;

    #ifdef CM7_SENSOR_GPS_DEBUG
    if (metadata.valid != VALIDITY_VALID) { sensorGPS2_printf("%02X: GPS Invalid (%02X)", metadata.sequence, metadata.valid); }
    else if (metadata.sequence % SENSOR_GPS2_FREQUENCY == 0) {
        char metadata_str[METADATA_GPS2_STR_SIZE];
        sensorGPS2_printf("%s", MetadataGPS2_toString(&metadata, metadata_str));
    }
    #endif
    xQueueOverwrite(metadata_queue, &metadata);
    gps_last_msg_ms = metadata.timestamp;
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
    // HAL_UARTEx_ReceiveToIdle_DMA enables the idle interrupt as its last step. A framing error that lands before
    // that step makes the interrupt handler end the reception first, and the idle interrupt is then enabled with
    // nothing left to clear it: UART7_IRQHandler re-enters forever and the whole board freezes. Holding the UART
    // interrupt off until the start has finished closes that window. A pending error then runs normally afterwards.
    HAL_NVIC_DisableIRQ(UART7_IRQn);
    HAL_StatusTypeDef status = HAL_UARTEx_ReceiveToIdle_DMA(&uart_handler, uart_dma_buf, SENSOR_GPS_DMA_BUFFER_SIZE);
    HAL_NVIC_EnableIRQ(UART7_IRQn);
    return status;
    #endif
}

/////////////////////////////////////////////////////////////////////////////////////////

// Called on DMA half-transfer, transfer-complete, and UART idle line
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t size) {
    if (huart->Instance != UART7) { return; }

    uart_dma_head = size % SENSOR_GPS_DMA_BUFFER_SIZE;
    if (sensorGPS2_task != NULL)
    {
        BaseType_t woken = pdFALSE;
        vTaskNotifyGiveFromISR(sensorGPS2_task, &woken);
        portYIELD_FROM_ISR(woken);
    }
}

// Overrun, framing, noise, or DMA errors stop the reception. The HAL has already aborted the DMA at
// this point, so only record the error and wake the task, which restarts the reception.
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart) {
    if (huart->Instance != UART7) { return; }

    uart_dma_error = huart->ErrorCode != HAL_UART_ERROR_NONE ? huart->ErrorCode : HAL_UART_ERROR_DMA;
    if (sensorGPS2_task != NULL)
    {
        BaseType_t woken = pdFALSE;
        vTaskNotifyGiveFromISR(sensorGPS2_task, &woken);
        portYIELD_FROM_ISR(woken);
    }
}

void UART7_IRQHandler(void) {
    HAL_UART_IRQHandler(&uart_handler);

    // Safety net: with no reception running the HAL never clears the receive interrupt sources, so a stray one
    // (the idle interrupt left enabled by a reception that was torn down mid-start) would re-enter this handler
    // forever and starve every task. Nothing is lost, as there is no reception to serve.
    if (uart_handler.RxState == HAL_UART_STATE_READY) {
        ATOMIC_CLEAR_BIT(uart_handler.Instance->CR1, USART_CR1_IDLEIE | USART_CR1_RXNEIE_RXFNEIE | USART_CR1_PEIE);
        ATOMIC_CLEAR_BIT(uart_handler.Instance->CR3, USART_CR3_EIE);
        __HAL_UART_CLEAR_FLAG(&uart_handler, UART_CLEAR_IDLEF | UART_CLEAR_OREF | UART_CLEAR_FEF | UART_CLEAR_NEF | UART_CLEAR_PEF);
    }
}
void DMA1_Stream0_IRQHandler(void) { HAL_DMA_IRQHandler(&uart_dma_handler); }

/////////////////////////////////////////////////////////////////////////////////////////

bool sensorGPS2_getMetadata(MetadataGPS2_t *metadata) { return (metadata_queue != NULL) && xQueuePeek(metadata_queue, metadata, 0) == pdTRUE; }