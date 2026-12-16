/*
 * lora.c - RFM95W (SX1276) LoRa driver for the CM4. The ground station bridge (ground_station/bridge/src/main.cpp) must match:
 *   915 MHz, SF8, 250 kHz, coding rate 4/7, explicit header, payload CRC on, PA_BOOST 17 dBm (LoRa_init below).
 * Sends telemetry and listens for commands between transmissions.
 */

#include "lora.h"
#include "main.h"
#include "shared_configuration.h"
#include <stdint.h>

 /* ─── Register addresses ─────────────────────────────────────────── */
#define REG_FIFO                 0x00
#define REG_OP_MODE              0x01
#define REG_FRF_MSB              0x06
#define REG_FRF_MID              0x07
#define REG_FRF_LSB              0x08
#define REG_PA_CONFIG            0x09
#define REG_LNA                  0x0C
#define REG_FIFO_ADDR_PTR        0x0D
#define REG_FIFO_TX_BASE_ADDR    0x0E
#define REG_FIFO_RX_BASE_ADDR    0x0F
#define REG_IRQ_FLAGS            0x12
#define REG_MODEM_CFG_1          0x1D
#define REG_MODEM_CFG_2          0x1E
#define REG_MODEM_CFG_3          0x26
#define REG_PAYLOAD_LENGTH       0x22
#define REG_VERSION              0x42

/* ─── RX registers (added for receive support) ───────────────────── */
#define REG_FIFO_RX_CURRENT_ADDR 0x10   /* FIFO address of start of last received packet */
#define REG_RX_NB_BYTES          0x13   /* number of bytes in last received payload */
#define REG_PKT_SNR_VALUE        0x19   /* SNR of last packet, signed, quarter dB */
#define REG_PKT_RSSI_VALUE       0x1A   /* RSSI of last packet, dBm = RSSI_OFFSET_HF + value */
#define REG_RSSI_VALUE           0x1B   /* current channel RSSI, dBm = RSSI_OFFSET_HF + value */
#define REG_DIO_MAPPING_1        0x40   /* DIO0 mapping: 0x00=RxDone, 0x40=TxDone */
#define REG_HOP_CHANNEL          0x1C   /* bit 6 CrcOnPayload: the last received header said a CRC follows */
#define HOP_CHANNEL_CRC_ON       0x40

#define RSSI_OFFSET_HF           (-157) /* RSSI register offset on the 862-1020 MHz port (SX1276 datasheet 5.5.5) */

/* IRQ flag bits */
#define IRQ_RX_DONE              0x40
#define IRQ_PAYLOAD_CRC_ERROR    0x20
#define IRQ_TX_DONE              0x08

#define OP_MODE_LONG_RANGE       0x80   /* RegOpMode bit 7, LoRa mode. A power-on reset clears it (RegOpMode 0x09, FSK) */
/* A telemetry packet is ~170 ms on air at SF8/250 kHz, so a TX still running after this never finishes.
Recalculate if LoRa settings are changed!! */
#define LORA_TX_TIMEOUT_MS       500U

/* Helper functions */

#define CS_LOW()   HAL_GPIO_WritePin(GPIOD, GPIO_PIN_14, GPIO_PIN_RESET)
#define CS_HIGH()  HAL_GPIO_WritePin(GPIOD, GPIO_PIN_14, GPIO_PIN_SET)
#define RESET_LOW()  HAL_GPIO_WritePin(GPIOD, GPIO_PIN_15, GPIO_PIN_RESET)
#define RESET_HIGH() HAL_GPIO_WritePin(GPIOD, GPIO_PIN_15, GPIO_PIN_SET)



extern SPI_HandleTypeDef hspi1;

/* ─── State machine ──────────────────────────────────────────────── */
typedef enum { LORA_STATE_IDLE, LORA_STATE_TX, LORA_STATE_RX } LoRaState_t;
static volatile LoRaState_t s_state = LORA_STATE_IDLE;
static uint32_t             s_tx_start;   /* HAL tick when the current LoRa's TX started */

static uint8_t          s_rx_buf[64];
static uint8_t          s_rx_len;
static volatile uint8_t s_rx_ready;
static LoRaRxStats_t    s_rx_stats;

static void read_rx_packet(void);

/* DIO0: PG9, EXTI line 9 → EXTI9_5_IRQn */
#define DIO0_PIN   GPIO_PIN_9
#define DIO0_PORT  GPIOG

static void DIO0_Init(void)
{
    __HAL_RCC_GPIOG_CLK_ENABLE();

    GPIO_InitTypeDef g = {0};
    g.Pin   = DIO0_PIN;
    g.Mode  = GPIO_MODE_IT_RISING;
    g.Pull  = GPIO_PULLDOWN;
    HAL_GPIO_Init(DIO0_PORT, &g);

    HAL_NVIC_SetPriority(EXTI9_5_IRQn, 6, 0);
    HAL_NVIC_EnableIRQ(EXTI9_5_IRQn);
}

/*
   Write a single byte to the given register address
*/
static void SPI_tx_byte(uint8_t addr, uint8_t val)
{
    uint8_t buf[2];
    buf[0] = addr | 0x80;   /* set bit 7 to indicate write */
    buf[1] = val;

    CS_LOW();
    HAL_SPI_Transmit(&hspi1, buf, 2, HAL_MAX_DELAY);
    CS_HIGH();
}

/*
   Read a single byte from the given register address
*/
static uint8_t SPI_rx_byte(uint8_t addr)
{
    uint8_t tx[2], rx[2];
    tx[0] = addr & 0x7F;    /* clear bit 7 to indicate read */
    tx[1] = 0x00;           /* dummy byte to clock out the response */

    CS_LOW();
    HAL_SPI_TransmitReceive(&hspi1, tx, rx, 2, HAL_MAX_DELAY);
    CS_HIGH();

    return rx[1];           /* first byte is garbage, second is the data */
}

/*
   Write multiple bytes to the RFM95W FIFO starting at the given address
*/
static void SPI_FIFO_tx(uint8_t *data, uint8_t len)
{
    uint8_t addr = REG_FIFO | 0x80;    /* FIFO register with write bit set */

    CS_LOW();
    HAL_SPI_Transmit(&hspi1, &addr, 1, HAL_MAX_DELAY);  /* send address */
    HAL_SPI_Transmit(&hspi1, data, len, HAL_MAX_DELAY); /* send all bytes */
    CS_HIGH();
}


int LoRa_init(void){
    // hardware reset

    RESET_LOW();
    HAL_Delay(1);
    RESET_HIGH();
    HAL_Delay(10);

    // verify chip
    uint8_t version = SPI_rx_byte(REG_VERSION);

    if(version != 0x12){
        printf("LoRa version mismatch: expected 0x12, got 0x%02X\r\n", version);
        printf("LoRa init FAILED, returning -1\r\n");
        return -1;
    }
    else{
        printf("LoRa version OK: 0x%02X\r\n", version);
    }

    // set sleep mode (can only edit things in sleep mode)
    SPI_tx_byte(REG_OP_MODE, 0x00);
    HAL_Delay(1);

    // set into lora mode (bit 7)
    SPI_tx_byte(REG_OP_MODE, 0x80);
    HAL_Delay(1);

    // set carrier frequency. goal freq 915 Mhz. corresponds to frf high mid low of 0xe4c000
    SPI_tx_byte(REG_FRF_MSB, 0xE4);
    SPI_tx_byte(REG_FRF_MID, 0xC0);
    SPI_tx_byte(REG_FRF_LSB, 0x00);
    HAL_Delay(1);

    // writing reg pa config
    SPI_tx_byte(REG_PA_CONFIG, 0xff);
    HAL_Delay(1);

    // writing important transmit configuraations
    // REGMODEM CONFIG 1 IS 0X1D
    // BW 250 kHz, CR 4/7, explicit header. CR 4/7 is a Hamming code that corrects one bad bit in every
    // 4-bit chunk, and the interleaver spreads each symbol over different chunks, so one bad symbol per
    // block of 7 is corrected. It only sets what the boat sends with: in explicit header mode each
    // packet's header carries its coding rate, and the receiver follows it.
    SPI_tx_byte(REG_MODEM_CFG_1, 0x86);
    HAL_Delay(1);

    SPI_tx_byte(REG_MODEM_CFG_2, 0x84); // sf 8, crc on: the radio adds and checks a CRC-16 after the 4/7 correction
    HAL_Delay(1);

    SPI_tx_byte(REG_MODEM_CFG_3, 0x04);
    HAL_Delay(1);

    // LNA: max gain (the AGC above overrides it) and LnaBoostHf on (150% LNA current), the setting
    // Semtech recommends on the 915 MHz port. Reset leaves the boost off; the ground station bridge
    // (arduino-LoRa) turns it on, so without this the boat was the less sensitive receiver
    SPI_tx_byte(REG_LNA, 0x23);
    HAL_Delay(1);

    // setting base address
    SPI_tx_byte(REG_FIFO_RX_BASE_ADDR, 0x00);
    SPI_tx_byte(REG_FIFO_TX_BASE_ADDR, 0x00);
    HAL_Delay(1);

    // enter standby
    SPI_tx_byte(REG_OP_MODE, 0x81);
    HAL_Delay(1);

    DIO0_Init();
    return 0;
}

void LoRa_Send(uint8_t *data, uint8_t len){
    // Check if radio is still sending after 500ms (telemetry shoudl only take 170ms)
    if (s_state == LORA_STATE_TX && HAL_GetTick() - s_tx_start < LORA_TX_TIMEOUT_MS) return;   /* previous TX still in flight */

    /* If radio resets itself, it boots with default settings and never raises TxDone so boat goes silent.
       In this case completetly reinint LoRa with CM4's settings */
    if (s_state == LORA_STATE_TX || !(SPI_rx_byte(REG_OP_MODE) & OP_MODE_LONG_RANGE)) {
        printf("LoRa: radio lost its setup (state %u), re-init\r\n", (unsigned)s_state);
        s_rx_stats.last_reinit_tick = HAL_GetTick();   /* reported to the ground station as FLAG_RADIO_REINIT */
        s_state = LORA_STATE_IDLE;
        if (LoRa_init() != 0) return;   /* radio not answering: try again on the next send */
    }

    /* Packet might have arrived during send handling finish reading packet before 
        wiping receive buffer on transmit*/
    if (s_state == LORA_STATE_RX) {
        uint8_t irq = SPI_rx_byte(REG_IRQ_FLAGS);
        if ((irq & IRQ_RX_DONE) && !(irq & IRQ_PAYLOAD_CRC_ERROR)) {
            read_rx_packet();
        } else if ((irq & IRQ_RX_DONE) && (irq & IRQ_PAYLOAD_CRC_ERROR)) {
            s_rx_stats.crc_err++;
        }
    }

    SPI_tx_byte(REG_OP_MODE, 0x81);         /* standby (exits RX if active) */
    HAL_Delay(1);

    SPI_tx_byte(REG_FIFO_ADDR_PTR, 0x00);
    SPI_FIFO_tx(data, len);
    SPI_tx_byte(REG_PAYLOAD_LENGTH, len);
    SPI_tx_byte(REG_IRQ_FLAGS, 0xFF);        /* clear stale flags */
    SPI_tx_byte(REG_DIO_MAPPING_1, 0x40);   /* DIO0 = TxDone */

    s_tx_start = HAL_GetTick();
    s_state = LORA_STATE_TX;
    SPI_tx_byte(REG_OP_MODE, 0x83);         /* TX — returns immediately, DIO0 fires when done */
}

static void SPI_FIFO_rx(uint8_t *buf, uint8_t len)
{
    uint8_t addr = REG_FIFO & 0x7F;    /* FIFO register with read bit clear */

    CS_LOW();
    HAL_SPI_Transmit(&hspi1, &addr, 1, HAL_MAX_DELAY);
    HAL_SPI_Receive(&hspi1, buf, len, HAL_MAX_DELAY);
    CS_HIGH();
}

/*
   Put the radio into continuous RX mode. Returns immediately.
   The radio stays listening until a packet arrives or LoRa_Send() is called.
   DIO0 (PG9) fires a rising-edge EXTI when RxDone — the ISR sets dio0_flag,
   and the main loop calls LoRa_ProcessDIO0() to read the packet.
*/
void LoRa_StartRX(void)
{
    SPI_tx_byte(REG_OP_MODE, 0x81);         /* standby first — required before any mode switch */
    HAL_Delay(1);

    SPI_tx_byte(REG_FIFO_ADDR_PTR, 0x00);   /* reset FIFO pointer to base */
    SPI_tx_byte(REG_DIO_MAPPING_1, 0x00);   /* DIO0 = RxDone (0x40 would be TxDone) */
    SPI_tx_byte(REG_IRQ_FLAGS, 0xFF);        /* clear any leftover flags */

    s_state = LORA_STATE_RX;
    SPI_tx_byte(REG_OP_MODE, 0x85);         /* continuous RX radio listens indefinitely */
}

/* Called from the main loop when dio0_flag is set (DIO0 EXTI fired on PG9).
   Checks s_state to know whether this was a TxDone or RxDone event.

   TxDone: clears flags, goes back to RX.
   RxDone: reads IRQ flags, checks CRC, seeks FIFO to where      packet landed
           (the chip writes each packet at a variable offset — RegFifoRxCurrentAddr
           tells us where), burst-reads the bytes into s_rx_buf, sets s_rx_ready,
           then goes back to RX so we're listening again immediately.
*/
void LoRa_ProcessDIO0(void)
{                                   
    uint8_t irq = SPI_rx_byte(REG_IRQ_FLAGS);// read flags to find out what happened
    SPI_tx_byte(REG_IRQ_FLAGS, 0xFF);        /* clear flags before touching FIFO */

    if (s_state == LORA_STATE_TX) {
        /* DIO0 edge left over from an RxDone just before LoRa_Send (which already read that packet).
           The transmission is still in flight, so leave the radio alone and wait for the real TxDone. */
        if (!(irq & IRQ_TX_DONE)) {
            return;
        }
        #if defined(CM4_LORA_COMMANDS_ENABLE)
        LoRa_StartRX();
        #else
        SPI_tx_byte(REG_OP_MODE, 0x81);     /* commands disabled: standby until next send */
        s_state = LORA_STATE_IDLE;
        #endif
        return;
    }

    if (s_state == LORA_STATE_RX) {
        if (irq & IRQ_PAYLOAD_CRC_ERROR) {
            s_rx_stats.crc_err++;
            LoRa_StartRX();     // crc error
            return;
        }
        if (irq & IRQ_RX_DONE) {
            read_rx_packet();
        }
        LoRa_StartRX();
    }
}

/* Copy the packet the radio just received out of its FIFO into s_rx_buf.
   The chip writes each packet at a variable offset, RegFifoRxCurrentAddr says where. */
static void read_rx_packet(void)
{
    // The radio only checks a CRC the sender included (the header says whether there is one), so a
    // packet sent without one would reach the CM7 unchecked. Drop it, counted with the bad CRCs.
    // The ground station bridge must send with CRC on.
    if (!(SPI_rx_byte(REG_HOP_CHANNEL) & HOP_CHANNEL_CRC_ON)) {
        s_rx_stats.crc_err++;
        return;
    }

    uint8_t pkt_addr = SPI_rx_byte(REG_FIFO_RX_CURRENT_ADDR);
    uint8_t pkt_len  = SPI_rx_byte(REG_RX_NB_BYTES);
    if (pkt_len > sizeof(s_rx_buf)) pkt_len = sizeof(s_rx_buf);

    SPI_tx_byte(REG_FIFO_ADDR_PTR, pkt_addr);
    SPI_FIFO_rx(s_rx_buf, pkt_len);
    s_rx_len   = pkt_len;
    s_rx_ready = 1;

    // Packet strength (SX1276 datasheet 5.5.5): below the noise floor (SNR < 0) the SNR is added on,
    // above it the RSSI register reads a little low and is scaled by 16/15
    int8_t  snr  = (int8_t)SPI_rx_byte(REG_PKT_SNR_VALUE);
    int16_t rssi = SPI_rx_byte(REG_PKT_RSSI_VALUE);
    s_rx_stats.last_rssi    = (int16_t)(RSSI_OFFSET_HF + ((snr < 0) ? rssi + snr / 4 : (rssi * 16) / 15));
    s_rx_stats.last_snr     = snr;
    s_rx_stats.last_rx_tick = HAL_GetTick();
    s_rx_stats.ok++;
}

/* Copy out the receive stats, see LoRaRxStats_t.
   Call it right before LoRa_Send: while the radio is still listening it also samples the channel noise */
void LoRa_GetRxStats(LoRaRxStats_t *stats)
{
    if (s_state == LORA_STATE_RX) {
        // Channel RSSI right now, the noise floor unless a packet happens to be arriving
        s_rx_stats.noise = (int16_t)(RSSI_OFFSET_HF + SPI_rx_byte(REG_RSSI_VALUE));
    }
    *stats = s_rx_stats;
}

/*
   Copy the last received packet into buf.
   Returns byte count, or 0 if no new packet has arrived since the last call.
   Clears s_rx_ready so each packet is only returned once.
*/
uint8_t LoRa_GetCmd(uint8_t *buf)
{
    if (!s_rx_ready) return 0;
    s_rx_ready = 0;
    for (uint8_t i = 0; i < s_rx_len; i++) buf[i] = s_rx_buf[i];
    return s_rx_len;
}