#include <Arduino.h>
#include <LoRa.h>
#include <Adafruit_SleepyDog.h>

#define RFM95_CS   12
#define RFM95_RST   7
#define RFM95_INT   6
#define LORA_FREQ   915E6

// How long to wait accumulating bytes before sending (ms)
#define FLUSH_TIMEOUT_MS 10
// Max bytes per packet (LoRa max is 255)
#define MAX_PKT_SIZE 128

static uint8_t txBuf[MAX_PKT_SIZE];
static uint8_t txLen = 0;
static uint32_t lastByteTime = 0;

// After every packet forwarded to USB comes a stats frame with what this radio measured receiving it, in the same
// units as the boat's rx_* telemetry, so the ground station sees both ends of the link:
//   A5 5A | int16 RSSI dBm | int8 SNR in quarter dB | int16 noise floor dBm     (7 bytes, little-endian)
#define STATS_LEN 7
// The noise floor is sampled this long after a packet, about halfway to the boat's next one, when nothing is on air
#define NOISE_DELAY_MS 500

// Filled by onRx (radio interrupt), emptied by loop()
static volatile uint8_t rxBuf[255];
static volatile uint8_t rxLen = 0;
static volatile bool    rxReady = false;
static volatile int16_t rxRssi = 0;
static volatile int8_t  rxSnrQ = 0;

static int16_t  noiseDbm = 0;
static bool     noisePending = false;
static uint32_t noiseFrom = 0;

// Radio interrupt: a packet arrived. Copy it out; loop() sends it over USB
static void onRx(int size) {
  for (int i = 0; i < size; i++) {
    rxBuf[i] = (uint8_t)LoRa.read();
  }
  // Packet strength, corrected the same way as the boat's lora.c (SX1276 datasheet 5.5.5): below the noise the
  // SNR is added on, above it the RSSI register reads a little low and is scaled by 16/15
  int raw = LoRa.packetRssi() + 157;            // arduino-LoRa returns the register minus 157 on the 915 MHz port
  int8_t snrQ = (int8_t)lroundf(LoRa.packetSnr() * 4);
  rxRssi = (int16_t)(-157 + (snrQ < 0 ? raw + snrQ / 4 : raw * 16 / 15));
  rxSnrQ = snrQ;
  rxLen = (uint8_t)size;
  rxReady = true;
}

void setup() {
  SerialUSB.begin(115200);
  while (!SerialUSB);  // wait for USB serial to come up
  Watchdog.enable(4000);           // reboot if setup() or loop() stops for 4 s, so a radio that fails to start is retried

  LoRa.setPins(RFM95_CS, RFM95_RST, RFM95_INT);

  if (!LoRa.begin(LORA_FREQ)) {
    SerialUSB.println("LoRa init failed. Check wiring.");
    while (1);
  }

  // Must match the boat's radio (CM4 LoRa_init): SF8, 250 kHz, CR 4/7, CRC on
  LoRa.setSpreadingFactor(8);      // SF8 (SF7 = fastest, lowest range)
  LoRa.setSignalBandwidth(250E3);  // 250 kHz bandwidth
  LoRa.setCodingRate4(7);          // 4/7 coding rate: corrects one bad bit per 4, more margin at the edge of range
  LoRa.enableCrc();                // boat checks the payload CRC, so a corrupted command is dropped, not run
  LoRa.setTxPower(17);             // dBm, 2–20 valid

  // Listen all the time. parsePacket() only listened ~100 ms at a time and missed
  // packets that arrived while it restarted
  LoRa.onReceive(onRx);
  LoRa.receive();
  delay(5);                        // let the receiver settle before the first noise reading
  noiseDbm = (int16_t)LoRa.rssi();
}

static void flushTx() {
  if (txLen == 0) return;
  LoRa.idle();                     // stop listening while we send
  LoRa.beginPacket();
  LoRa.write(txBuf, txLen);
  LoRa.endPacket();
  txLen = 0;
  LoRa.receive();                  // back to listening
}

void loop() {
  Watchdog.reset();                // still running

  // USB → LoRa: buffer bytes, flush on timeout or full buffer
  while (SerialUSB.available()) {
    txBuf[txLen++] = (uint8_t)SerialUSB.read();
    lastByteTime = millis();
    if (txLen >= MAX_PKT_SIZE) {
      flushTx();
    }
  }

  // Flush after idle gap — makes it feel like a stream
  if (txLen > 0 && (millis() - lastByteTime) >= FLUSH_TIMEOUT_MS) {
    flushTx();
  }

  // LoRa → USB
  if (rxReady) {
    uint8_t pkt[255];
    noInterrupts();                // so a new packet can't overwrite rxBuf mid-copy
    uint8_t n = rxLen;
    for (uint8_t i = 0; i < n; i++) pkt[i] = rxBuf[i];
    int16_t rssi = rxRssi;
    int8_t snrQ = rxSnrQ;
    rxReady = false;
    interrupts();
    uint8_t stats[STATS_LEN] = {0xA5, 0x5A, (uint8_t)rssi, (uint8_t)(rssi >> 8), (uint8_t)snrQ,
                                (uint8_t)noiseDbm, (uint8_t)(noiseDbm >> 8)};
    SerialUSB.write(pkt, n);
    SerialUSB.write(stats, STATS_LEN);
    noisePending = true;
    noiseFrom = millis();
  }

  // Noise floor: the channel with nothing arriving, sent with the next packet's stats
  if (noisePending && millis() - noiseFrom >= NOISE_DELAY_MS) {
    noiseDbm = (int16_t)LoRa.rssi();
    noisePending = false;
  }
}
