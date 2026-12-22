/*
 * Lecture 7 / Lab 6a - BOARD A: the field node (advertiser)
 * Board : ESP32-S3-DevKitC-1, arduino-esp32 3.x
 *
 * Job   : receive a MSG_READING frame from the STM32 on Serial1 (USART1),
 *         pack it with pack_reading() (Act 5 encoding) and advertise it as
 *         non-connectable manufacturer data (ADV_NONCONN_IND).
 *
 * Wiring: ESP32 GPIO18 (RX) <- STM32 PA9  (USART1_TX)
 *         ESP32 GPIO17 (TX) -> STM32 PA10 (USART1_RX)
 *         GND to GND
 *
 * UART frame (ASSUMED Lecture 5 format - change to match your Lab 4/5 code):
 *   [0xA5][len][type][payload (len bytes)][crc8]
 *   len = payload length only; crc8 = poly 0x07, init 0x00,
 *   computed over len, type and payload.
 *
 * Serial monitor (115200 baud, USB):
 *   type 1 + Enter -> SELF_TEST = 1: advertise a fixed test reading (seq 0),
 *                     STM32 frames are ignored
 *   type 0 + Enter -> SELF_TEST = 0: stop the test packet, advertise the
 *                     readings that arrive from the STM32
 *   every advertised reading is reported as "A: SENT #n ..." with its bytes
 *
 * Packet sent over the air (25 bytes):
 *   02 01 06 | 08 09 "NODE-07" | 0C FF FF FF seq tL tH hL hH mL mH bL bH
 */
#include <BLEDevice.h>
#include <math.h>
#include <string.h>

// ---------------- Wiring ----------------
#define PIN_RX 18
#define PIN_TX 17

// ---------------- Experiment settings (Lab 6b / 6c) ----------------
// Interval is a COUNT of 0.625 ms steps, not milliseconds (Act 3):
//   160 = 100 ms     668 = 417.5 ms     1636 = 1022.5 ms
#define ADV_INTERVAL_UNITS 160



// ESP_PWR_LVL_N0 = 0 dBm, ESP_PWR_LVL_P9 = +9 dBm
#define TX_POWER ESP_PWR_LVL_N0

#define PAYLOAD_BYTES 25

// ---------------- Status LED (on-board RGB: works without a PC) ----------------
// Board A: GREEN flash = "a reading arrived from the STM32 and was advertised".
#ifdef RGB_BUILTIN
  #define LED_SET(r, g, b) neopixelWrite(RGB_BUILTIN, (r), (g), (b))
#else
  #define LED_SET(r, g, b) ((void)0)
#endif
static uint32_t ledOffAt = 0;

// ---------------- Frame definitions (shared with STM32) ----------------
#define FRAME_START       0xA5
#define MSG_READING       0x01
#define FRAME_MAX_PAYLOAD 32

typedef struct __attribute__((packed)) {
  float    temp_c;
  float    rh_pct;
  float    soil_pct;
  uint16_t batt_mv;
  uint8_t  seq;
} reading_t;                       // 15 bytes, same layout on the STM32

// Types must be defined BEFORE the first function: the Arduino IDE inserts
// auto-generated prototypes there, and a prototype cannot use a type that is
// declared further down.
enum { S_START, S_LEN, S_TYPE, S_PAYLOAD, S_CRC };
struct Parser {
  uint8_t state = S_START;
  uint8_t len = 0, type = 0, idx = 0;
  uint8_t buf[FRAME_MAX_PAYLOAD];
};
static Parser parser;
static uint32_t rxBytes = 0, framesOk = 0, crcFail = 0;   // UART diagnostics

static uint8_t crc8(const uint8_t *d, size_t n) {
  uint8_t c = 0;
  while (n--) {
    c ^= *d++;
    for (int i = 0; i < 8; i++)
      c = (c & 0x80) ? (uint8_t)((c << 1) ^ 0x07) : (uint8_t)(c << 1);
  }
  return c;
}

// ---------------- Frame parser (one byte at a time) ----------------
// returns true when a complete frame with a good CRC has arrived
static bool parser_feed(Parser &p, uint8_t b) {
  switch (p.state) {
    case S_START:
      if (b == FRAME_START) p.state = S_LEN;
      break;
    case S_LEN:
      if (b > FRAME_MAX_PAYLOAD) { p.state = S_START; }
      else { p.len = b; p.state = S_TYPE; }
      break;
    case S_TYPE:
      p.type = b; p.idx = 0;
      p.state = p.len ? S_PAYLOAD : S_CRC;
      break;
    case S_PAYLOAD:
      p.buf[p.idx++] = b;
      if (p.idx >= p.len) p.state = S_CRC;
      break;
    case S_CRC: {
      p.state = S_START;
      uint8_t tmp[FRAME_MAX_PAYLOAD + 2];
      tmp[0] = p.len; tmp[1] = p.type;
      memcpy(tmp + 2, p.buf, p.len);
      bool ok = (crc8(tmp, (size_t)p.len + 2) == b);
      if (!ok) crcFail++;
      return ok;
    }
  }
  return false;
}

// ---------------- Act 5 encoding (from the lecture) ----------------
size_t pack_reading(const reading_t *r, uint8_t *out) {
  int16_t  t = (int16_t) lroundf(r->temp_c   * 100.0f);  // 0.01 degC
  uint16_t h = (uint16_t)lroundf(r->rh_pct   * 100.0f);  // 0.01 %
  uint16_t m = (uint16_t)lroundf(r->soil_pct * 10.0f);   // 0.1 %
  size_t n = 0;
  out[n++] = 0x0C;                       // length: type + 11 data bytes
  out[n++] = 0xFF;                       // AD type: manufacturer data
  out[n++] = 0xFF; out[n++] = 0xFF;      // company 0xFFFF: testing only
  out[n++] = r->seq;
  out[n++] = t & 0xFF; out[n++] = (t >> 8) & 0xFF;   // low byte first
  out[n++] = h & 0xFF; out[n++] = h >> 8;
  out[n++] = m & 0xFF; out[n++] = m >> 8;
  out[n++] = r->batt_mv & 0xFF; out[n++] = r->batt_mv >> 8;
  return n;                              // 13
}

// ---------------- BLE ----------------
BLEAdvertising *adv;
static bool adv_started = false;

void advertise(const uint8_t *msd, size_t n) {
  if (adv_started) adv->stop();          // load the new payload cleanly
  BLEAdvertisementData d;

#if PAYLOAD_BYTES == 25
  d.setFlags(0x06);                      // 02 01 06
  d.setName("NODE-07");                  // 08 09 4E 4F 44 45 2D 30 37
  d.addData(String((const char *)msd, n));
#endif
  // PAYLOAD_BYTES == 0: add nothing, so the packet carries no data

  adv->setAdvertisementData(d);
  adv->start();
  adv_started = true;
}

// ---------------- Self-test mode, switched from the serial monitor ----------------
// 1 = advertise a fixed test reading and ignore the STM32; 0 = normal operation.
// This is only the value at power-up; type 1 or 0 in the serial monitor to change it.
#define SELF_TEST_AT_BOOT 0
static bool     selfTest      = SELF_TEST_AT_BOOT;
static bool     ignoredWarned = false;
static uint32_t sentCount     = 0;

// pack -> advertise -> flash the LED -> report on the serial monitor
static void send_reading(const reading_t *r, const char *tag) {
  uint8_t msd[13];
  size_t n = pack_reading(r, msd);
  advertise(msd, n);
  sentCount++;

  LED_SET(0, 30, 0);                                   // green: sent
  ledOffAt = millis() + 100;

Serial.printf("A: settings: interval=%d units (%.1f ms), power=%s, payload=%d bytes\n",
                ADV_INTERVAL_UNITS, ADV_INTERVAL_UNITS * 0.625f,
                (TX_POWER == ESP_PWR_LVL_P9) ? "+9 dBm" : "0 dBm",
                PAYLOAD_BYTES);

  Serial.printf("A: SENT #%lu [%s] seq=%u  t=%.2f C  rh=%.2f %%  soil=%.1f %%  batt=%u mV\n",
                (unsigned long)sentCount, tag, r->seq, r->temp_c, r->rh_pct,
                r->soil_pct, (unsigned)r->batt_mv);
  Serial.print("   bytes:");
  for (size_t i = 0; i < n; i++) Serial.printf(" %02X", msd[i]);
  Serial.println();
}

static void send_test_reading() {
  reading_t t = {21.37f, 48.20f, 31.5f, 3712, 0};      // seq 0, the lecture's example values
  send_reading(&t, "self-test");
}

// reads '1' / '0' typed in the serial monitor (newlines and other keys are ignored)
static void handle_serial_command() {
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '1') {
      if (selfTest) { Serial.println("A: SELF_TEST is already 1"); continue; }
      selfTest = true;
      ignoredWarned = false;
      Serial.println("A: SELF_TEST = 1 (advertising the fixed test reading, STM32 frames ignored)");
      send_test_reading();
    } else if (c == '0') {
      if (!selfTest) { Serial.println("A: SELF_TEST is already 0"); continue; }
      selfTest = false;
      if (adv_started) { adv->stop(); adv_started = false; }
      Serial.println("A: SELF_TEST = 0 (test packet stopped, waiting for readings from the STM32)");
    }
  }
}

void setup() {
  Serial.begin(115200);                                // debug to the PC
  delay(1500);                                         // let the PC's serial monitor attach (USB CDC)
  Serial1.begin(115200, SERIAL_8N1, PIN_RX, PIN_TX);   // from the STM32
  Serial.println("A: starting. Type 1 = SELF_TEST on, 0 = SELF_TEST off");

  BLEDevice::init("NODE-07");
  BLEDevice::setPower(TX_POWER, ESP_BLE_PWR_TYPE_ADV);
  BLEDevice::setPower(TX_POWER, ESP_BLE_PWR_TYPE_DEFAULT);

  adv = BLEDevice::getAdvertising();
  // Act 4: nobody connects. The constant depends on the BLE backend in the core:
#ifdef BLE_GAP_CONN_MODE_NON
  adv->setAdvertisementType(BLE_GAP_CONN_MODE_NON);    // NimBLE backend
#else
  adv->setAdvertisementType(ADV_TYPE_NONCONN_IND);     // Bluedroid backend
#endif
  adv->setMinInterval(ADV_INTERVAL_UNITS);             // Act 3: count of 0.625 ms
  adv->setMaxInterval(ADV_INTERVAL_UNITS);

  Serial.printf("A: SELF_TEST = %d at boot\n", selfTest ? 1 : 0);
  if (selfTest) send_test_reading();
}

void loop() {
  // turn the LED off again 100 ms after a flash (non-blocking)
  if (ledOffAt && millis() >= ledOffAt) { LED_SET(0, 0, 0); ledOffAt = 0; }

  handle_serial_command();

  static uint32_t lastStatus = 0;
  if (millis() - lastStatus >= 2000) {
    lastStatus = millis();
    Serial.printf("A: alive | STM32 uart: bytes=%lu frames ok=%lu crc fail=%lu | sent=%lu | SELF_TEST=%d\n",
                  (unsigned long)rxBytes, (unsigned long)framesOk, (unsigned long)crcFail,
                  (unsigned long)sentCount, selfTest ? 1 : 0);
  }

  while (Serial1.available()) {
    uint8_t b = (uint8_t)Serial1.read();
    rxBytes++;
    if (parser_feed(parser, b) &&
        parser.type == MSG_READING &&
        parser.len == sizeof(reading_t)) {
      framesOk++;
      if (selfTest) {                                  // test mode: do not touch the radio
        if (!ignoredWarned) {
          Serial.println("A: frames from the STM32 are being ignored while SELF_TEST = 1");
          ignoredWarned = true;
        }
        continue;
      }
      reading_t r;
      memcpy(&r, parser.buf, sizeof r);
      send_reading(&r, "STM32");
    }
  }
}
