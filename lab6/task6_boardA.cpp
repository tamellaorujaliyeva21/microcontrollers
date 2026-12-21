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

// ---------------- Frame parser types ----------------
// Declared with typedef + pointer passing so the Arduino IDE's
// auto-generated prototypes compile correctly.
enum { S_START, S_LEN, S_TYPE, S_PAYLOAD, S_CRC };

typedef struct {
  uint8_t state;
  uint8_t len;
  uint8_t type;
  uint8_t idx;
  uint8_t buf[FRAME_MAX_PAYLOAD];
} Parser;

static Parser parser = { S_START, 0, 0, 0, {0} };

// ---------------- CRC-8 (poly 0x07, init 0x00) ----------------
static uint8_t crc8(const uint8_t *d, size_t n) {
  uint8_t c = 0;
  while (n--) {
    c ^= *d++;
    for (int i = 0; i < 8; i++)
      c = (c & 0x80) ? (uint8_t)((c << 1) ^ 0x07) : (uint8_t)(c << 1);
  }
  return c;
}

// returns true when a complete frame with a good CRC has arrived
static bool parser_feed(Parser *p, uint8_t b) {
  switch (p->state) {
    case S_START:
      if (b == FRAME_START) p->state = S_LEN;
      break;
    case S_LEN:
      if (b > FRAME_MAX_PAYLOAD) { p->state = S_START; }
      else { p->len = b; p->state = S_TYPE; }
      break;
    case S_TYPE:
      p->type = b; p->idx = 0;
      p->state = p->len ? S_PAYLOAD : S_CRC;
      break;
    case S_PAYLOAD:
      p->buf[p->idx++] = b;
      if (p->idx >= p->len) p->state = S_CRC;
      break;
    case S_CRC: {
      p->state = S_START;
      uint8_t tmp[FRAME_MAX_PAYLOAD + 2];
      tmp[0] = p->len; tmp[1] = p->type;
      memcpy(tmp + 2, p->buf, p->len);
      return crc8(tmp, (size_t)p->len + 2) == b;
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

// ---------------- Advertising type helper ----------------
// ADV_NONCONN_IND has the value 3 in the BLE spec / ESP-IDF enum. This
// converts to whatever parameter type setAdvertisementType() uses in your
// core (enum or plain integer), so the name of the constant doesn't matter.
struct AdvTypeNonConn {
  template <typename T> operator T() const { return (T)3; }
};

// ---------------- BLE ----------------
BLEAdvertising *adv;
static bool adv_started = false;

void advertise(const uint8_t *msd, size_t n) {
  if (adv_started) adv->stop();          // load the new payload cleanly
  BLEAdvertisementData d;
  d.setFlags(0x06);                      // 02 01 06
  d.setName("NODE-07");                  // 08 09 4E 4F 44 45 2D 30 37
  // String(ptr, len) keeps any 0x00 bytes (arduino-esp32 3.x).
  d.addData(String((const char *)msd, n));
  adv->setAdvertisementData(d);
  adv->start();
  adv_started = true;
}

void setup() {
  Serial1.begin(115200, SERIAL_8N1, PIN_RX, PIN_TX);   // from the STM32

  BLEDevice::init("NODE-07");
  BLEDevice::setPower(TX_POWER, ESP_BLE_PWR_TYPE_ADV);
  BLEDevice::setPower(TX_POWER, ESP_BLE_PWR_TYPE_DEFAULT);

  adv = BLEDevice::getAdvertising();
  adv->setAdvertisementType(AdvTypeNonConn());         // Act 4: nobody connects
  adv->setMinInterval(ADV_INTERVAL_UNITS);             // Act 3: count of 0.625 ms
  adv->setMaxInterval(ADV_INTERVAL_UNITS);
}

void loop() {
  while (Serial1.available()) {
    uint8_t b = (uint8_t)Serial1.read();
    if (parser_feed(&parser, b) &&
        parser.type == MSG_READING &&
        parser.len == sizeof(reading_t)) {
      reading_t r;
      memcpy(&r, parser.buf, sizeof r);
      uint8_t msd[13];
      size_t n = pack_reading(&r, msd);
      advertise(msd, n);
    }
  }
}
