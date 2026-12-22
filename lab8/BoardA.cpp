#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLE2902.h>          // core 3.x: the CCCD. In core 4.0 it is created automatically.
#include <math.h>
#include <string.h>
#include <Preferences.h>   // persists the last counter across power loss
#include "aes_cmac.h"
// ---------------- Wiring ----------------
#define PIN_RX 18
#define PIN_TX 17

// ---------------- Settings ----------------
#define DEVICE_NAME        "NODE-07"
#define ADV_INTERVAL_UNITS 160            // 160 x 0.625 ms = 100 ms
#define TX_POWER           ESP_PWR_LVL_N0 // 0 dBm
#define NOTIFY_ESS         0              // Lab 7C: only the Reading characteristic is notified
#define BLACKOUT_MS        10000          // length of the simulated tin shield
#define LOCKOUT_MS         25000          // after a blackout, ignore x / y for this long

// Custom 128-bit UUIDs
#define UUID_LINK_SVC "a8d17b23-cb47-43fc-b4b1-5e1534bdc5ef"
#define UUID_READING  "5dc5e397-6ff2-4838-8e23-a72ea15bb0ee"
#define UUID_INTERVAL "c570deea-e78c-4f56-a310-71cfa56656ff"
#define UUID_ACK      "d911ef0c-d129-4e78-aebc-d5b231ac9dde"
#define UUID_SOIL     "bbda2e2b-8e65-429c-a991-b7459723b94f"

// ---------------- Status LED ----------------
#ifdef RGB_BUILTIN
  #define LED_SET(r, g, b) neopixelWrite(RGB_BUILTIN, (r), (g), (b))
#else
  #define LED_SET(r, g, b) ((void)0)
#endif
static uint32_t ledOffAt = 0;

// ---------------- Frame definitions (shared with STM32) ----------------
#define FRAME_START       0xA5
#define MSG_READING       0x01
#define MSG_ACK           0x05
#define MSG_RESEND        0x06
#define FRAME_MAX_PAYLOAD 32


//part c
#define CMD_TYPE_SET_INTERVAL 0x21

typedef struct __attribute__((packed)) {
    uint8_t  type;
    uint32_t ctr;
    uint16_t arg;
    uint8_t  tag[4];
} cmd_t;

static Preferences prefs;
static uint32_t    g_last_ctr = 0;

typedef struct __attribute__((packed)) {
  float    temp_c;
  float    rh_pct;
  float    soil_pct;
  uint16_t batt_mv;
  uint16_t seq;
} reading_t;                       // 16 bytes, same layout on the STM32

enum { S_START, S_LEN, S_TYPE, S_PAYLOAD, S_CRC };
struct Parser {
  uint8_t state = S_START;
  uint8_t len = 0, type = 0, idx = 0;
  uint8_t buf[FRAME_MAX_PAYLOAD];
};
static Parser parser;
static uint32_t rxBytes = 0, framesOk = 0, crcFail = 0;

// ---------------- GATT objects and flags shared with the BLE task ----------------
static BLEServer         *srv = nullptr;
static BLEAdvertising    *adv = nullptr;
static BLECharacteristic *chrTemp = nullptr, *chrHum = nullptr, *chrSoil = nullptr, *chrBatt = nullptr;
static BLECharacteristic *chrReading = nullptr, *chrInterval = nullptr, *chrAck = nullptr;

static volatile bool     connected = false;
static volatile bool     evConnect = false, evDisconnect = false;
static volatile uint32_t evConnectMs = 0, evDisconnectMs = 0;
static volatile bool     pendInterval = false, pendAck = false;
static volatile uint16_t newInterval = 3600, newAck = 0;
static bool     adv_started = false;
static bool     bleUp = false;              // false while the radio is switched off (silent blackout)
static uint32_t sentCount = 0;
static uint16_t lastServedSeq = 0;

// ---- blackout (simulated tin shield) ----
static volatile bool blackout = false;
static bool          silentMode = false;
static uint32_t      blackoutEnd = 0, lockUntil = 0;

static uint8_t crc8(const uint8_t *d, size_t n) {
  uint8_t c = 0;
  while (n--) {
    c ^= *d++;
    for (int i = 0; i < 8; i++)
      c = (c & 0x80) ? (uint8_t)((c << 1) ^ 0x07) : (uint8_t)(c << 1);
  }
  return c;
}

static void frame_send(uint8_t type, const void *payload, uint8_t len) {
  uint8_t f[FRAME_MAX_PAYLOAD + 4];
  f[0] = FRAME_START; f[1] = len; f[2] = type;
  memcpy(&f[3], payload, len);
  f[3 + len] = crc8(&f[1], (size_t)len + 2);
  Serial1.write(f, (size_t)len + 4);
}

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

static bool tag_equal(const uint8_t *a, const uint8_t *b, int n) {
  uint8_t d = 0;
  for (int i = 0; i < n; i++) d |= a[i] ^ b[i];   // no early exit: constant time
  return d == 0;
}
// ---- NEW (Lab 8c): shared per-device key (must match the STM32 exactly) ----
static const uint8_t k_dev[16] = {
    0x2b,0x7e,0x15,0x16,0x28,0xae,0xd2,0xa6,
    0xab,0xf7,0x15,0x88,0x09,0xcf,0x4f,0x3c
};

// Returns 0 = ok, 1 = replay/old counter, 2 = bad tag
static int cmd_verify(const cmd_t *c) {
  if (c->ctr <= g_last_ctr) return 1;             // check 1: counter must be strictly newer

  uint8_t mac[16];
  aes_cmac(k_dev, (const uint8_t *)c, 7, mac);    // CMAC over type+ctr+arg
  if (!tag_equal(mac, c->tag, 4)) return 2;        // check 2: tag must match

  g_last_ctr = c->ctr;                             // check 3: only now, store...
  prefs.putUInt("last_ctr", g_last_ctr);           // ...persisted to flash, survives reset
  return 0;                                        // ...then the caller may act
} 

// ---------------- Lab 6 advertisement (unchanged encoding) ----------------
static size_t pack_adv(const reading_t *r, uint8_t *out) {
  int16_t  t = (int16_t) lroundf(r->temp_c   * 100.0f);
  uint16_t h = (uint16_t)lroundf(r->rh_pct   * 100.0f);
  uint16_t m = (uint16_t)lroundf(r->soil_pct * 10.0f);
  size_t n = 0;
  out[n++] = 0x0C; out[n++] = 0xFF; out[n++] = 0xFF; out[n++] = 0xFF;
  out[n++] = (uint8_t)(r->seq & 0xFF);
  out[n++] = t & 0xFF;  out[n++] = (t >> 8) & 0xFF;
  out[n++] = h & 0xFF;  out[n++] = h >> 8;
  out[n++] = m & 0xFF;  out[n++] = m >> 8;
  out[n++] = r->batt_mv & 0xFF; out[n++] = r->batt_mv >> 8;
  return n;
}

static void advertise(const uint8_t *msd, size_t n) {
  if (adv_started) adv->stop();
  BLEAdvertisementData d;
  d.setFlags(0x06);
  d.setName(DEVICE_NAME);
  d.addData(String((const char *)msd, n));
  adv->setAdvertisementData(d);
  adv->start();
  adv_started = true;
}

// ---------------- GATT values ----------------
static void pack_reading_chr(const reading_t *r, uint8_t *v) {
  int16_t  t = (int16_t) lroundf(r->temp_c   * 100.0f);
  uint16_t h = (uint16_t)lroundf(r->rh_pct   * 100.0f);
  uint16_t m = (uint16_t)lroundf(r->soil_pct * 10.0f);
  v[0] = r->seq & 0xFF;  v[1] = r->seq >> 8;
  v[2] = t & 0xFF;       v[3] = (t >> 8) & 0xFF;
  v[4] = h & 0xFF;       v[5] = h >> 8;
  v[6] = m & 0xFF;       v[7] = m >> 8;
  v[8] = r->batt_mv & 0xFF; v[9] = r->batt_mv >> 8;
}

static void update_values(const reading_t *r, bool notifyNow) {
  uint8_t rv[10];
  pack_reading_chr(r, rv);
  chrReading->setValue(rv, 10);
  if (notifyNow && connected) chrReading->notify();      // FIRST: this is the one that gets timed

  int16_t  t = (int16_t) lroundf(r->temp_c   * 100.0f);
  uint16_t h = (uint16_t)lroundf(r->rh_pct   * 100.0f);
  uint16_t m = (uint16_t)lroundf(r->soil_pct * 10.0f);
  int pct = ((int)r->batt_mv - 3000) * 100 / 1200;
  if (pct < 0) pct = 0;
  if (pct > 100) pct = 100;
  uint8_t tv[2] = { (uint8_t)(t & 0xFF), (uint8_t)((t >> 8) & 0xFF) };
  uint8_t hv[2] = { (uint8_t)(h & 0xFF), (uint8_t)(h >> 8) };
  uint8_t mv[2] = { (uint8_t)(m & 0xFF), (uint8_t)(m >> 8) };
  uint8_t bv[1] = { (uint8_t)pct };
  chrTemp->setValue(tv, 2);
  chrHum->setValue(hv, 2);
  chrSoil->setValue(mv, 2);
  chrBatt->setValue(bv, 1);
#if NOTIFY_ESS
  if (notifyNow && connected) {
    chrTemp->notify(); chrHum->notify(); chrSoil->notify(); chrBatt->notify();
  }
#endif
}

// ---------------- BLE callbacks: they only set flags ----------------
class NodeCallbacks : public BLEServerCallbacks {
  void onConnect(BLEServer *s)    { connected = true;  evConnectMs = millis();    evConnect = true; }
  void onDisconnect(BLEServer *s) { connected = false; evDisconnectMs = millis(); evDisconnect = true;
                                    if (!blackout) s->startAdvertising(); }   // NOT during a blackout
};

/* class WriteCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic *c) {
    uint8_t *d = c->getData();
    size_t   n = c->getLength();
    if (n < 2) return;
    uint16_t v = (uint16_t)(d[0] | (d[1] << 8));
    if (c == chrInterval)      { newInterval = v; pendInterval = true; }
    else if (c == chrAck)      { newAck      = v; pendAck      = true; }
  }
}; */
class WriteCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic *c) {
    uint8_t *d = c->getData();
    size_t   n = c->getLength();

    if (c == chrInterval) {
      if (n != sizeof(cmd_t)) {
        Serial.printf("A: SECURE CMD REFUSED: wrong length (%u bytes)\n", (unsigned)n);
        return;
      }
      cmd_t cmd;
      memcpy(&cmd, d, sizeof cmd);                 // copy out: avoids alignment issues
      int r = cmd_verify(&cmd);
      if (r == 0) {
        newInterval  = cmd.arg;
        pendInterval = true;
        Serial.printf("A: SECURE CMD ACCEPTED: ctr=%lu, interval=%u s\n",
                      (unsigned long)cmd.ctr, (unsigned)cmd.arg);
      } else if (r == 1) {
        Serial.printf("A: SECURE CMD REFUSED: ctr=%lu not newer than last=%lu (replay/old)\n",
                      (unsigned long)cmd.ctr, (unsigned long)g_last_ctr);
      } else {
        Serial.printf("A: SECURE CMD REFUSED: ctr=%lu, tag mismatch (forged/damaged)\n",
                      (unsigned long)cmd.ctr);
      }
    } else if (c == chrAck) {
      if (n < 2) return;
      newAck = (uint16_t)(d[0] | (d[1] << 8));
      pendAck = true;
    }
  }
};
// ---------------- Bluetooth on / off (the radio part of setup) ----------------
static void ble_start() {
  BLEDevice::init(DEVICE_NAME);
  BLEDevice::setPower(TX_POWER, ESP_BLE_PWR_TYPE_ADV);
  BLEDevice::setPower(TX_POWER, ESP_BLE_PWR_TYPE_DEFAULT);

  srv = BLEDevice::createServer();
  srv->setCallbacks(new NodeCallbacks());
  WriteCallbacks *wcb = new WriteCallbacks();

  const uint32_t RN = BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_NOTIFY;

  // --- Environmental Sensing 0x181A ---
  BLEService *ess = srv->createService(BLEUUID((uint16_t)0x181A));
  chrTemp = ess->createCharacteristic(BLEUUID((uint16_t)0x2A6E), RN);
  chrTemp->addDescriptor(new BLE2902());
  chrHum  = ess->createCharacteristic(BLEUUID((uint16_t)0x2A6F), RN);
  chrHum->addDescriptor(new BLE2902());
  chrSoil = ess->createCharacteristic(BLEUUID(UUID_SOIL), RN);
  chrSoil->addDescriptor(new BLE2902());
  ess->start();

  // --- Battery 0x180F ---
  BLEService *bat = srv->createService(BLEUUID((uint16_t)0x180F));
  chrBatt = bat->createCharacteristic(BLEUUID((uint16_t)0x2A19), RN);
  chrBatt->addDescriptor(new BLE2902());
  bat->start();

  // --- ADA link (custom): what the gateway uses ---
  BLEService *lnk = srv->createService(BLEUUID(UUID_LINK_SVC));
  chrReading = lnk->createCharacteristic(BLEUUID(UUID_READING), RN);
  chrReading->addDescriptor(new BLE2902());
  chrInterval = lnk->createCharacteristic(BLEUUID(UUID_INTERVAL),
      BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_NOTIFY);
  chrInterval->addDescriptor(new BLE2902());
  chrInterval->setCallbacks(wcb);
  chrAck = lnk->createCharacteristic(BLEUUID(UUID_ACK),
      BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR);
  chrAck->setCallbacks(wcb);
  lnk->start();

  reading_t t0 = {21.37f, 48.20f, 31.5f, 3712, 0};
  update_values(&t0, false);
  uint8_t iv[2] = { (uint8_t)(newInterval & 0xFF), (uint8_t)(newInterval >> 8) };
  chrInterval->setValue(iv, 2);

  adv = BLEDevice::getAdvertising();
  adv_started = false;
#ifdef BLE_GAP_CONN_MODE_UND
  adv->setAdvertisementType(BLE_GAP_CONN_MODE_UND);
#else
  adv->setAdvertisementType(ADV_TYPE_IND);
#endif
  adv->setMinInterval(ADV_INTERVAL_UNITS);
  adv->setMaxInterval(ADV_INTERVAL_UNITS);
  uint8_t msd[13];
  advertise(msd, pack_adv(&t0, msd));
  bleUp = true;
}

// Radio OFF with no goodbye: the other side only finds out when its supervision timeout runs out
static void ble_stop() {
  bleUp = false;
  connected = false;
  adv_started = false;
  BLEDevice::deinit(false);
  srv = nullptr;  adv = nullptr;
  chrTemp = chrHum = chrSoil = chrBatt = nullptr;
  chrReading = chrInterval = chrAck = nullptr;
}

static void start_blackout(bool silent) {
  blackout    = true;                         // set FIRST: the disconnect callback checks it
  silentMode  = silent;
  blackoutEnd = millis() + BLACKOUT_MS;
  Serial.printf("A: BLACKOUT start (%s) at %lu ms, last served seq=%u\n",
                silent ? "SILENT: radio off, no goodbye" : "CLEAN: link closed politely",
                (unsigned long)millis(), (unsigned)lastServedSeq);
  if (silent) {
    ble_stop();
  } else {
    adv->stop();
    adv_started = false;
    if (connected) srv->disconnect(srv->getConnId());
  }
}

static void end_blackout() {
  if (silentMode) ble_start();
  else { adv->start(); adv_started = true; }
  blackout  = false;
  lockUntil = millis() + LOCKOUT_MS;
  Serial.printf("A: BLACKOUT end at %lu ms, radio on, advertising again\n", (unsigned long)millis());
}

void setup() {
  Serial.begin(115200);
  delay(1500);
  Serial1.begin(115200, SERIAL_8N1, PIN_RX, PIN_TX);
  Serial.println("A: starting (Lab 7C node). Type y = silent blackout (tin-like), x = clean blackout");
  prefs.begin("cmdauth", false);
  g_last_ctr = prefs.getUInt("last_ctr", 0);
  Serial.printf("A: loaded last accepted counter from flash: %lu\n", (unsigned long)g_last_ctr);
  ble_start();
  Serial.println("A: advertising ADV_IND as NODE-07, GATT table ready");
}

void loop() {
  if (ledOffAt && millis() >= ledOffAt) { LED_SET(0, 0, 0); ledOffAt = 0; }

  // ---------- blackout commands ----------
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c != 'x' && c != 'y') continue;
    if (blackout) continue;                                       // one at a time
    int32_t wait = (int32_t)(lockUntil - millis());
    if (wait > 0) { Serial.printf("A: ignored, wait %ld s\n", (long)(wait / 1000 + 1)); continue; }
    start_blackout(c == 'y');
  }
  if (blackout && (int32_t)(millis() - blackoutEnd) >= 0) end_blackout();

  // events reported from the loop, never inside the BLE callbacks
  if (evConnect)    { evConnect = false;    Serial.printf("A: CONNECTED at %lu ms\n",    (unsigned long)evConnectMs); }
  if (evDisconnect) { evDisconnect = false; Serial.printf("A: DISCONNECTED at %lu ms\n", (unsigned long)evDisconnectMs); }

  // the gateway wrote a new sample interval
  if (pendInterval && bleUp) {
    pendInterval = false;
    uint16_t v = newInterval;
    uint8_t b[2] = { (uint8_t)(v & 0xFF), (uint8_t)(v >> 8) };
    chrInterval->setValue(b, 2);
    if (connected) chrInterval->notify();
    Serial.printf("A: sample interval written = %u s, reported back\n", (unsigned)v);
  }

  // the gateway's acknowledgement arrived over the air: hand it to the STM32
  if (pendAck) {
    pendAck = false;
    uint16_t v = newAck;
    frame_send(MSG_ACK, &v, 2);
    Serial.printf("A: ack upto=%u -> STM32\n", (unsigned)v);
  }

  static uint32_t lastStatus = 0;
  if (millis() - lastStatus >= 2000) {
    lastStatus = millis();
    Serial.printf("A: alive | connected=%d blackout=%d | STM32 uart: bytes=%lu ok=%lu crc fail=%lu | served=%lu\n",
                  connected ? 1 : 0, blackout ? 1 : 0, (unsigned long)rxBytes, (unsigned long)framesOk,
                  (unsigned long)crcFail, (unsigned long)sentCount);
  }

  while (Serial1.available()) {
    uint8_t b = (uint8_t)Serial1.read();
    rxBytes++;
    if (!parser_feed(parser, b)) continue;
    if (parser.len != sizeof(reading_t)) continue;
    if (parser.type != MSG_READING && parser.type != MSG_RESEND) continue;
    framesOk++;

    reading_t r;
    memcpy(&r, parser.buf, sizeof r);

    if (parser.type == MSG_RESEND) {                   // catch-up: old reading, Reading characteristic only
      if (bleUp) {
        uint8_t rv[10];
        pack_reading_chr(&r, rv);
        chrReading->setValue(rv, 10);
        if (connected) chrReading->notify();
      }
      Serial.printf("A: RESEND seq=%u (%s)\n", (unsigned)r.seq,
                    (bleUp && connected) ? "notified" : "NOT connected, dropped");
      continue;
    }

    lastServedSeq = r.seq;
    if (bleUp) {
      update_values(&r, true);                         // radio first: nothing slow before this
      if (!connected && !blackout) {                   // keep the Lab 6 advertisement fresh
        uint8_t msd[13];
        advertise(msd, pack_adv(&r, msd));
      }
    }
    sentCount++;
    LED_SET(0, 30, 0);
    ledOffAt = millis() + 100;
    Serial.printf("A: SERVED seq=%u t=%.2f C batt=%u mV (%s)\n",
                  (unsigned)r.seq, r.temp_c, (unsigned)r.batt_mv,
                  connected ? "notified" : (blackout ? "BLACKOUT, lost" : "advertised"));
  }
    // obey the sample interval: notify the reading every newInterval seconds
  static uint32_t lastPeriodic = 0;
  if (bleUp && connected && (millis() - lastPeriodic) >= (uint32_t)newInterval * 1000UL) {
    lastPeriodic = millis();
    chrReading->notify();
  }
}
