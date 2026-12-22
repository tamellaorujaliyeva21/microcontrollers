/*
 * Lecture 7 / Lab 6a - BOARD B (gateway), NimBLE-Arduino 2.x version
 * Wiring: ESP32 GPIO18 (RX) <- STM32 PC6 (USART6_TX)
 *         ESP32 GPIO17 (TX) -> STM32 PC7 (USART6_RX)
 */
#include <NimBLEDevice.h>
#include <string.h>

#define PIN_RX 18
#define PIN_TX 17
#define FRAME_START 0xA5
#define MSG_REPORT  0x02

typedef struct __attribute__((packed)) {
  uint8_t  seq;
  int16_t  temp_x100;
  uint16_t rh_x100;
  uint16_t soil_x10;
  uint16_t batt_mv;
  int8_t   rssi;
} report_t;

#ifdef RGB_BUILTIN
  #define LED_SET(r, g, b) neopixelWrite(RGB_BUILTIN, (r), (g), (b))
#else
  #define LED_SET(r, g, b) ((void)0)
#endif

static report_t g_lastReport;
static volatile bool     g_newReport = false;
static volatile uint32_t g_forwarded = 0;
static volatile int      g_lastSeq   = -1;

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
  uint8_t f[40];
  f[0] = FRAME_START; f[1] = len; f[2] = type;
  memcpy(&f[3], payload, len);
  f[3 + len] = crc8(&f[1], (size_t)len + 2);
  Serial1.write(f, (size_t)len + 4);
}

static inline uint16_t le16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }

// p points at manufacturer data: company(2) + seq + temp(2) + rh(2) + soil(2) + batt(2)
static void forward_reading(const uint8_t *p, int rssi) {
  uint8_t seq = p[2];
  if ((int)seq == g_lastSeq) return;      // forward only the first time a seq is seen
  g_lastSeq = seq;

  report_t r;
  r.seq       = seq;
  r.temp_x100 = (int16_t)le16(&p[3]);
  r.rh_x100   = le16(&p[5]);
  r.soil_x10  = le16(&p[7]);
  r.batt_mv   = le16(&p[9]);
  r.rssi      = (int8_t)rssi;
  frame_send(MSG_REPORT, &r, sizeof r);
  g_lastReport = r;
  g_newReport = true;
  g_forwarded++;
}

static volatile uint32_t g_advSeen = 0, g_nodeSeen = 0, g_msdSeen = 0;

class ScanCB : public NimBLEScanCallbacks {
  void onResult(const NimBLEAdvertisedDevice* dev) override {
    g_advSeen++;
    auto pl = dev->getPayload();
    const uint8_t *d = pl.data();
    size_t len = pl.size();

    // Print the payload of NODE-07 only, at most once per second
    if (dev->getName() == "NODE-07") {
      g_nodeSeen++;
      static uint32_t lastPrint = 0;
      if (millis() - lastPrint > 1000) {
        lastPrint = millis();
        Serial.printf("B: NODE-07 payload (%u bytes):", (unsigned)len);
        for (size_t k = 0; k < len; k++) Serial.printf(" %02X", d[k]);
        Serial.println();
      }
    }

    size_t i = 0;
    while (i + 1 < len) {
      uint8_t l = d[i];
      if (l == 0 || i + 1 + l > len) break;
      if (l == 12 && d[i + 1] == 0xFF && d[i + 2] == 0xFF && d[i + 3] == 0xFF) {
        g_msdSeen++;
        forward_reading(&d[i + 2], dev->getRSSI());
        return;
      }
      i += 1 + l;
    }
  }
};
static ScanCB scanCb;

void setup() {
  Serial.begin(115200);
  delay(1500);
  Serial1.begin(115200, SERIAL_8N1, PIN_RX, PIN_TX);
  Serial.println("B: starting");

  NimBLEDevice::init("GATEWAY");
  NimBLEScan *scan = NimBLEDevice::getScan();
  scan->setScanCallbacks(&scanCb, true);   // true = also report duplicates
  scan->setActiveScan(false);              // passive
  scan->setDuplicateFilter(0);             // do not filter repeats in the controller
  scan->setInterval(160);                  // 160 x 0.625 ms = 100 ms
  scan->setWindow(158);                    // just under the interval
  scan->start(0, false);                   // 0 = scan forever
  Serial.println("B: scanning");
}

void loop() {
  static uint32_t last = 0, ledOffAt = 0;

  if (g_newReport) {
    report_t r = g_lastReport;
    g_newReport = false;
    LED_SET(0, 0, 30);
    ledOffAt = millis() + 100;
    int t = r.temp_x100;
    Serial.printf("B: received seq=%u  t=%s%d.%02d C  rh=%u.%02u %%  soil=%u.%u %%  batt=%u mV  rssi=%d dBm\n",
                  (unsigned)r.seq, (t < 0) ? "-" : "", abs(t) / 100, abs(t) % 100,
                  (unsigned)(r.rh_x100 / 100), (unsigned)(r.rh_x100 % 100),
                  (unsigned)(r.soil_x10 / 10), (unsigned)(r.soil_x10 % 10),
                  (unsigned)r.batt_mv, (int)r.rssi);
  }
  if (ledOffAt && millis() >= ledOffAt) { LED_SET(0, 0, 0); ledOffAt = 0; }

  if (millis() - last >= 1000) {
    last = millis();
    Serial.printf("B alive: forwarded=%lu lastSeq=%d advSeen=%lu nodeSeen=%lu msdSeen=%lu\n",
              (unsigned long)g_forwarded, (int)g_lastSeq,
              (unsigned long)g_advSeen, (unsigned long)g_nodeSeen,
              (unsigned long)g_msdSeen);
  }
  delay(10);
}
