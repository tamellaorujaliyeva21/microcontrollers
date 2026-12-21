/*
 * Lecture 7 / Lab 6a - BOARD B: the gateway (scanner / observer)
 * Board : ESP32-S3-DevKitC-1, arduino-esp32 3.x
 *
 * Job   : scan continuously (passive), pick out manufacturer data with
 *         company ID 0xFFFF, and return each NEW reading to the STM32 on
 *         Serial1 (USART6) as a MSG_REPORT frame, with the RSSI.
 *
 * Wiring: ESP32 GPIO18 (RX) <- STM32 PC6 (USART6_TX)
 *         ESP32 GPIO17 (TX) -> STM32 PC7 (USART6_RX)
 *         GND to GND
 *
 * UART frame (ASSUMED Lecture 5 format - keep identical to board A and STM32):
 *   [0xA5][len][type][payload (len bytes)][crc8]
 *   crc8 = poly 0x07, init 0x00, over len, type and payload.
 */
#include <BLEDevice.h>
#include <BLEScan.h>
#include <BLEAdvertisedDevice.h>
#include <string.h>

#define PIN_RX 18
#define PIN_TX 17

#define FRAME_START 0xA5
#define MSG_REPORT  0x02

// Report sent to the STM32 (10 bytes, same layout on the STM32)
typedef struct __attribute__((packed)) {
  uint8_t  seq;
  int16_t  temp_x100;   // 0.01 degC
  uint16_t rh_x100;     // 0.01 %
  uint16_t soil_x10;    // 0.1 %
  uint16_t batt_mv;     // mV
  int8_t   rssi;        // dBm
} report_t;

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

// Called for every advertising packet heard (3 per event, every event)
class AdvCB : public BLEAdvertisedDeviceCallbacks {
  void onResult(BLEAdvertisedDevice dev) override {
    if (!dev.haveManufacturerData()) return;

    auto md = dev.getManufacturerData();           // String (3.x) or std::string (2.x)
    const uint8_t *p = (const uint8_t *)md.c_str();
    size_t n = md.length();

    // company ID (2 bytes) + 9 reading bytes = 11; company 0xFFFF = ours
    if (n != 11 || p[0] != 0xFF || p[1] != 0xFF) return;

    // The same reading is heard many times (3 channels, repeated events).
    // Forward only the FIRST time a sequence number is seen: that is the
    // moment of discovery the STM32 times.
    static int lastSeq = -1;
    uint8_t seq = p[2];
    if (seq == lastSeq) return;
    lastSeq = seq;

    report_t r;
    r.seq       = seq;
    r.temp_x100 = (int16_t)le16(&p[3]);
    r.rh_x100   = le16(&p[5]);
    r.soil_x10  = le16(&p[7]);
    r.batt_mv   = le16(&p[9]);
    r.rssi      = (int8_t)dev.getRSSI();
    frame_send(MSG_REPORT, &r, sizeof r);
  }
};

static AdvCB cb;

void setup() {
  Serial1.begin(115200, SERIAL_8N1, PIN_RX, PIN_TX);   // to the STM32

  BLEDevice::init("GATEWAY");
  BLEScan *scan = BLEDevice::getScan();
  // true = report duplicates: the address never changes but the payload does.
  scan->setAdvertisedDeviceCallbacks(&cb, true);
  scan->setActiveScan(false);       // passive: we only listen
  scan->setInterval(100);           // ms
  scan->setWindow(100);             // window = interval: listening all the time
  scan->start(0, nullptr, false);   // duration 0 = scan forever
}

void loop() {
  delay(1000);                      // everything happens in the callback
}

/*
 * Method names follow arduino-esp32 3.x. If it will not compile, check the
 * signatures of onResult(), setAdvertisedDeviceCallbacks() and start()
 * against the BLE library in the installed core (Lecture 7, slide 93).
 */
