/*
 * Lecture 8 / Lab 7 - BOARD B: the gateway (GATT client, state machine)
 * Library: NimBLE-Arduino 2.x (same as your Lab 6 gateway)
 *
 * Wiring (unchanged from Lab 6):
 *         ESP32 GPIO18 (RX) <- STM32 PC6 (USART6_TX)
 *         ESP32 GPIO17 (TX) -> STM32 PC7 (USART6_RX)
 *         GND to GND
 *
 * State machine (Lecture 8, Act 9). Every failure leads to BACKOFF, BACKOFF leads to SCAN,
 * so the gateway can never get stuck, and it subscribes again on every connection:
 *
 *   SCAN -> CONNECTING -> DISCOVERING -> SUBSCRIBING -> STREAMING
 *     ^          |              |              |            |
 *     +-------- BACKOFF <-------+--------------+-- (link lost / any failure)
 *
 * Callbacks only set flags. connect(), discovery and writes are all called from loop().
 * (forwarding a notification to the STM32 with Serial1.write() is the one exception:
 *  it does not wait for the Bluetooth task, so it is safe and keeps the timing honest.)
 *
 * Frames (Lecture 5 format): [0xA5][len][type][payload][crc8]
 *    0x02 MSG_REPORT         B -> STM32   report_t (11 bytes)
 *    0x03 MSG_SET_INTERVAL   STM32 -> B   uint16 seconds: written to board A
 *    0x04 MSG_INTERVAL_ECHO  B -> STM32   uint16: board A reported the interval back
 *    0x05 MSG_ACK            STM32 -> B   uint16: written to board A's Ack characteristic
 *
 * USB serial monitor (115200): type 1..5 to choose the connection parameters you ask for
 *    1 = 15 ms, latency 0     2 = 30 ms, latency 0     3 = 100 ms, latency 0
 *    4 = 500 ms, latency 0    5 = 100 ms, latency 4
 * Applied on the next connect, and live (updateConnParams) if already connected.
 * The granted values are always read back and printed: use THOSE in your report.
 */
#include <NimBLEDevice.h>
#include <string.h>

#define PIN_RX 18
#define PIN_TX 17
#define FRAME_START       0xA5
#define FRAME_MAX_PAYLOAD 32
#define MSG_REPORT        0x02
#define MSG_SET_INTERVAL  0x03
#define MSG_INTERVAL_ECHO 0x04
#define MSG_ACK           0x05

#define NODE_NAME     "NODE-07"
#define UUID_LINK_SVC "a8d17b23-cb47-43fc-b4b1-5e1534bdc5ef"
#define UUID_READING  "5dc5e397-6ff2-4838-8e23-a72ea15bb0ee"
#define UUID_INTERVAL "c570deea-e78c-4f56-a310-71cfa56656ff"
#define UUID_ACK      "d911ef0c-d129-4e78-aebc-d5b231ac9dde"

#define BACKOFF_MS 1000

// Requested connection parameters. Interval in 1.25 ms units, timeout in 10 ms units.
struct ConnSet { uint16_t interval; uint16_t latency; const char *name; };
static const ConnSet SETS[] = {
  { 12, 0, "15 ms, latency 0"  },
  { 24, 0, "30 ms, latency 0"  },
  { 80, 0, "100 ms, latency 0" },
  {400, 0, "500 ms, latency 0" },
  { 80, 4, "100 ms, latency 4" },
};
#define CONN_TIMEOUT_UNITS 400            // 400 x 10 ms = 4 s. Must be > 2 x interval x (1 + latency)
static uint8_t setIdx = 1;                // default: 30 ms, latency 0

typedef struct __attribute__((packed)) {
  uint16_t seq;
  int16_t  temp_x100;
  uint16_t rh_x100;
  uint16_t soil_x10;
  uint16_t batt_mv;
  int8_t   rssi;
} report_t;                               // 11 bytes, same as the STM32

#ifdef RGB_BUILTIN
  #define LED_SET(r, g, b) neopixelWrite(RGB_BUILTIN, (r), (g), (b))
#else
  #define LED_SET(r, g, b) ((void)0)
#endif

// Types before the first function (Arduino auto-prototypes)
enum State { SCAN, CONNECTING, DISCOVERING, SUBSCRIBING, STREAMING, BACKOFF };
static const char *ST_NAME[] = { "SCAN", "CONNECTING", "DISCOVERING", "SUBSCRIBING", "STREAMING", "BACKOFF" };

enum { S_START, S_LEN, S_TYPE, S_PAYLOAD, S_CRC };
struct Parser {
  uint8_t state = S_START;
  uint8_t len = 0, type = 0, idx = 0;
  uint8_t buf[FRAME_MAX_PAYLOAD];
};

static State st = SCAN;
static uint32_t t0 = 0;                                   // BACKOFF start time

// Set by callbacks, read by loop()
static volatile bool     found = false, dropped = false;
static volatile bool     dropPrint = false;
static volatile uint32_t tDropMs = 0;
static volatile int      dropReason = 0;
static volatile bool     pendInterval = false, pendAck = false;
//static volatile uint16_t pendIntervalVal = 0, pendAckVal = 0;
static uint8_t            pendIntervalBuf[20];
static volatile uint8_t   pendIntervalLen = 0;
static volatile uint16_t  pendAckVal = 0;
static volatile bool     g_newReport = false;
static volatile uint32_t g_forwarded = 0, g_echoes = 0;
static volatile int8_t   g_rssi = 0;
static report_t          g_lastReport;

static NimBLEAddress target{};
static NimBLEClient *client = nullptr;
static NimBLERemoteCharacteristic *chrReading = nullptr, *chrInterval = nullptr, *chrAck = nullptr;
static Parser parser;
static uint32_t rxBytes = 0, framesOk = 0, crcFail = 0;
static uint32_t paramCheckAt = 0;
static uint32_t ledOffAt = 0;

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

static bool parser_feed(Parser &p, uint8_t b) {
  switch (p.state) {
    case S_START:
      if (b == FRAME_START) p.state = S_LEN;
      break;
    case S_LEN:
      if (b > FRAME_MAX_PAYLOAD) p.state = S_START;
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

// ---------------- Notifications from board A (run in the Bluetooth task) ----------------
// Reading characteristic: seq(2) temp(2) rh(2) soil(2) batt(2) = 10 bytes
static void onReadingNotify(NimBLERemoteCharacteristic *c, uint8_t *d, size_t n, bool isNotify) {
  if (n != 10) return;
  report_t r;
  r.seq       = le16(&d[0]);
  r.temp_x100 = (int16_t)le16(&d[2]);
  r.rh_x100   = le16(&d[4]);
  r.soil_x10  = le16(&d[6]);
  r.batt_mv   = le16(&d[8]);
  r.rssi      = g_rssi;                       // cached by loop(): never ask the stack from inside a callback
  frame_send(MSG_REPORT, &r, sizeof r);       // straight to the STM32, no delay before the timestamp
  g_lastReport = r;
  g_newReport = true;
  g_forwarded++;
}

// Interval characteristic: board A reports the value back
static void onIntervalNotify(NimBLERemoteCharacteristic *c, uint8_t *d, size_t n, bool isNotify) {
  if (n < 2) return;
  uint16_t v = le16(d);
  frame_send(MSG_INTERVAL_ECHO, &v, 2);
  g_echoes++;
}

// ---------------- Scan and client callbacks: they only set flags ----------------
class ScanCB : public NimBLEScanCallbacks {
  void onResult(const NimBLEAdvertisedDevice *dev) override {
    if (dev->isConnectable() && dev->getName() == NODE_NAME) {
      target = dev->getAddress();
      found = true;
    }
  }
};
static ScanCB scanCb;

class ClientCB : public NimBLEClientCallbacks {
  void onDisconnect(NimBLEClient *c, int reason) override {
    dropped = true;
    tDropMs = millis();
    dropReason = reason;
    dropPrint = true;
  }
};
static ClientCB clientCb;

// ---------------- Helpers ----------------
static void set_state(State s) {
  st = s;
  // Serial.printf("B: state -> %s\n", ST_NAME[s]); //PART A AND B
  Serial.printf("B: [%lu ms] state -> %s\n", (unsigned long)millis(), ST_NAME[s]);
}

static void go_backoff(const char *why) {
  Serial.printf("B: %s\n", why);
  chrReading = chrInterval = chrAck = nullptr;     // stale after a reconnect: discover again
  pendInterval = pendAck = false;
  if (client->isConnected()) client->disconnect();
  dropped = false;
  t0 = millis();
  set_state(BACKOFF);
}

static void start_scan() {
  found = false;
  NimBLEScan *scan = NimBLEDevice::getScan();
  scan->clearResults();
  scan->start(0, false);                           // 0 = scan until we stop it
}

static void log_request(const char *tag, const ConnSet &s) {
  float ms  = s.interval * 1.25f;
  float tmo = CONN_TIMEOUT_UNITS * 10.0f;
  float need = 2.0f * ms * (1 + s.latency);
  Serial.printf("B: %s interval=%.2f ms latency=%u timeout=%.0f ms | 2 x interval x (1+latency) = %.1f ms -> %s\n",
                tag, ms, (unsigned)s.latency, tmo, need, (tmo > need) ? "LEGAL" : "ILLEGAL");
}

static void print_granted() {
  NimBLEConnInfo ci = client->getConnInfo();
  float ms  = ci.getConnInterval() * 1.25f;
  float tmo = ci.getConnTimeout() * 10.0f;
  unsigned lat = ci.getConnLatency();
  float need = 2.0f * ms * (1 + lat);
  Serial.printf("B: GRANTED  interval=%.2f ms latency=%u timeout=%.0f ms | 2 x interval x (1+latency) = %.1f ms -> %s\n",
                ms, lat, tmo, need, (tmo > need) ? "LEGAL" : "ILLEGAL");
}

static void handle_serial_command() {
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c >= '1' && c <= '5') {
      setIdx = (uint8_t)(c - '1');
      const ConnSet &s = SETS[setIdx];
      log_request("REQUEST ", s);
      if (st == STREAMING && client->isConnected()) {
        client->updateConnParams(s.interval, s.interval, s.latency, CONN_TIMEOUT_UNITS);
        paramCheckAt = millis() + 1500;            // read back what was granted
      }
    }
  }
}

// Frames from the STM32 become pending flags; the BLE writes happen in loop()
static void uart_poll() {
  while (Serial1.available()) {
    uint8_t b = (uint8_t)Serial1.read();
    rxBytes++;
    if (!parser_feed(parser, b)) continue;
    framesOk++;
    /*if (parser.type == MSG_SET_INTERVAL && parser.len == 2) { pendIntervalVal = le16(parser.buf); pendInterval = true; }
    else if (parser.type == MSG_ACK && parser.len == 2)     { pendAckVal      = le16(parser.buf); pendAck      = true; } */
    if (parser.type == MSG_SET_INTERVAL && parser.len <= sizeof(pendIntervalBuf)) {
      memcpy(pendIntervalBuf, parser.buf, parser.len);
      pendIntervalLen = parser.len;
      pendInterval = true;
    }
    else if (parser.type == MSG_ACK && parser.len == 2)     { pendAckVal      = le16(parser.buf); pendAck      = true; }
  }
}

void setup() {
  Serial.begin(115200);
  delay(1500);
  Serial1.begin(115200, SERIAL_8N1, PIN_RX, PIN_TX);
  Serial.println("B: starting (Lab 7 gateway, GATT client)");
  Serial.println("B: keys 1..5 = 15/30/100/500 ms lat 0, 100 ms lat 4");

  NimBLEDevice::init("GATEWAY");
  client = NimBLEDevice::createClient();
  client->setClientCallbacks(&clientCb, false);
  client->setConnectTimeout(5000);                 // ms

  NimBLEScan *scan = NimBLEDevice::getScan();
  scan->setScanCallbacks(&scanCb, true);           // true = also report repeats
  scan->setActiveScan(false);
  scan->setInterval(160);
  scan->setWindow(158);

  log_request("REQUEST ", SETS[setIdx]);
  start_scan();
  set_state(SCAN);
}

void loop() {
  uart_poll();
  handle_serial_command();

  if (dropPrint) {
    dropPrint = false;
    Serial.printf("B: DISCONNECTED at %lu ms, reason=%d\n", (unsigned long)tDropMs, dropReason);
  }

  switch (st) {
    case SCAN:
      if (found) {
        found = false;
        NimBLEDevice::getScan()->stop();
        Serial.printf("B: found %s at %s\n", NODE_NAME, target.toString().c_str());
        set_state(CONNECTING);
      }
      break;

    case CONNECTING: {
      const ConnSet &s = SETS[setIdx];
      log_request("REQUEST ", s);
      client->setConnectionParams(s.interval, s.interval, s.latency, CONN_TIMEOUT_UNITS);
      if (client->connect(target)) {
        Serial.printf("B: CONNECTED at %lu ms\n", (unsigned long)millis());
        set_state(DISCOVERING);
      } else {
        go_backoff("connect failed");
      }
    } break;

    case DISCOVERING: {
      NimBLERemoteService *svc = client->getService(UUID_LINK_SVC);
      if (svc) {
        chrReading  = svc->getCharacteristic(UUID_READING);
        chrInterval = svc->getCharacteristic(UUID_INTERVAL);
        chrAck      = svc->getCharacteristic(UUID_ACK);
      }
      if (chrReading && chrInterval && chrAck) set_state(SUBSCRIBING);
      else go_backoff("discovery failed (service or characteristic missing)");
    } break;

    case SUBSCRIBING:
      // subscribe() writes 01 00 to the CCCD for us, on every new connection
      if (chrReading->subscribe(true, onReadingNotify) &&
          chrInterval->subscribe(true, onIntervalNotify)) {
        print_granted();
        set_state(STREAMING);
      } else {
        go_backoff("subscribe failed");
      }
      break;

    case STREAMING: {
      if (dropped || !client->isConnected()) { go_backoff("link lost"); break; }

      /*if (pendInterval) {                          // reverse path: write the sample interval to board A
        pendInterval = false;
        uint16_t v = pendIntervalVal;
        uint8_t b[2] = { (uint8_t)(v & 0xFF), (uint8_t)(v >> 8) };
        bool ok = chrInterval->writeValue(b, 2, true);          // write with response
        Serial.printf("B: write interval=%u s -> %s\n", (unsigned)v, ok ? "ok" : "FAILED");
      } */
      if (pendInterval) {                          // just relay the secure command, unmodified
        pendInterval = false;
        bool ok = chrInterval->writeValue(pendIntervalBuf, pendIntervalLen, true);
        Serial.printf("B: forwarded secure command (%u bytes) -> %s\n",
                      (unsigned)pendIntervalLen, ok ? "sent" : "FAILED");
      }
      if (pendAck) {                               // catch-up: tell board A what the STM32 has
        pendAck = false;
        uint16_t v = pendAckVal;
        uint8_t b[2] = { (uint8_t)(v & 0xFF), (uint8_t)(v >> 8) };
        chrAck->writeValue(b, 2, false);                        // write without response
      }

      static uint32_t lastRssi = 0;
      if (millis() - lastRssi >= 1000) { lastRssi = millis(); g_rssi = (int8_t)client->getRssi(); }

      if (paramCheckAt && millis() >= paramCheckAt) { paramCheckAt = 0; print_granted(); }
    } break;

    case BACKOFF:
      if (millis() - t0 > BACKOFF_MS) {
        start_scan();
        set_state(SCAN);
      }
      break;
  }

  if (g_newReport) {
    report_t r = g_lastReport;
    g_newReport = false;
    LED_SET(0, 0, 30);                             // blue: a reading arrived from board A
    ledOffAt = millis() + 100;
    int t = r.temp_x100;
    // Serial.printf("B: received seq=%u  t=%s%d.%02d C  rh=%u.%02u %%  soil=%u.%u %%  batt=%u mV  rssi=%d dBm\n",
    //               (unsigned)r.seq, (t < 0) ? "-" : "", abs(t) / 100, abs(t) % 100,
    //               (unsigned)(r.rh_x100 / 100), (unsigned)(r.rh_x100 % 100),
    //               (unsigned)(r.soil_x10 / 10), (unsigned)(r.soil_x10 % 10),
    //               (unsigned)r.batt_mv, (int)r.rssi);
    Serial.printf("B: [%lu ms] received seq=%u  t=%s%d.%02d C  rh=%u.%02u %%  soil=%u.%u %%  batt=%u mV  rssi=%d dBm\n",
                  (unsigned long)millis(),
                  (unsigned)r.seq, (t < 0) ? "-" : "", abs(t) / 100, abs(t) % 100,
                  (unsigned)(r.rh_x100 / 100), (unsigned)(r.rh_x100 % 100),
                  (unsigned)(r.soil_x10 / 10), (unsigned)(r.soil_x10 % 10),
                  (unsigned)r.batt_mv, (int)r.rssi);
  }
  if (ledOffAt && millis() >= ledOffAt) { LED_SET(0, 0, 0); ledOffAt = 0; }

  static uint32_t last = 0;
  if (millis() - last >= 2000) {
    last = millis();
    Serial.printf("B alive: state=%s forwarded=%lu echoes=%lu | STM32 uart: bytes=%lu ok=%lu crc fail=%lu\n",
                  ST_NAME[st], (unsigned long)g_forwarded, (unsigned long)g_echoes,
                  (unsigned long)rxBytes, (unsigned long)framesOk, (unsigned long)crcFail);
  }
  delay(1);
}
