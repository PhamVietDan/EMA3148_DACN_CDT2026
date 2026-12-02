// ESP-NOW transparent serial bridge, ESP32-C3 Super Mini, Arduino-ESP32 core 2.0.x or 3.x.
// One sketch for both boards; the role comes from the board's own MAC address:
//   DRONE board: UART (GPIO20 RX <- STM32 PC6, GPIO21 TX -> STM32 PC7, 460800 8N1) <-> radio
//   GCS board:   USB CDC to the PC (gcs.py)                                          <-> radio
// Bytes are forwarded unchanged in both directions, so the drone text protocol and gcs.py are untouched.
// Arduino IDE: Board "ESP32C3 Dev Module", "USB CDC On Boot: Enabled".
#include <Arduino.h>
#include <WiFi.h>
#include <esp_mac.h>
#include <esp_now.h>
#include <esp_idf_version.h>
#include <esp_wifi.h>

// Printed at boot by each board ("MAC ..."); the old TX sketch ran on the drone board.
const uint8_t MAC_DRONE[6] = {0xAC, 0xA7, 0x04, 0xBB, 0x71, 0x0C};
const uint8_t MAC_GCS[6] = {0xAC, 0xA7, 0x04, 0xBB, 0x1F, 0x30};

constexpr uint8_t CHANNEL = 11;  // both boards must match; 1 was busy (2026-10-29: 1817 packets lost in flight)
constexpr int8_t TX_POWER_QDBM = 34;  // 8.5 dBm; C3 Super Mini antennas often do better below max power
constexpr uint32_t FC_BAUD = 115200;  // = UART_LINK_BAUD in App/bsp/uart_link.h (115200 since the HC-05 change)
constexpr int FC_RX_PIN = 20;         // <- STM32 PC6 (USART6_TX)d
constexpr int FC_TX_PIN = 21;         // -> STM32 PC7 (USART6_RX)
// Never GPIO12-17 (internal flash) or GPIO18/19 (USB D-/D+) on the C3.

struct __attribute__((packed)) Header {
  uint8_t magic;
  uint8_t reserved;
  uint16_t seq;  // per direction; a retransmission keeps its seq so the receiver drops duplicates
};
constexpr uint8_t MAGIC = 0xD5;
constexpr size_t PACKET_MAX = 250;  // ESP-NOW v1 payload limit
constexpr size_t PAYLOAD_MAX = PACKET_MAX - sizeof(Header);

// Gathering: a T line (~190 B) arrives in ~4 ms at 460800 baud, so wait for a short quiet gap.
constexpr uint32_t GATHER_IDLE_US = 1000;
constexpr uint32_t GATHER_MAX_US = 10000;
constexpr uint32_t SEND_TIMEOUT_MS = 50;
// On top of the MAC-level retries of each esp_now_send. A "failed" send is often a lost ACK of a frame
// that did arrive (the receiver drops the duplicate by seq), so retrying generously costs little.
constexpr uint8_t MAX_TRIES = 10;
constexpr uint32_t STATS_PERIOD_MS = 2000;

bool isDrone;
Stream *port;
const uint8_t *peerMac;

// local port -> radio
uint8_t outRing[16384];  // power of two
uint32_t outHead, outTail;
uint32_t oldestUs, lastByteUs;
char lastQueuedChar = '\n';
uint8_t pkt[PACKET_MAX];
size_t pktLen;
uint8_t tries;
uint16_t txSeq;
bool inFlight;
uint32_t sentMs;
volatile bool sendDone, sendOk;

// radio -> local port
struct RxItem {
  uint8_t len;
  int8_t rssi;
  uint8_t data[PACKET_MAX];
};
QueueHandle_t rxQueue;
bool haveRxSeq;
uint16_t lastRxSeq;
char lastWrittenChar = '\n';

// counters for the MSG,LINK line
uint32_t lostIn, dupIn, droppedOut, overflowOut, rxQueueFull;
int8_t lastRssi;
uint32_t reported, lastStatsMs;

#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 5, 0)
void onSent(const esp_now_send_info_t *, esp_now_send_status_t status) {
#else
void onSent(const uint8_t *, esp_now_send_status_t status) {
#endif
  sendOk = status == ESP_NOW_SEND_SUCCESS;
  sendDone = true;
}

#if ESP_IDF_VERSION_MAJOR >= 5
void onReceive(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
  if (!info) return;
  const uint8_t *mac = info->src_addr;
  const int8_t rssi = info->rx_ctrl ? (int8_t)info->rx_ctrl->rssi : 0;
#else
void onReceive(const uint8_t *mac, const uint8_t *data, int len) {
  const int8_t rssi = 0;  // core 2.x does not pass RSSI here
#endif
  if (!mac || memcmp(mac, peerMac, 6) != 0 || len <= (int)sizeof(Header) || len > (int)PACKET_MAX) return;
  RxItem item;
  item.len = (uint8_t)len;
  item.rssi = rssi;
  memcpy(item.data, data, len);
  if (xQueueSend(rxQueue, &item, 0) != pdTRUE) ++rxQueueFull;
}

bool sameMac(const uint8_t *a, const uint8_t *b) { return memcmp(a, b, 6) == 0; }

void haltWithMessage(const char *text) {
  for (;;) {
    Serial.println(text);
    delay(2000);
  }
}

void startRadio() {
  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  esp_wifi_set_ps(WIFI_PS_NONE);  // modem sleep would add tens of ms of latency
  esp_wifi_set_channel(CHANNEL, WIFI_SECOND_CHAN_NONE);
  esp_wifi_set_max_tx_power(TX_POWER_QDBM);
  if (esp_now_init() != ESP_OK) haltWithMessage("MSG,LINK ERROR esp_now_init");
  esp_now_register_send_cb(onSent);
  esp_now_register_recv_cb(onReceive);
  esp_now_peer_info_t peer{};
  memcpy(peer.peer_addr, peerMac, 6);
  peer.channel = CHANNEL;
  peer.ifidx = WIFI_IF_STA;
  peer.encrypt = false;
  if (esp_now_add_peer(&peer) != ESP_OK) haltWithMessage("MSG,LINK ERROR add peer");
}

uint32_t outCount() { return outHead - outTail; }

void pushOut(const uint8_t *data, size_t len) {
  for (size_t i = 0; i < len; i++) {
    if (outCount() >= sizeof(outRing)) {
      ++overflowOut;  // radio slower than the port for too long: drop the newest bytes
      return;
    }
    if (outCount() == 0) oldestUs = micros();
    outRing[outHead++ & (sizeof(outRing) - 1)] = data[i];
    lastQueuedChar = (char)data[i];
  }
}

bool pollLocal() {
  uint8_t buf[256];
  bool any = false;
  int n;
  while ((n = port->available()) > 0) {
    n = port->readBytes(buf, min(n, (int)sizeof(buf)));
    if (n <= 0) break;
    pushOut(buf, n);
    lastByteUs = micros();
    any = true;
  }
  return any;
}

void buildPacket() {
  const uint32_t now = micros();
  const uint32_t count = outCount();
  if (count == 0) return;
  if (count < PAYLOAD_MAX && now - lastByteUs < GATHER_IDLE_US && now - oldestUs < GATHER_MAX_US) return;
  const size_t n = min<uint32_t>(count, PAYLOAD_MAX);
  Header h{MAGIC, 0, ++txSeq};
  memcpy(pkt, &h, sizeof(h));
  for (size_t i = 0; i < n; i++) pkt[sizeof(h) + i] = outRing[outTail++ & (sizeof(outRing) - 1)];
  pktLen = sizeof(h) + n;
  tries = 0;
  oldestUs = now;  // remaining bytes count as fresh for the next packet
}

void pumpRadioTx() {
  if (inFlight) {
    if (sendDone) {
      inFlight = false;
      if (sendOk) {
        pktLen = 0;
      } else if (++tries >= MAX_TRIES) {
        ++droppedOut;
        pktLen = 0;
      }
    } else if (millis() - sentMs > SEND_TIMEOUT_MS) {
      inFlight = false;  // callback never came: treat as a failed try
      if (++tries >= MAX_TRIES) {
        ++droppedOut;
        pktLen = 0;
      }
    }
    if (inFlight) return;
  }
  if (pktLen == 0) buildPacket();
  if (pktLen == 0) return;
  sendDone = false;
  if (esp_now_send(peerMac, pkt, pktLen) == ESP_OK) {
    inFlight = true;
    sentMs = millis();
  } else if (++tries >= MAX_TRIES) {
    ++droppedOut;
    pktLen = 0;
  }
}

bool pumpRadioRx() {
  RxItem item;
  bool any = false;
  while (xQueueReceive(rxQueue, &item, 0) == pdTRUE) {
    any = true;
    Header h;
    memcpy(&h, item.data, sizeof(h));
    if (h.magic != MAGIC) continue;
    lastRssi = item.rssi;
    if (haveRxSeq) {
      const uint16_t gap = (uint16_t)(h.seq - lastRxSeq);
      if (gap == 0) {
        ++dupIn;  // our ACK was lost and the peer resent it
        continue;
      }
      if (gap < 1000) lostIn += gap - 1;  // a large jump means the peer rebooted
    }
    haveRxSeq = true;
    lastRxSeq = h.seq;
    const size_t n = item.len - sizeof(h);
    port->write(item.data + sizeof(h), n);
    lastWrittenChar = (char)item.data[item.len - 1];
  }
  return any;
}

// Problems are reported as a MSG line toward the GCS, only at a line boundary so no data line is split.
void reportStats() {
  const uint32_t total = lostIn + dupIn + droppedOut + overflowOut + rxQueueFull;
  if (total == reported || millis() - lastStatsMs < STATS_PERIOD_MS) return;
  char line[160];
  const int n = snprintf(line, sizeof(line),
                         "MSG,LINK %s: rx lost %lu dup %lu qfull %lu | tx dropped %lu overflow %lu | rssi %d\r\n",
                         isDrone ? "drone" : "gcs", (unsigned long)lostIn, (unsigned long)dupIn,
                         (unsigned long)rxQueueFull, (unsigned long)droppedOut, (unsigned long)overflowOut,
                         lastRssi);
  if (n <= 0 || n >= (int)sizeof(line)) return;
  if (isDrone) {
    if (lastQueuedChar != '\n') return;
    pushOut((const uint8_t *)line, n);
  } else {
    if (lastWrittenChar != '\n') return;
    Serial.write((const uint8_t *)line, n);
  }
  reported = total;
  lastStatsMs = millis();
}

void setup() {
#if !ARDUINO_USB_CDC_ON_BOOT
#error "Tools > USB CDC On Boot: Enabled (Serial must be the C3's USB port)"
#endif
  Serial.setRxBufferSize(1024);
  Serial.begin(115200);
  Serial.setTxTimeoutMs(0);  // no PC listening: drop instead of blocking the bridge
  delay(500);

  uint8_t mac[6];
  esp_read_mac(mac, ESP_MAC_WIFI_STA);
  char macText[128];
  snprintf(macText, sizeof(macText), "MSG,LINK MAC %02X:%02X:%02X:%02X:%02X:%02X", mac[0], mac[1], mac[2], mac[3],
           mac[4], mac[5]);
  if (sameMac(mac, MAC_DRONE)) {
    isDrone = true;
    peerMac = MAC_GCS;
  } else if (sameMac(mac, MAC_GCS)) {
    isDrone = false;
    peerMac = MAC_DRONE;
  } else {
    haltWithMessage(strcat(macText, " unknown: put it in MAC_DRONE or MAC_GCS"));
  }

  rxQueue = xQueueCreate(32, sizeof(RxItem));
  if (isDrone) {
    Serial1.setRxBufferSize(8192);
    Serial1.begin(FC_BAUD, SERIAL_8N1, FC_RX_PIN, FC_TX_PIN);
    port = &Serial1;
  } else {
    port = &Serial;
  }
  startRadio();
  Serial.printf("%s, %s side ready, channel %u\r\n", macText, isDrone ? "drone" : "GCS", CHANNEL);
}

void loop() {
  const bool rx = pollLocal();
  pumpRadioTx();
  const bool radio = pumpRadioRx();
  reportStats();
  // Single-core C3: give the idle task a tick when there is nothing to move.
  if (!rx && !radio && !inFlight && outCount() == 0) vTaskDelay(1);
}
