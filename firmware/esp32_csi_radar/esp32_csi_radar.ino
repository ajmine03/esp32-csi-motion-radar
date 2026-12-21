/*
  ESP32 CSI Motion Radar - Firmware
  ---------------------------------
  Supports classic ESP32 (ESP32-D0WDQ6-V3), ESP32-C3, and ESP32-S3.

  Flow:
    1. Connects to a 2.4 GHz WiFi network configured in secrets.h.
    2. Laptop sends ~100 tiny UDP pings/sec to port 5000 through the router.
    3. Every packet received from the router triggers the WiFi CSI callback.
    4. Callback computes amplitude for up to 64 LLTF subcarriers and queues it.
    5. Main loop streams each frame (rssi, count, amplitudes...) back over UDP
       to the laptop on port 5001.

  Packet format (UDP payload):
    byte 0:       int8_t  rssi (dBm)
    byte 1:       uint8_t n    (number of subcarriers, <= 64)
    byte 2..2+n:  uint8_t amp[n]
*/

#include <WiFi.h>
#include <WiFiUdp.h>
#include "esp_wifi.h"
#include "secrets.h"

static const uint16_t LISTEN_PORT = 5000;  // Incoming UDP pings from laptop
static const uint16_t REPLY_PORT  = 5001;  // Outgoing CSI frames to laptop
static const uint8_t  MAX_SC      = 64;    // LLTF subcarrier cap

#define ENABLE_CSI 1
#define SCAN_NETWORKS 0  // Set to 1 to print visible 2.4 GHz networks on boot

typedef struct {
  int8_t  rssi;
  uint8_t n;
  uint8_t amp[MAX_SC];
} csi_frame_t;

static QueueHandle_t csiQueue = nullptr;
static uint8_t routerMac[6] = {0};
static volatile bool macReady = false;
static volatile uint32_t csiRaw = 0;
static volatile uint32_t csiCaptured = 0;
static volatile uint32_t csiDropped = 0;
static uint32_t udpRxCount = 0;
static uint32_t lastCsiSeen = 0;
static uint8_t  csiRearmTries = 0;
static unsigned long lastRxMs = 0;
static unsigned long lastCsiMs = 0;

static WiFiUDP udp;
static IPAddress laptopIP;
static bool haveLaptop = false;
static unsigned long lastStatsMs = 0;

// Runs in the WiFi driver task (not a hardware ISR): keep fast, non-blocking, and free of Serial/UDP I/O.
static void csi_cb(void* ctx, wifi_csi_info_t* info) {
  (void)ctx;
  csiRaw++;
  if (!info || !info->buf || !macReady || !csiQueue) return;
  if (memcmp(info->mac, routerMac, 6) != 0) return;

  csi_frame_t f;
  f.rssi = info->rx_ctrl.rssi;
  int pairs = info->len / 2;
  if (pairs > MAX_SC) pairs = MAX_SC;
  if (pairs <= 0) return;
  f.n = static_cast<uint8_t>(pairs);

  for (int i = 0; i < pairs; i++) {
    int im = info->buf[2 * i];      // ESP-IDF order: imaginary, then real
    int re = info->buf[2 * i + 1];
    float a = sqrtf(static_cast<float>(re * re + im * im));
    f.amp[i] = a > 255.0f ? 255 : static_cast<uint8_t>(a);
  }

  if (xQueueSend(csiQueue, &f, 0) == pdTRUE) {
    csiCaptured++;
  } else {
    csiDropped++;
  }
}

static void onWiFiEvent(WiFiEvent_t event, WiFiEventInfo_t info) {
  if (event == ARDUINO_EVENT_WIFI_STA_DISCONNECTED) {
    Serial.printf("\n[WiFi] Disconnected, reason=%d\n", info.wifi_sta_disconnected.reason);
  }
}

static void connectWiFi() {
  WiFi.onEvent(onWiFiEvent);
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);  // Disable modem sleep for steady CSI timing

#if SCAN_NETWORKS
  Serial.println("[WiFi] Scanning 2.4 GHz networks...");
  int found = WiFi.scanNetworks();
  Serial.printf("[WiFi] Found %d networks:\n", found);
  for (int i = 0; i < found; i++) {
    Serial.printf("  '%s'  ch%d  %d dBm\n",
                  WiFi.SSID(i).c_str(), WiFi.channel(i), WiFi.RSSI(i));
  }
  WiFi.scanDelete();
#endif

  Serial.printf("[WiFi] Connecting to '%s'", WIFI_SSID);
  // Negotiate 802.11b/g (no HT/A-MPDU) so the router keeps sending clean LLTF frames.
  esp_wifi_set_protocol(WIFI_IF_STA, WIFI_PROTOCOL_11B | WIFI_PROTOCOL_11G);
  WiFi.begin(WIFI_SSID, WIFI_PASS);

#ifdef CONFIG_IDF_TARGET_ESP32C3
  // Known ESP32-C3 SuperMini antenna quirk: full TX power can cause resets/drops.
  WiFi.setTxPower(WIFI_POWER_8_5dBm);
#endif

  unsigned long start = millis();
  while (WiFi.status() != WL_CONNECTED) {
    delay(300);
    Serial.print(".");
    if (millis() - start > 20000) {
      Serial.println("\n[WiFi] Still connecting, retrying...");
      WiFi.disconnect();
      delay(200);
      WiFi.begin(WIFI_SSID, WIFI_PASS);
      start = millis();
    }
  }

  memcpy(routerMac, WiFi.BSSID(), 6);
  macReady = true;
  esp_wifi_set_ps(WIFI_PS_NONE);  // Ensure modem sleep stays fully disabled

  Serial.printf("\n[WiFi] Connected! ESP32_IP=%s  ch=%d  RSSI=%d dBm\n",
                WiFi.localIP().toString().c_str(),
                WiFi.channel(),
                WiFi.RSSI());
  Serial.printf("[WiFi] Router BSSID=%02X:%02X:%02X:%02X:%02X:%02X\n",
                routerMac[0], routerMac[1], routerMac[2],
                routerMac[3], routerMac[4], routerMac[5]);
}

static void initCSI() {
#if ENABLE_CSI
  wifi_csi_config_t cfg = {};
  cfg.lltf_en = true;
  cfg.htltf_en = false;
  cfg.stbc_htltf2_en = false;
  cfg.ltf_merge_en = true;
  cfg.channel_filter_en = true;
  cfg.manu_scale = false;
  cfg.shift = 0;

  esp_err_t e1 = esp_wifi_set_csi_config(&cfg);
  esp_err_t e2 = esp_wifi_set_csi_rx_cb(csi_cb, nullptr);
  esp_err_t e3 = esp_wifi_set_csi(true);
  if (e1 || e2 || e3) {
    Serial.printf("[CSI] Init FAILED (%d, %d, %d)\n", e1, e2, e3);
  } else {
    Serial.println("[CSI] Enabled and listening on router BSSID.");
  }
#else
  Serial.println("[CSI] Disabled (ENABLE_CSI=0).");
#endif
}

void setup() {
  Serial.begin(115200);
  unsigned long t0 = millis();
  while (!Serial && millis() - t0 < 3000) delay(10);
  delay(200);

  Serial.println("\n=== ESP32 CSI Motion Radar ===");
  Serial.printf("[SYS] Chip=%s rev=%d cores=%d\n",
                ESP.getChipModel(), ESP.getChipRevision(), ESP.getChipCores());

  csiQueue = xQueueCreate(64, sizeof(csi_frame_t));
  if (!csiQueue) {
    Serial.println("[ERR] Failed to create CSI queue!");
    while (true) delay(1000);
  }

  connectWiFi();
  initCSI();

  udp.begin(LISTEN_PORT);
  Serial.printf("[UDP] Listening for pings on port %u, replying to port %u\n",
                LISTEN_PORT, REPLY_PORT);
  Serial.printf("[READY] Run: python3 laptop/wifi_radar_3d.py %s\n",
                WiFi.localIP().toString().c_str());
  lastStatsMs = millis();
}

void loop() {
  // Drain incoming ping packets and remember the laptop's IP address
  uint8_t tmp[32];
  while (udp.parsePacket() > 0) {
    udp.read(tmp, sizeof(tmp));
    udpRxCount++;
    lastRxMs = millis();
    IPAddress ip = udp.remoteIP();
    if (!haveLaptop || ip != laptopIP) {
      laptopIP = ip;
      haveLaptop = true;
      Serial.printf("[UDP] Streaming CSI to laptop %s:%u\n",
                    laptopIP.toString().c_str(), REPLY_PORT);
    }
  }

  // Forward up to 16 queued CSI frames per loop tick so WiFi/UDP stays responsive
  csi_frame_t f;
  int sent = 0;
  while (haveLaptop && sent < 16 && xQueueReceive(csiQueue, &f, 0) == pdTRUE) {
    udp.beginPacket(laptopIP, REPLY_PORT);
    udp.write(reinterpret_cast<const uint8_t*>(&f), 2 + f.n);
    udp.endPacket();
    sent++;
  }

  // Periodic health log every 5 seconds
  if (millis() - lastStatsMs >= 5000) {
    lastStatsMs = millis();
    Serial.printf("[STAT] IP=%s RSSI=%d udp_rx=%lu csi_raw=%lu csi_rx=%lu csi_drop=%lu laptop=%s\n",
                  WiFi.localIP().toString().c_str(),
                  WiFi.RSSI(),
                  static_cast<unsigned long>(udpRxCount),
                  static_cast<unsigned long>(csiRaw),
                  static_cast<unsigned long>(csiCaptured),
                  static_cast<unsigned long>(csiDropped),
                  haveLaptop ? laptopIP.toString().c_str() : "none");
  }

  // Track CSI progress; if UDP pings arrive but CSI stalls:
  //   try 1 (after 3s): re-arm CSI callback
  //   try 2 (after 3s more): hard restart to reset the WiFi PHY/CSI DMA engine
  if (csiCaptured != lastCsiSeen) {
    lastCsiSeen = csiCaptured;
    lastCsiMs = millis();
    csiRearmTries = 0;
  } else if (haveLaptop && (millis() - lastRxMs < 2000) && (millis() - lastCsiMs > 3000)) {
    csiRearmTries++;
    if (csiRearmTries == 1) {
      Serial.println("[WDG] CSI stalled while UDP alive, re-arming CSI...");
      esp_wifi_set_csi(false);
      initCSI();
      lastCsiMs = millis();
    } else {
      Serial.println("[WDG] CSI still stalled after re-arm, restarting ESP32 to reset PHY/DMA...");
      Serial.flush();
      delay(50);
      ESP.restart();
    }
  }

  // Watchdog: if streaming stalled (no UDP pings for >6s), refresh WiFi + CSI
  if (haveLaptop && lastRxMs > 0 && (millis() - lastRxMs > 6000)) {
    Serial.println("[WDG] UDP ping stall detected (>6s), refreshing WiFi + CSI...");
    macReady = false;
    WiFi.disconnect(false);
    delay(200);
    connectWiFi();
    initCSI();
    udp.begin(LISTEN_PORT);
    lastRxMs = millis();
  }

  // Auto-reconnect if WiFi drops
  if (WiFi.status() != WL_CONNECTED) {
    Serial.println("[WiFi] Connection lost, reconnecting...");
    macReady = false;
    WiFi.reconnect();
    unsigned long start = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - start < 15000) {
      delay(300);
    }
    if (WiFi.status() == WL_CONNECTED) {
      memcpy(routerMac, WiFi.BSSID(), 6);
      macReady = true;
      esp_wifi_set_ps(WIFI_PS_NONE);
      Serial.printf("[WiFi] Reconnected! ESP32_IP=%s RSSI=%d dBm\n",
                    WiFi.localIP().toString().c_str(), WiFi.RSSI());
    }
  }

  delay(1);
}
