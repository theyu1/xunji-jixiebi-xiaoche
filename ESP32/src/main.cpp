#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <DNSServer.h>
#include <Preferences.h>
#include <Adafruit_NeoPixel.h>
#include <stdlib.h>
#include <string.h>

#include "web_ui.h"
#include "mcd_twin.h"

/* ======================== 硬件与网络参数 ======================== */
static constexpr int      STM32_RX_PIN        = 18;      /* 接 STM32 PA2 (USART2_TX) */
static constexpr int      STM32_TX_PIN        = 17;      /* 接 STM32 PA3 (USART2_RX) */
static constexpr uint32_t STM32_BAUD          = 115200;

static constexpr int      RGB_LED_PIN         = 48;
static constexpr uint16_t RGB_LED_COUNT       = 1;
static constexpr uint8_t  RGB_LED_BRIGHTNESS  = 25;

static constexpr char     AP_SSID[]           = "AGV-CTRL";
static constexpr char     AP_PASS[]           = "12345678";
static const IPAddress    AP_IP(192, 168, 4, 1);
static const IPAddress    AP_MASK(255, 255, 255, 0);

static constexpr uint16_t DNS_PORT            = 53;
static constexpr uint16_t HTTP_PORT           = 80;

static constexpr uint32_t STM32_PING_MS       = 1000UL;
static constexpr uint32_t STM32_OFFLINE_MS    = 1500UL;
static constexpr size_t   RX_BUF_MAX          = 256;

static constexpr uint32_t MCD_STEP_MS         = 50UL;
static constexpr uint32_t MCD_RECONNECT_MS    = 2000UL;
static constexpr int32_t  MCD_CONN_TIMEOUT_MS = 120;

/* ======================== STM32 遥测状态 ======================== */
struct Stm32Status {
  bool     has_rx       = false;
  bool     online       = false;
  uint32_t last_rx_ms   = 0;
  int32_t  car_mode     = 1;
  int32_t  state        = 0;
  int32_t  can_switch   = 0;
  int32_t  target_color = 1;
  int32_t  gate_paused  = 0;
  int32_t  line_online  = 0;
  int32_t  enc_online   = 0;
  int32_t  align_mm      = 0;
  int32_t  align_dx      = 0;
  int32_t  mode_selected = 0;
  int32_t  start_armed   = 0;
  int32_t  rx_cmds       = 0;
  int32_t  vl53_online   = 0;
  int32_t  vl53_mm       = 8190;
  int32_t  cp2_phase     = 0;
  int32_t  cp2_note      = 0;
  int32_t  cp2_slot      = 0;
  int32_t  cp2_anchor    = 0;
  int32_t  cp2_goal_cx   = 0;
  int32_t  cp2_yaw_x10   = 0;
  int32_t  fwd_mm        = 0;
  int32_t  yaw_mm        = 0;
  int32_t  arm_yaw       = 0;
  int32_t  arm_low       = 0;
  int32_t  arm_high      = 90;
  int32_t  arm_grip      = 90;
};

static Stm32Status       g_stm32;
static WebServer         g_server(HTTP_PORT);
static DNSServer         g_dns;
static Preferences       g_prefs;
static WiFiClient        g_mcdClient;
static McdTwinSolver     g_mcdTwin;
static Adafruit_NeoPixel g_rgb(RGB_LED_COUNT, RGB_LED_PIN, NEO_GRB + NEO_KHZ800);

static String            g_mcdIp         = "192.168.4.2";
static uint16_t          g_mcdPort       = 5000;
static bool              g_mcdEnable     = true;
static uint32_t          g_mcdTxCount    = 0;
static uint32_t          s_mcdLastStepMs = 0;
static uint32_t          s_mcdLastConnMs = 0;

static char              s_rx_buf[RX_BUF_MAX];
static size_t            s_rx_len       = 0;
static bool              s_in_frame     = false;
static uint32_t          s_last_ping_ms = 0;
static uint32_t          s_last_led_col = 0xFFFFFFFFUL;

/* ======================== 串口协议解析 ======================== */
static bool parseStatFrame(const char *frame, uint32_t now) {
  if (strncmp(frame, "STAT,", 5) != 0) {
    return false;
  }

  int32_t vals[26];
  int count = 0;
  const char *p = frame + 5;
  while (count < 26) {
    char *end = nullptr;
    long v = strtol(p, &end, 10);
    if (end == p) {
      return false;
    }
    vals[count++] = static_cast<int32_t>(v);
    if (*end == ',') {
      p = end + 1;
    } else if (*end == '\0') {
      break;
    } else {
      return false;
    }
  }
  if (count != 12 && count != 14 && count != 20 && count != 26) {
    return false;
  }

  g_stm32.car_mode      = vals[0];
  g_stm32.state         = vals[1];
  g_stm32.can_switch    = vals[2];
  g_stm32.target_color  = vals[3];
  g_stm32.gate_paused   = vals[4];
  g_stm32.line_online   = vals[5];
  g_stm32.enc_online    = vals[6];
  g_stm32.align_mm      = vals[7];
  g_stm32.align_dx      = vals[8];
  g_stm32.mode_selected = vals[9];
  g_stm32.start_armed   = vals[10];
  g_stm32.rx_cmds       = vals[11];
  if (count >= 14) {
    g_stm32.vl53_online = vals[12];
    g_stm32.vl53_mm     = vals[13];
  }
  if (count >= 20) {
    g_stm32.cp2_phase   = vals[14];
    g_stm32.cp2_note    = vals[15];
    g_stm32.cp2_slot    = vals[16];
    g_stm32.cp2_anchor  = vals[17];
    g_stm32.cp2_goal_cx = vals[18];
    g_stm32.cp2_yaw_x10 = vals[19];
  }
  if (count == 26) {
    g_stm32.fwd_mm      = vals[20];
    g_stm32.yaw_mm      = vals[21];
    g_stm32.arm_yaw     = vals[22];
    g_stm32.arm_low     = vals[23];
    g_stm32.arm_high    = vals[24];
    g_stm32.arm_grip    = vals[25];
  }
  g_stm32.has_rx        = true;
  g_stm32.online        = true;
  g_stm32.last_rx_ms    = now;
  return true;
}

static void pollStm32Uart(uint32_t now) {
  while (Serial1.available() > 0) {
    int ch = Serial1.read();
    if (ch < 0) break;
    char c = static_cast<char>(ch);

    if (c == '$') {
      s_in_frame = true;
      s_rx_len   = 0;
      continue;
    }
    if (!s_in_frame) continue;
    if (c == '\r' || c == '\n') continue;

    if (c == '#') {
      s_rx_buf[s_rx_len] = '\0';
      s_in_frame = false;
      s_rx_len   = 0;
      parseStatFrame(s_rx_buf, now);
    } else if (s_rx_len < (RX_BUF_MAX - 1)) {
      s_rx_buf[s_rx_len++] = c;
    } else {
      s_in_frame = false;
      s_rx_len   = 0;
    }
  }

  if (!g_stm32.has_rx || (now - g_stm32.last_rx_ms) > STM32_OFFLINE_MS) {
    g_stm32.online = false;
  }

  bool needPing = (!g_stm32.has_rx) || ((now - g_stm32.last_rx_ms) > STM32_PING_MS);
  if (needPing && (now - s_last_ping_ms) >= STM32_PING_MS) {
    s_last_ping_ms = now;
    Serial1.print("$PING#\n");
  }
}

/* ======================== NX MCD TCP 客户端（20Hz 28B 小端） ======================== */
static void loadMcdPrefs() {
  g_prefs.begin("mcd", true);
  g_mcdIp     = g_prefs.getString("ip", "192.168.4.2");
  g_mcdPort   = static_cast<uint16_t>(g_prefs.getUShort("port", 5000));
  g_mcdEnable = g_prefs.getBool("en", true);
  g_prefs.end();
  if (g_mcdIp.length() == 0) g_mcdIp = "192.168.4.2";
  if (g_mcdPort == 0) g_mcdPort = 5000;
}

static void saveMcdPrefs() {
  g_prefs.begin("mcd", false);
  g_prefs.putString("ip", g_mcdIp);
  g_prefs.putUShort("port", g_mcdPort);
  g_prefs.putBool("en", g_mcdEnable);
  g_prefs.end();
}

static void serviceMcdTcp(uint32_t now) {
  bool stepDue = ((uint32_t)(now - s_mcdLastStepMs) >= MCD_STEP_MS);
  if (stepDue) {
    s_mcdLastStepMs = now;
    McdTwinInput in;
    in.online   = g_stm32.online;
    in.car_mode = g_stm32.car_mode;
    in.state    = g_stm32.state;
    in.align_mm = g_stm32.align_mm;
    in.fwd_mm   = g_stm32.fwd_mm;
    in.yaw_deg  = g_stm32.arm_yaw;
    in.low_deg  = g_stm32.arm_low;
    in.high_deg = g_stm32.arm_high;
    in.grip_deg = g_stm32.arm_grip;
    g_mcdTwin.update(now, in);
  }

  if (!g_mcdEnable) {
    if (g_mcdClient.connected()) {
      g_mcdClient.stop();
    }
    return;
  }

  if (!g_mcdClient.connected()) {
    if ((uint32_t)(now - s_mcdLastConnMs) >= MCD_RECONNECT_MS) {
      s_mcdLastConnMs = now;
      IPAddress ip;
      bool ok = false;
      if (ip.fromString(g_mcdIp)) {
        ok = g_mcdClient.connect(ip, g_mcdPort, MCD_CONN_TIMEOUT_MS);
      } else {
        ok = g_mcdClient.connect(g_mcdIp.c_str(), g_mcdPort, MCD_CONN_TIMEOUT_MS);
      }
      if (ok) {
        g_mcdClient.setNoDelay(true);
      }
    }
    return;
  }

  while (g_mcdClient.available() > 0) {
    (void)g_mcdClient.read();
  }

  if (stepDue) {
    size_t sent = g_mcdClient.write(
      reinterpret_cast<const uint8_t *>(&g_mcdTwin.pkt),
      sizeof(McdPacket)
    );
    if (sent == sizeof(McdPacket)) {
      g_mcdTxCount++;
    } else {
      g_mcdClient.stop();
    }
  }
}

/* ======================== GPIO48 RGB 状态灯 ======================== */
static void updateRgbLed(uint32_t now) {
  uint32_t target = 0;

  if (!g_stm32.online) {
    /* 离线：黄色慢闪 (500ms 周期) */
    target = (((now / 250UL) & 1UL) == 0UL) ? g_rgb.Color(255, 180, 0) : 0;
  } else if (g_stm32.state == 99) {
    /* 急停：红色快闪 (150ms 周期) */
    target = (((now / 75UL) & 1UL) == 0UL) ? g_rgb.Color(255, 0, 0) : 0;
  } else if (g_stm32.state == 1 && g_stm32.mode_selected == 0) {
    /* 等待选模式：青白色慢闪 (500ms 周期) */
    target = (((now / 250UL) & 1UL) == 0UL) ? g_rgb.Color(160, 245, 255) : 0;
  } else if (g_stm32.car_mode == 2) {
    /* 小车 2：绿色常亮 */
    target = g_rgb.Color(0, 255, 0);
  } else {
    /* 小车 1：蓝色常亮 */
    target = g_rgb.Color(0, 80, 255);
  }

  if (target != s_last_led_col) {
    s_last_led_col = target;
    g_rgb.setPixelColor(0, target);
    g_rgb.show();
  }
}

/* ======================== HTTP 接口处理 ======================== */
static void handleRoot() {
  g_server.sendHeader("Cache-Control", "no-store");
  g_server.send_P(200, "text/html; charset=utf-8", WEB_UI_HTML);
}

static void handleApiStatus() {
  uint32_t now = millis();
  uint32_t age = g_stm32.has_rx ? (now - g_stm32.last_rx_ms) : 99999UL;

  char json[768];
  snprintf(
    json, sizeof(json),
    "{\"online\":%s,\"car_mode\":%ld,\"state\":%ld,\"can_switch\":%ld,"
    "\"target_color\":%ld,\"gate_paused\":%ld,\"line_online\":%ld,"
    "\"enc_online\":%ld,\"align_mm\":%ld,\"align_dx\":%ld,\"age_ms\":%lu,"
    "\"mode_selected\":%ld,\"start_armed\":%ld,\"rx_cmds\":%ld,"
    "\"vl53_online\":%ld,\"vl53_mm\":%ld,"
    "\"cp2_phase\":%ld,\"cp2_note\":%ld,\"cp2_slot\":%ld,"
    "\"cp2_anchor\":%ld,\"cp2_goal_cx\":%ld,\"cp2_yaw_x10\":%ld,"
    "\"mcd_enable\":%s,\"mcd_conn\":%s,\"mcd_ip\":\"%s\",\"mcd_port\":%u,"
    "\"mcd_tx\":%lu,\"mcd_x\":%ld,\"mcd_y\":%ld,\"mcd_th\":%ld,"
    "\"mcd_b\":%ld,\"mcd_l\":%ld,\"mcd_s\":%ld,\"mcd_g\":%ld}",
    g_stm32.online ? "true" : "false",
    static_cast<long>(g_stm32.car_mode),
    static_cast<long>(g_stm32.state),
    static_cast<long>(g_stm32.can_switch),
    static_cast<long>(g_stm32.target_color),
    static_cast<long>(g_stm32.gate_paused),
    static_cast<long>(g_stm32.line_online),
    static_cast<long>(g_stm32.enc_online),
    static_cast<long>(g_stm32.align_mm),
    static_cast<long>(g_stm32.align_dx),
    static_cast<unsigned long>(age),
    static_cast<long>(g_stm32.mode_selected),
    static_cast<long>(g_stm32.start_armed),
    static_cast<long>(g_stm32.rx_cmds),
    static_cast<long>(g_stm32.vl53_online),
    static_cast<long>(g_stm32.vl53_mm),
    static_cast<long>(g_stm32.cp2_phase),
    static_cast<long>(g_stm32.cp2_note),
    static_cast<long>(g_stm32.cp2_slot),
    static_cast<long>(g_stm32.cp2_anchor),
    static_cast<long>(g_stm32.cp2_goal_cx),
    static_cast<long>(g_stm32.cp2_yaw_x10),
    g_mcdEnable ? "true" : "false",
    g_mcdClient.connected() ? "true" : "false",
    g_mcdIp.c_str(),
    static_cast<unsigned>(g_mcdPort),
    static_cast<unsigned long>(g_mcdTxCount),
    static_cast<long>(g_mcdTwin.pkt.x_mm),
    static_cast<long>(g_mcdTwin.pkt.y_mm),
    static_cast<long>(g_mcdTwin.pkt.theta_deg),
    static_cast<long>(g_mcdTwin.pkt.base_deg),
    static_cast<long>(g_mcdTwin.pkt.bigarm_deg),
    static_cast<long>(g_mcdTwin.pkt.smallarm_deg),
    static_cast<long>(g_mcdTwin.pkt.gripper)
  );

  g_server.sendHeader("Cache-Control", "no-store");
  g_server.send(200, "application/json", json);
}

static void handleApiMcd() {
  bool needReconn = false;
  if (g_server.hasArg("ip")) {
    String ipArg = g_server.arg("ip");
    ipArg.trim();
    if (ipArg.length() >= 7 && ipArg.length() <= 39) {
      if (ipArg != g_mcdIp) {
        g_mcdIp = ipArg;
        needReconn = true;
      }
    }
  }
  if (g_server.hasArg("port")) {
    long p = g_server.arg("port").toInt();
    if (p >= 1 && p <= 65535) {
      uint16_t np = static_cast<uint16_t>(p);
      if (np != g_mcdPort) {
        g_mcdPort = np;
        needReconn = true;
      }
    }
  }
  if (g_server.hasArg("enable")) {
    String enArg = g_server.arg("enable");
    bool newEn = (enArg == "1" || enArg == "true" || enArg == "on");
    if (newEn != g_mcdEnable) {
      g_mcdEnable = newEn;
      needReconn = true;
    }
  }

  saveMcdPrefs();
  if (needReconn || !g_mcdEnable) {
    if (g_mcdClient.connected()) {
      g_mcdClient.stop();
    }
    s_mcdLastConnMs = millis() - MCD_RECONNECT_MS;
  }

  g_server.send(200, "application/json", "{\"ok\":true}");
}

static void handleApiMode() {
  if (!g_server.hasArg("car")) {
    g_server.send(400, "application/json", "{\"ok\":false,\"error\":\"missing car\"}");
    return;
  }

  String carArg = g_server.arg("car");
  if (carArg == "1") {
    Serial1.print("$MODE,1#\n");
    g_server.send(200, "application/json", "{\"ok\":true,\"sent\":1}");
  } else if (carArg == "2") {
    Serial1.print("$MODE,2#\n");
    g_server.send(200, "application/json", "{\"ok\":true,\"sent\":2}");
  } else {
    g_server.send(400, "application/json", "{\"ok\":false,\"error\":\"invalid car\"}");
  }
}

static void handleApiStart() {
  Serial1.print("$START#\n");
  Serial1.flush();
  delay(10);
  Serial1.print("$START#\n");
  g_server.send(200, "application/json", "{\"ok\":true}");
}

static void handleApiEstop() {
  Serial1.print("$ESTOP#\n");
  Serial1.flush();
  delay(10);
  Serial1.print("$ESTOP#\n");
  g_server.send(200, "application/json", "{\"ok\":true}");
}

static void handleApiReset() {
  Serial1.print("$RESET#\n");
  Serial1.flush();
  delay(10);
  Serial1.print("$RESET#\n");
  g_server.send(200, "application/json", "{\"ok\":true}");
}

static void handleNotFound() {
  if (g_server.method() == HTTP_OPTIONS) {
    g_server.sendHeader("Access-Control-Allow-Methods", "GET,POST,OPTIONS");
    g_server.sendHeader("Access-Control-Allow-Headers", "Content-Type");
    g_server.send(204);
    return;
  }
  g_server.sendHeader("Location", "http://192.168.4.1/", true);
  g_server.send(302, "text/plain", "");
}

/* ======================== 初始化与主循环 ======================== */
void setup() {
  Serial.begin(115200);
  Serial1.setRxBufferSize(512);
  Serial1.begin(STM32_BAUD, SERIAL_8N1, STM32_RX_PIN, STM32_TX_PIN);

  loadMcdPrefs();
  g_mcdTwin.reset();

  g_rgb.begin();
  g_rgb.setBrightness(RGB_LED_BRIGHTNESS);
  g_rgb.clear();
  g_rgb.show();

  WiFi.mode(WIFI_AP);
  WiFi.softAPConfig(AP_IP, AP_IP, AP_MASK);
  WiFi.softAP(AP_SSID, AP_PASS);

  g_dns.start(DNS_PORT, "*", AP_IP);

  g_server.enableCORS(true);
  g_server.on("/", HTTP_GET, handleRoot);
  g_server.on("/api/status", HTTP_GET, handleApiStatus);
  g_server.on("/api/mcd", HTTP_POST, handleApiMcd);
  g_server.on("/api/mode", HTTP_POST, handleApiMode);
  g_server.on("/api/start", HTTP_POST, handleApiStart);
  g_server.on("/api/estop", HTTP_POST, handleApiEstop);
  g_server.on("/api/reset", HTTP_POST, handleApiReset);
  g_server.onNotFound(handleNotFound);
  g_server.begin();

  s_last_ping_ms  = millis() - STM32_PING_MS;
  s_mcdLastConnMs = millis() - MCD_RECONNECT_MS;
}

void loop() {
  uint32_t now = millis();
  pollStm32Uart(now);
  serviceMcdTcp(now);
  g_dns.processNextRequest();
  g_server.handleClient();
  updateRgbLed(now);
}
