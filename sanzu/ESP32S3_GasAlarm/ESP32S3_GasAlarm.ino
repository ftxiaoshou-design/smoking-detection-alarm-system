// ESP32-S3 气体监测终端（服务器上报版）
// 设备不再自己开网页：每秒采样，定时把状态上报给服务器，并从服务器响应里接收控制指令。
#include <Arduino.h>
#include <WiFi.h>
#include <HTTPClient.h>
#include <Preferences.h>
#include <esp_timer.h>
#include <esp_system.h>
#include <stdint.h>
#include <string.h>

static const char *const WIFI_SSID = "hajimi";
static const char *const WIFI_PASSWORD = "hajimi123";

// 服务器地址：103.236.96.101 上转发到内网 18080 的公网端口
static const char *const SERVER_HOST = "103.236.96.101";
static const uint16_t SERVER_PORT = 32219;
static const char *const DEVICE_TOKEN = "gasalarm-s3-9f3c2a";

namespace {

constexpr uint8_t GAS_PIN = 4;
constexpr uint8_t PIR_PIN = 5;
constexpr uint8_t BUZZER_PIN = 6;
constexpr uint8_t POWER_PIN = 13;
constexpr uint32_t BUZZER_FREQ_HZ = 2000;
constexpr uint32_t SAMPLE_MS = 1000;
constexpr uint32_t SAVE_MS = 300000;
constexpr uint32_t TEST_MS = 3000;
constexpr uint32_t MUTE_MS = 60000;
constexpr uint32_t WIFI_RETRY_MS = 10000;
constexpr uint32_t REPORT_MS = 1000;
constexpr uint32_t REPORT_MAX_FAIL_MS = 5000;
constexpr uint32_t HTTP_CONNECT_TIMEOUT_MS = 600;
constexpr uint32_t HTTP_READ_TIMEOUT_MS = 900;
constexpr uint32_t DIAG_MS = 10000;
constexpr uint32_t CONFIG_MAGIC = 0x47434631;
constexpr uint32_t TOTALS_MAGIC = 0x47535432;

struct Config {
  uint32_t magic;
  uint16_t smoke;
  uint16_t high;
  uint16_t hysteresis;
  uint16_t zero;
  uint16_t full;
};

struct Alarm {
  bool smoke = false;
  bool high = false;
  bool active = false;
  uint8_t reason = 0;
};

struct Totals {
  uint32_t magic;
  uint64_t samples;
  uint64_t sum;
  uint64_t alarmSeconds;
  uint64_t alarms;
  uint16_t minimum;
  uint16_t maximum;
};

Preferences prefs;
Config config = {CONFIG_MAGIC, 1124, 2409, 161, 241, 3533};
Totals totals = {};
Alarm alarmState;
uint32_t bootNumber = 1;

uint16_t gasRaw = 0;
uint32_t gasMv = 0;
bool pirDetected = false;
bool sampleReady = false;
uint8_t lowSamples = 0;
bool storageReady = false;
bool storageOK = false;
bool buzzerReady = false;
bool buzzerOn = false;
uint64_t muteUntil = 0;
uint64_t testUntil = 0;
uint64_t lastSampleMs = 0;
uint64_t lastSaveMs = 0;
uint64_t lastDiagMs = 0;
uint64_t nextReportMs = 0;
uint32_t reportFailCount = 0;
bool lastReportOk = false;
esp_reset_reason_t bootReset = ESP_RST_UNKNOWN;
volatile uint32_t wifiDrops = 0;
volatile uint8_t wifiLastReason = 0;
uint32_t wifiDownSince = 0;
bool wifiWasUp = false;

uint64_t nowMs() { return (uint64_t)esp_timer_get_time() / 1000ULL; }

const char *resetReasonName(esp_reset_reason_t reason) {
  switch (reason) {
    case ESP_RST_POWERON: return "poweron";
    case ESP_RST_EXT: return "external";
    case ESP_RST_SW: return "software";
    case ESP_RST_PANIC: return "panic";
    case ESP_RST_INT_WDT: return "int_wdt";
    case ESP_RST_TASK_WDT: return "task_wdt";
    case ESP_RST_WDT: return "wdt";
    case ESP_RST_DEEPSLEEP: return "deepsleep";
    case ESP_RST_BROWNOUT: return "brownout";
    case ESP_RST_SDIO: return "sdio";
    default: return "unknown";
  }
}

bool validConfig(const Config &c) {
  return c.magic == CONFIG_MAGIC && c.zero > 0 && c.zero < c.full &&
         c.hysteresis < c.smoke && c.smoke < c.high && c.full >= 1024 && c.full <= 4095;
}

double relativePct(uint16_t raw) {
  uint16_t full = config.full;
  uint16_t zero = config.zero;
  if (full <= zero) return 0.0;
  if (raw <= zero) return 0.0;
  if (raw >= full) return 100.0;
  return ((double)(raw - zero) * 100.0) / (double)(full - zero);
}

void resetTotals() {
  memset(&totals, 0, sizeof(totals));
  totals.magic = TOTALS_MAGIC;
  totals.minimum = 4095;
}

bool saveTotals() {
  if (!storageReady) return false;
  storageOK = prefs.putBytes("totals", &totals, sizeof(totals)) == sizeof(totals);
  return storageOK;
}

bool saveConfig() {
  if (!storageReady) return false;
  storageOK = prefs.putBytes("config", &config, sizeof(config)) == sizeof(config);
  return storageOK;
}

void loadStorage() {
  storageReady = prefs.begin("gasalarm", false);
  storageOK = storageReady;
  if (!storageReady) {
    resetTotals();
    bootNumber = 1;
    return;
  }
  Config savedConfig;
  if (prefs.getBytesLength("config") == sizeof(savedConfig) &&
      prefs.getBytes("config", &savedConfig, sizeof(savedConfig)) == sizeof(savedConfig) &&
      validConfig(savedConfig)) {
    config = savedConfig;
  }
  if (prefs.getBytesLength("totals") == sizeof(totals)) {
    if (prefs.getBytes("totals", &totals, sizeof(totals)) != sizeof(totals) ||
        totals.magic != TOTALS_MAGIC) {
      resetTotals();
    }
  } else {
    resetTotals();
  }
  uint32_t prevBoot = prefs.getUInt("boots", 0);
  bootNumber = prevBoot + 1;
  storageOK = prefs.putUInt("boots", bootNumber) == sizeof(uint32_t);
}

void evaluateAlarm() {
  if (!alarmState.smoke && gasRaw >= config.smoke) {
    alarmState.smoke = true;
  } else if (alarmState.smoke && gasRaw < (uint16_t)(config.smoke - config.hysteresis)) {
    alarmState.smoke = false;
  }
  if (!alarmState.high && gasRaw >= config.high) {
    alarmState.high = true;
  } else if (alarmState.high && gasRaw < (uint16_t)(config.high - config.hysteresis)) {
    alarmState.high = false;
  }
  alarmState.reason = alarmState.high ? 2 : ((alarmState.smoke && pirDetected) ? 1 : 0);
  alarmState.active = alarmState.reason != 0;
}

void sample(uint64_t now) {
  uint32_t rawSum = 0;
  for (int i = 0; i < 8; ++i) rawSum += (uint32_t)analogRead(GAS_PIN);
  gasRaw = (uint16_t)((rawSum + 4) / 8);
  uint32_t mvSum = 0;
  for (int i = 0; i < 4; ++i) mvSum += (uint32_t)analogReadMilliVolts(GAS_PIN);
  gasMv = (mvSum + 2) / 4;
  sampleReady = true;
  if (gasRaw <= 5) {
    if (lowSamples < 10) ++lowSamples;
  } else {
    lowSamples = 0;
  }
  pirDetected = digitalRead(PIR_PIN) == HIGH;

  bool wasActive = alarmState.active;
  evaluateAlarm();

  ++totals.samples;
  totals.sum += gasRaw;
  if (gasRaw < totals.minimum) totals.minimum = gasRaw;
  if (gasRaw > totals.maximum) totals.maximum = gasRaw;
  if (alarmState.active) ++totals.alarmSeconds;
  if (alarmState.active && !wasActive) {
    ++totals.alarms;
    saveTotals();
    lastSaveMs = now;
  }

  if (now - lastDiagMs >= DIAG_MS) {
    lastDiagMs = now;
    Serial.printf("t=%lus raw=%u mv=%u pir=%u alarm=%u reason=%u report=%s\n",
                  (unsigned long)(now / 1000ULL), (unsigned)gasRaw, (unsigned)gasMv,
                  pirDetected ? 1 : 0, alarmState.active ? 1 : 0,
                  (unsigned)alarmState.reason, lastReportOk ? "ok" : "fail");
  }
}

void initBuzzer() {
  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, LOW);
  buzzerReady = ledcAttach(BUZZER_PIN, BUZZER_FREQ_HZ, 8);
  if (buzzerReady) {
    ledcWrite(BUZZER_PIN, 0);
  } else {
    Serial.println("Buzzer PWM init failed");
  }
}

void updateBuzzer(uint64_t now) {
  if (!buzzerReady) return;
  bool testing = now < testUntil;
  bool alarming = alarmState.active && now >= muteUntil;
  bool on = false;
  if (testing) {
    on = true;
  } else if (alarming) {
    on = ((now / 250ULL) % 2ULL) == 0;
  }
  if (on != buzzerOn) {
    ledcWrite(BUZZER_PIN, on ? 128 : 0);
    buzzerOn = on;
  }
}

void onWifiDisconnected(arduino_event_id_t event, arduino_event_info_t info) {
  if (event == ARDUINO_EVENT_WIFI_STA_DISCONNECTED) {
    wifiDrops = (uint32_t)wifiDrops + 1;
    wifiLastReason = (uint8_t)info.wifi_sta_disconnected.reason;
  }
}

void maintainWifi(uint64_t now) {
  bool up = WiFi.status() == WL_CONNECTED;
  if (up) {
    if (!wifiWasUp) {
      wifiWasUp = true;
      Serial.print("WiFi connected: ");
      Serial.println(WiFi.localIP());
    }
    wifiDownSince = 0;
    return;
  }
  if (wifiWasUp) {
    wifiWasUp = false;
    wifiDownSince = (uint32_t)now;
    Serial.printf("WiFi lost (reason=%u)\n", (unsigned)wifiLastReason);
  }
  if (wifiDownSince == 0) wifiDownSince = (uint32_t)now;
  if ((uint32_t)now - wifiDownSince >= WIFI_RETRY_MS) {
    wifiDownSince = (uint32_t)now;
    Serial.println("WiFi reconnect attempt");
    WiFi.disconnect(false, false);
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  }
}

void addNum(String &out, const char *name, unsigned long long value) {
  out += '"';
  out += name;
  out += "\":";
  out += String(value);
  out += ',';
}

void addBool(String &out, const char *name, bool value) {
  out += '"';
  out += name;
  out += "\":";
  out += value ? "true" : "false";
  out += ',';
}

void addDec(String &out, const char *name, double value) {
  char buf[16];
  snprintf(buf, sizeof(buf), "%.1f", value);
  out += '"';
  out += name;
  out += "\":";
  out += buf;
  out += ',';
}

String buildReport(uint64_t now) {
  double pct = relativePct(gasRaw);
  double meanPct = totals.samples ? relativePct((uint16_t)((double)totals.sum / (double)totals.samples + 0.5)) : 0.0;
  String out;
  out.reserve(900);
  out += '{';
  out += "\"token\":\"";
  out += DEVICE_TOKEN;
  out += "\",";
  addNum(out, "raw", gasRaw);
  addBool(out, "ready", sampleReady);
  addNum(out, "gasPin", GAS_PIN);
  addNum(out, "millivolts", gasMv);
  addBool(out, "lowReading", lowSamples >= 10);
  addDec(out, "pct", pct);
  addBool(out, "pir", pirDetected);
  addBool(out, "alarm", alarmState.active);
  addNum(out, "reason", alarmState.reason);
  addBool(out, "soundOn", buzzerOn);
  addBool(out, "buzzerReady", buzzerReady);
  addBool(out, "buzzerPassive", true);
  addNum(out, "buzzerHz", BUZZER_FREQ_HZ);
  addNum(out, "muteSeconds", now < muteUntil ? (muteUntil - now + 999ULL) / 1000ULL : 0ULL);
  addNum(out, "testSeconds", now < testUntil ? (testUntil - now + 999ULL) / 1000ULL : 0ULL);
  addNum(out, "smoke", config.smoke);
  addNum(out, "high", config.high);
  addNum(out, "hysteresis", config.hysteresis);
  addNum(out, "zero", config.zero);
  addNum(out, "full", config.full);
  addNum(out, "samples", totals.samples);
  addNum(out, "alarms", totals.alarms);
  addNum(out, "alarmSeconds", totals.alarmSeconds);
  addNum(out, "minRaw", totals.samples ? totals.minimum : 0);
  addNum(out, "maxRaw", totals.samples ? totals.maximum : 0);
  addDec(out, "minPct", totals.samples ? relativePct(totals.minimum) : 0.0);
  addDec(out, "maxPct", totals.samples ? relativePct(totals.maximum) : 0.0);
  addDec(out, "meanPct", meanPct);
  addBool(out, "storageOK", storageOK);
  addNum(out, "boot", bootNumber);
  addNum(out, "uptimeSeconds", now / 1000ULL);
  addNum(out, "wifiDrops", wifiDrops);
  addNum(out, "wifiReason", wifiLastReason);
  if (out.length() > 0 && out.charAt(out.length() - 1) == ',') {
    out.remove(out.length() - 1);
  }
  out += '}';
  return out;
}

void handleCommand(const String &cmd) {
  if (cmd == "test") {
    testUntil = nowMs() + TEST_MS;
    Serial.println("cmd: buzzer test");
  } else if (cmd == "reset") {
    resetTotals();
    saveTotals();
    Serial.println("cmd: reset totals");
  } else if (cmd.startsWith("mute:")) {
    bool enable = cmd.substring(5).toInt() != 0;
    muteUntil = enable ? nowMs() + MUTE_MS : 0;
    Serial.printf("cmd: mute %d\n", enable ? 1 : 0);
  } else if (cmd.startsWith("config:")) {
    unsigned v[5];
    if (sscanf(cmd.c_str(), "config:%u:%u:%u:%u:%u", &v[0], &v[1], &v[2], &v[3], &v[4]) == 5) {
      Config next = {CONFIG_MAGIC, (uint16_t)v[0], (uint16_t)v[1], (uint16_t)v[2],
                     (uint16_t)v[3], (uint16_t)v[4]};
      if (validConfig(next)) {
        config = next;
        saveConfig();
        Serial.println("cmd: config updated");
      }
    }
  }
}

void applyCommands(const String &resp) {
  int key = resp.indexOf("\"commands\"");
  if (key < 0) return;
  int open = resp.indexOf('[', key);
  if (open < 0) return;
  int p = open + 1;
  while (p > 0 && p < (int)resp.length()) {
    int q1 = resp.indexOf('"', p);
    if (q1 < 0) break;
    int q2 = resp.indexOf('"', q1 + 1);
    if (q2 < 0) break;
    String cmd = resp.substring(q1 + 1, q2);
    if (cmd.length()) handleCommand(cmd);
    int end = resp.indexOf(']', q2);
    int comma = resp.indexOf(',', q2);
    if (end >= 0 && (comma < 0 || end < comma)) break;
    p = q2 + 1;
  }
}

void sendReport(uint64_t now) {
  String body = buildReport(now);
  WiFiClient client;
  HTTPClient http;
  http.setConnectTimeout(HTTP_CONNECT_TIMEOUT_MS);
  http.setTimeout(HTTP_READ_TIMEOUT_MS);
  bool ok = false;
  if (http.begin(client, SERVER_HOST, SERVER_PORT, "/api/device/report")) {
    http.addHeader("Content-Type", "application/json");
    int code = http.POST((uint8_t *)body.c_str(), body.length());
    if (code == 200) {
      String resp = http.getString();
      applyCommands(resp);
      ok = true;
    } else if (lastReportOk || (reportFailCount % 15 == 0)) {
      Serial.printf("Report failed: HTTP %d\n", code);
    }
    http.end();
  } else if (lastReportOk || (reportFailCount % 15 == 0)) {
    Serial.println("Report failed: begin");
  }
  if (ok) {
    if (!lastReportOk) Serial.println("Server report OK");
    lastReportOk = true;
    reportFailCount = 0;
    nextReportMs = now + REPORT_MS;
  } else {
    lastReportOk = false;
    if (reportFailCount < 10) ++reportFailCount;
    uint64_t delayMs = REPORT_MS;
    for (uint8_t i = 0; i < reportFailCount && delayMs < REPORT_MAX_FAIL_MS; ++i) {
      delayMs *= 2;
    }
    if (delayMs > REPORT_MAX_FAIL_MS) delayMs = REPORT_MAX_FAIL_MS;
    nextReportMs = now + delayMs;
  }
}

}  // namespace

void setup() {
  pinMode(POWER_PIN, OUTPUT);
  digitalWrite(POWER_PIN, HIGH);
  Serial.begin(115200);
  bootReset = esp_reset_reason();
  Serial.printf("Boot: %s (%d)\n", resetReasonName(bootReset), (int)bootReset);

  pinMode(PIR_PIN, INPUT);
  analogReadResolution(12);
  analogSetPinAttenuation(GAS_PIN, ADC_11db);

  loadStorage();
  initBuzzer();
  Serial.printf("Cloud: http://%s:%u/ boot=%lu\n", SERVER_HOST, (unsigned)SERVER_PORT,
                (unsigned long)bootNumber);

  WiFi.mode(WIFI_STA);
  WiFi.setHostname("gas-alarm-s3");
  WiFi.persistent(false);
  WiFi.setAutoReconnect(true);
  WiFi.setSleep(false);
  WiFi.onEvent(onWifiDisconnected, ARDUINO_EVENT_WIFI_STA_DISCONNECTED);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  Serial.println("Connecting to WiFi...");

  lastSaveMs = nowMs();
  lastSampleMs = 0;
  lastDiagMs = 0;
  nextReportMs = 0;
}

void loop() {
  uint64_t now = nowMs();
  if (now - lastSampleMs >= SAMPLE_MS) {
    lastSampleMs = now;
    sample(now);
  }
  if (now - lastSaveMs >= SAVE_MS) {
    lastSaveMs = now;
    saveTotals();
  }
  updateBuzzer(now);
  maintainWifi(now);
  if (WiFi.status() == WL_CONNECTED && now >= nextReportMs) {
    sendReport(now);
  }
  delay(2);
}
