#include <Arduino.h>
#include <Preferences.h>
#include <WiFi.h>
#include <Wire.h>
#include <U8g2lib.h>

#ifdef __has_include
#if __has_include("secrets.h")
#include "secrets.h"
#else
#define WIFI_SSID "WIFI_SSID"
#define WIFI_PASSWORD "WIFI_PASSWORD"
#endif
#else
#define WIFI_SSID "WIFI_SSID"
#define WIFI_PASSWORD "WIFI_PASSWORD"
#endif

static const char* INVERTER_IP = "192.168.0.88";
static const uint16_t INVERTER_PORT = 8899;
static const uint32_t LOGGER_SERIAL = LOGGER_SERIAL;
static const uint8_t MODBUS_SLAVE_ID = 1;

static const uint8_t OLED_SCL_PIN = 6;
static const uint8_t OLED_SDA_PIN = 5;
static U8G2_SSD1306_128X64_NONAME_F_HW_I2C u8g2(U8G2_R0, U8X8_PIN_NONE, OLED_SCL_PIN, OLED_SDA_PIN);
static const int OLED_SX = 30;
static const int OLED_SY = 24;
static const int OLED_SW = 70;
static const int OLED_SH = 40;

static uint16_t v5Sequence = 0x0030;
static uint16_t voltageReg = 76;
static Preferences prefs;
static String wifiSsid;
static String wifiPassword;

static int32_t lastLoadW = -1;
static int32_t lastVoltRaw = -1;
static bool lastGrid = false;
static uint32_t lastPollMs = 0;
static uint32_t lastDisplayMs = 0;
static bool lastPollOk = false;
static uint16_t lastVregUsed = 0;

static const uint8_t LED_GRID_PIN = 3;
static const uint8_t LED_NO_GRID_PIN = 7;
static const uint32_t LED_PWM_FREQ = 5000;
static const uint8_t LED_PWM_RES_BITS = 10;
static const uint32_t LED_PWM_MAX = (1UL << LED_PWM_RES_BITS) - 1;

static bool ledGridMode = false;
static uint32_t ledGridModeStartMs = 0;

#if (defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)) || (defined(ARDUINO_ESP32_VERSION_MAJOR) && (ARDUINO_ESP32_VERSION_MAJOR >= 3))
static bool ledPwmOk = false;
static void ledPwmBegin() {
  ledPwmOk = ledcAttach(LED_GRID_PIN, LED_PWM_FREQ, LED_PWM_RES_BITS);
}
static void ledPwmWrite(uint32_t duty) {
  if (duty > LED_PWM_MAX) duty = LED_PWM_MAX;
  if (ledPwmOk) ledcWrite(LED_GRID_PIN, duty);
}
#else
static const uint8_t LED_PWM_CH = 0;
static void ledPwmBegin() {
  ledcSetup(LED_PWM_CH, LED_PWM_FREQ, LED_PWM_RES_BITS);
  ledcAttachPin(LED_GRID_PIN, LED_PWM_CH);
}
static void ledPwmWrite(uint32_t duty) {
  if (duty > LED_PWM_MAX) duty = LED_PWM_MAX;
  ledcWrite(LED_PWM_CH, duty);
}
#endif

static void setGridLedState(bool gridPresent) {
  if (gridPresent != ledGridMode) {
    ledGridMode = gridPresent;
    ledGridModeStartMs = millis();
    Serial.print("[LED] grid=");
    Serial.println(gridPresent ? "ON" : "OFF");
  }
  if (!gridPresent) {
    ledPwmWrite(0);
    digitalWrite(LED_NO_GRID_PIN, HIGH);
    return;
  }
  digitalWrite(LED_NO_GRID_PIN, LOW);
}

static void updateLedAnimation() {
  if (!ledGridMode) return;
  uint32_t t = (uint32_t)(millis() - ledGridModeStartMs) % 11000UL;
  uint32_t duty = 0;
  if (t < 3000UL) {
    duty = (LED_PWM_MAX * t) / 3000UL;
  } else if (t < 5000UL) {
    duty = LED_PWM_MAX;
  } else if (t < 9000UL) {
    uint32_t dt = t - 5000UL;
    duty = LED_PWM_MAX - (LED_PWM_MAX * dt) / 4000UL;
  } else {
    duty = 0;
  }
  ledPwmWrite(duty);
}

static void drawScreen(int32_t loadW, int32_t voltRaw, bool grid, const char* status) {
  u8g2.clearBuffer();
  u8g2.drawFrame(OLED_SX, OLED_SY, OLED_SW, OLED_SH);
  u8g2.setFont(u8g2_font_5x7_tr);

  u8g2.setCursor(OLED_SX + 4, OLED_SY + 10);
  u8g2.print(status);

  u8g2.setCursor(OLED_SX + 4, OLED_SY + 22);
  u8g2.print("GRID:");
  u8g2.print(grid ? " ON" : " OFF");

  u8g2.setCursor(OLED_SX + 4, OLED_SY + 34);
  u8g2.print("LOAD:");
  if (loadW >= 0) {
    u8g2.print(loadW);
    u8g2.print("W");
  } else {
    u8g2.print("-");
  }

  u8g2.setCursor(0, 10);
  u8g2.print("WiFi:");
  u8g2.print((WiFi.status() == WL_CONNECTED) ? "OK " : "NO ");
  if (WiFi.status() == WL_CONNECTED) {
    u8g2.print(WiFi.localIP());
  }

  u8g2.setCursor(0, 20);
  u8g2.print("INV:");
  u8g2.print(INVERTER_IP);
  u8g2.print(':');
  u8g2.print(INVERTER_PORT);

  u8g2.setCursor(0, 30);
  u8g2.print("Vreg:");
  u8g2.print(voltageReg);
  u8g2.print(" V:");
  if (voltRaw >= 0) {
    u8g2.print((float)voltRaw * 0.1f, 1);
  } else {
    u8g2.print("-");
  }

  u8g2.sendBuffer();
}

static bool isPlaceholder(const char* value) {
  if (!value) return true;
  String s(value);
  s.trim();
  return s.length() == 0 || s == "CHANGE_ME";
}

static void loadWiFiCreds() {
  prefs.begin("net", true);
  wifiSsid = prefs.getString("ssid", "");
  wifiPassword = prefs.getString("pass", "");
  prefs.end();

  if (wifiSsid.length() == 0 && !isPlaceholder(WIFI_SSID)) {
    wifiSsid = WIFI_SSID;
    wifiPassword = WIFI_PASSWORD;
  }
}

static void saveWiFiCreds(const String& ssid, const String& password) {
  prefs.begin("net", false);
  prefs.putString("ssid", ssid);
  prefs.putString("pass", password);
  prefs.end();
  wifiSsid = ssid;
  wifiPassword = password;
}

static uint16_t loadVoltageRegPref() {
  prefs.begin("cfg", true);
  uint16_t reg = prefs.getUShort("vreg", 76);
  prefs.end();
  return reg;
}

static void saveVoltageRegPref(uint16_t reg) {
  prefs.begin("cfg", false);
  prefs.putUShort("vreg", reg);
  prefs.end();
}

static bool isVoltageRawCandidate(int32_t raw) {
  return raw >= 1500 && raw <= 3000;
}

static uint16_t nextV5Sequence() {
  v5Sequence = (uint16_t)((v5Sequence + 1) & 0xFFFF);
  if (v5Sequence == 0) v5Sequence = 1;
  return v5Sequence;
}

static bool tryProvisionWiFiOverSerial(uint32_t timeoutMs) {
  Serial.println("Send: WIFI <ssid> <password>");
  uint32_t start = millis();
  while ((millis() - start) < timeoutMs) {
    if (!Serial.available()) {
      delay(25);
      continue;
    }

    String line = Serial.readStringUntil('\n');
    line.trim();
    if (line.length() == 0) continue;
    if (!line.startsWith("WIFI ")) continue;

    line.remove(0, 5);
    int sep = line.indexOf(' ');
    if (sep <= 0) continue;

    String ssid = line.substring(0, sep);
    String pass = line.substring(sep + 1);
    ssid.trim();
    pass.trim();
    if (ssid.length() == 0) continue;

    saveWiFiCreds(ssid, pass);
    Serial.print("WiFi saved, SSID=");
    Serial.println(wifiSsid);
    return true;
  }
  return false;
}

static uint16_t crc16Modbus(const uint8_t* data, size_t length) {
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < length; i++) {
    crc ^= data[i];
    for (uint8_t j = 0; j < 8; j++) {
      if (crc & 1) {
        crc = (crc >> 1) ^ 0xA001;
      } else {
        crc >>= 1;
      }
    }
  }
  return crc;
}

static uint8_t v5Checksum(const uint8_t* frame, size_t length) {
  uint32_t sum = 0;
  if (length < 3) return 0;
  for (size_t i = 1; i < length - 2; i++) sum += frame[i];
  return (uint8_t)(sum & 0xFF);
}

static void hexDump(const uint8_t* data, size_t length) {
  for (size_t i = 0; i < length; i++) {
    if (i) Serial.print(' ');
    if (data[i] < 16) Serial.print('0');
    Serial.print(data[i], HEX);
  }
  Serial.println();
}

static bool readExact(WiFiClient& client, uint8_t* out, size_t length, uint32_t timeoutMs) {
  size_t got = 0;
  uint32_t start = millis();
  while (got < length && (millis() - start) < timeoutMs) {
    int available = client.available();
    if (available <= 0) {
      delay(5);
      continue;
    }
    int n = client.read(out + got, (int)min((size_t)available, length - got));
    if (n > 0) got += (size_t)n;
  }
  return got == length;
}

static bool readV5Frame(WiFiClient& client, uint8_t* buffer, size_t bufferCap, size_t& outLen) {
  uint8_t hdr[3];
  if (!readExact(client, hdr, sizeof(hdr), 2000)) return false;
  if (hdr[0] != 0xA5) return false;

  uint16_t payloadLen = (uint16_t)hdr[1] | ((uint16_t)hdr[2] << 8);
  size_t totalLen = (size_t)payloadLen + 13;
  if (totalLen > bufferCap) return false;

  buffer[0] = hdr[0];
  buffer[1] = hdr[1];
  buffer[2] = hdr[2];

  if (!readExact(client, buffer + 3, totalLen - 3, 5000)) return false;
  outLen = totalLen;
  return true;
}

static bool buildModbusReadHolding(uint16_t reg, uint16_t quantity, uint8_t* out, size_t outCap, size_t& outLen) {
  if (outCap < 8) return false;
  out[0] = MODBUS_SLAVE_ID;
  out[1] = 0x03;
  out[2] = (uint8_t)(reg >> 8);
  out[3] = (uint8_t)(reg & 0xFF);
  out[4] = (uint8_t)(quantity >> 8);
  out[5] = (uint8_t)(quantity & 0xFF);
  uint16_t crc = crc16Modbus(out, 6);
  out[6] = (uint8_t)(crc & 0xFF);
  out[7] = (uint8_t)(crc >> 8);
  outLen = 8;
  return true;
}

static bool buildV5Request(const uint8_t* modbusFrame, size_t modbusLen, uint8_t* out, size_t outCap, size_t& outLen) {
  uint16_t payloadLen = (uint16_t)(15 + modbusLen);
  size_t totalLen = (size_t)payloadLen + 13;
  if (outCap < totalLen) return false;

  out[0] = 0xA5;
  out[1] = (uint8_t)(payloadLen & 0xFF);
  out[2] = (uint8_t)(payloadLen >> 8);
  out[3] = 0x10;
  out[4] = 0x45;
  out[5] = (uint8_t)(v5Sequence & 0xFF);
  out[6] = (uint8_t)(v5Sequence >> 8);
  out[7] = (uint8_t)(LOGGER_SERIAL & 0xFF);
  out[8] = (uint8_t)((LOGGER_SERIAL >> 8) & 0xFF);
  out[9] = (uint8_t)((LOGGER_SERIAL >> 16) & 0xFF);
  out[10] = (uint8_t)((LOGGER_SERIAL >> 24) & 0xFF);
  out[11] = 0x02;
  out[12] = 0x00;
  out[13] = 0x00;
  for (uint8_t i = 0; i < 12; i++) out[14 + i] = 0x00;

  memcpy(out + 26, modbusFrame, modbusLen);

  out[totalLen - 2] = 0x00;
  out[totalLen - 1] = 0x15;
  out[totalLen - 2] = v5Checksum(out, totalLen);
  outLen = totalLen;
  return true;
}

static bool parseModbusHoldingResponse(const uint8_t* frame, size_t len, uint16_t* outRegs, uint16_t outRegsCap, uint16_t& outCount) {
  if (len < 5) return false;
  if (frame[0] != MODBUS_SLAVE_ID) return false;
  if (frame[1] != 0x03) return false;
  uint8_t byteCount = frame[2];
  if ((size_t)(3 + byteCount + 2) > len) return false;
  uint16_t crcCalc = crc16Modbus(frame, 3 + byteCount);
  uint16_t crcRecv = (uint16_t)frame[3 + byteCount] | ((uint16_t)frame[3 + byteCount + 1] << 8);
  if (crcCalc != crcRecv) return false;
  if ((byteCount % 2) != 0) return false;
  uint16_t regCount = (uint16_t)(byteCount / 2);
  if (regCount > outRegsCap) return false;

  for (uint16_t i = 0; i < regCount; i++) {
    uint8_t hi = frame[3 + i * 2];
    uint8_t lo = frame[3 + i * 2 + 1];
    outRegs[i] = (uint16_t)((hi << 8) | lo);
  }
  outCount = regCount;
  return true;
}

static bool extractModbusFromV5(const uint8_t* v5, size_t v5Len, uint8_t* out, size_t outCap, size_t& outLen) {
  if (v5Len < 14) return false;
  if (v5[0] != 0xA5) return false;
  if (v5[v5Len - 1] != 0x15) return false;

  uint16_t payloadLen = (uint16_t)v5[1] | ((uint16_t)v5[2] << 8);
  size_t expectedTotal = (size_t)payloadLen + 13;
  if (expectedTotal != v5Len) return false;

  uint16_t control = (uint16_t)v5[3] | ((uint16_t)v5[4] << 8);
  if (control == 0x4710) return false;
  if (control != 0x1510) return false;

  uint32_t logger = (uint32_t)v5[7] | ((uint32_t)v5[8] << 8) | ((uint32_t)v5[9] << 16) | ((uint32_t)v5[10] << 24);
  if (logger != LOGGER_SERIAL) return false;

  uint8_t chk = v5Checksum(v5, v5Len);
  if (chk != v5[v5Len - 2]) return false;

  uint8_t frameType = v5[11];
  if (frameType != 0x02) return false;

  size_t maxOff = (v5Len >= 4) ? (v5Len - 4) : 0;
  for (size_t off = 0; off <= maxOff; off++) {
    if (v5[off] != MODBUS_SLAVE_ID) continue;
    uint8_t fc = v5[off + 1];
    if (fc == 0x03) {
      uint8_t byteCount = v5[off + 2];
      if ((byteCount % 2) != 0) continue;
      size_t pduLen = (size_t)3 + (size_t)byteCount;
      size_t frameLen = pduLen + 2;
      if (off + frameLen > v5Len - 2) continue;
      uint16_t crcCalc = crc16Modbus(v5 + off, pduLen);
      uint16_t crcRecv = (uint16_t)v5[off + pduLen] | ((uint16_t)v5[off + pduLen + 1] << 8);
      if (crcCalc != crcRecv) continue;
      if (frameLen > outCap) continue;
      memcpy(out, v5 + off, frameLen);
      outLen = frameLen;
      return true;
    } else if ((fc & 0x80) && (off + 5 <= v5Len - 2)) {
      size_t frameLen = 5;
      uint16_t crcCalc = crc16Modbus(v5 + off, 3);
      uint16_t crcRecv = (uint16_t)v5[off + 3] | ((uint16_t)v5[off + 4] << 8);
      if (crcCalc != crcRecv) continue;
      if (frameLen > outCap) continue;
      memcpy(out, v5 + off, frameLen);
      outLen = frameLen;
      return true;
    }
  }

  return false;
}

static void selfTestParser() {
  const uint8_t ack29[] = {0xA5, 0x10, 0x00, 0x10, 0x15, 0x01, 0xD4, 0x15, 0xE4, 0xA4, 0xAD, 0x00, 0x01, 0x89, 0x0C, 0x89, 0x02, 0x0F, 0x0E, 0x00, 0x00, 0x1A, 0x7E, 0xFE, 0x66, 0x01, 0x00, 0x8F, 0x15};
  const uint8_t counter14[] = {0xA5, 0x01, 0x00, 0x10, 0x47, 0x01, 0xE3, 0x15, 0xE4, 0xA4, 0xAD, 0x00, 0x86, 0x15};
  const uint8_t data34[] = {0xA5, 0x15, 0x00, 0x10, 0x15, 0xFD, 0x94, 0x15, 0xE4, 0xA4, 0xAD, 0x02, 0x01, 0xBC, 0xB9, 0x88, 0x02, 0x2B, 0x0F, 0x00, 0x00, 0xCE, 0x7D, 0xFE, 0x66, 0x01, 0x03, 0x02, 0x02, 0x26, 0x38, 0xFE, 0x64, 0x15};

  uint8_t mb[64];
  size_t mbLen = 0;

  bool gotAck = extractModbusFromV5(ack29, sizeof(ack29), mb, sizeof(mb), mbLen);
  Serial.print("SELFTEST ack29 modbus=");
  Serial.println(gotAck ? "YES" : "NO");

  bool gotCounter = extractModbusFromV5(counter14, sizeof(counter14), mb, sizeof(mb), mbLen);
  Serial.print("SELFTEST counter14 modbus=");
  Serial.println(gotCounter ? "YES" : "NO");

  bool gotData = extractModbusFromV5(data34, sizeof(data34), mb, sizeof(mb), mbLen);
  Serial.print("SELFTEST data34 modbus=");
  Serial.print(gotData ? "YES" : "NO");
  Serial.print(" mbLen=");
  Serial.println((unsigned)mbLen);

  if (gotData) {
    Serial.print("SELFTEST mb=");
    hexDump(mb, mbLen);
    uint16_t regs[8];
    uint16_t count = 0;
    bool ok = parseModbusHoldingResponse(mb, mbLen, regs, 8, count);
    Serial.print("SELFTEST mbParse=");
    Serial.print(ok ? "OK" : "FAIL");
    Serial.print(" count=");
    Serial.print((unsigned)count);
    if (ok && count >= 1) {
      Serial.print(" reg0=");
      Serial.print(regs[0]);
    }
    Serial.println();
  }
}

static bool solarmanReadHolding(uint16_t reg, uint16_t quantity, uint16_t* outRegs, uint16_t outRegsCap, uint16_t& outCount) {
  WiFiClient client;
  client.setTimeout(5);
  if (!client.connect(INVERTER_IP, INVERTER_PORT)) {
    Serial.println("TCP connect failed");
    return false;
  }

  uint8_t mbReq[32];
  size_t mbReqLen = 0;
  if (!buildModbusReadHolding(reg, quantity, mbReq, sizeof(mbReq), mbReqLen)) return false;

  nextV5Sequence();
  uint8_t v5Req[128];
  size_t v5ReqLen = 0;
  if (!buildV5Request(mbReq, mbReqLen, v5Req, sizeof(v5Req), v5ReqLen)) return false;

  Serial.print("V5 REQ: ");
  hexDump(v5Req, v5ReqLen);

  if (client.write(v5Req, v5ReqLen) != (int)v5ReqLen) {
    Serial.println("TCP write failed");
    return false;
  }

  uint8_t v5Resp[256];
  size_t v5RespLen = 0;
  bool ok = false;

  uint32_t deadline = millis() + 20000;
  uint16_t framesRead = 0;
  while ((int32_t)(millis() - deadline) < 0) {
    if (client.available() < 3) {
      delay(10);
      continue;
    }
    if (!readV5Frame(client, v5Resp, sizeof(v5Resp), v5RespLen)) {
      Serial.println("V5 read failed");
      break;
    }
    framesRead++;

    Serial.print("V5 RESP: ");
    hexDump(v5Resp, v5RespLen);

    uint8_t mbResp[128];
    size_t mbRespLen = 0;
    if (!extractModbusFromV5(v5Resp, v5RespLen, mbResp, sizeof(mbResp), mbRespLen)) {
      continue;
    }

    Serial.print("MB RESP: ");
    hexDump(mbResp, mbRespLen);

    uint16_t count = 0;
    if (!parseModbusHoldingResponse(mbResp, mbRespLen, outRegs, outRegsCap, count)) {
      Serial.println("MB parse failed");
      break;
    }

    outCount = count;
    ok = true;
    break;
  }
  Serial.print("Frames read: ");
  Serial.println(framesRead);

  client.stop();
  return ok;
}

static void connectWiFi() {
  if (wifiSsid.length() == 0) {
    Serial.println("No WiFi credentials");
    return;
  }
  WiFi.mode(WIFI_STA);
  WiFi.begin(wifiSsid.c_str(), wifiPassword.c_str());

  uint32_t start = millis();
  while (WiFi.status() != WL_CONNECTED && (millis() - start) < 20000) {
    delay(250);
    Serial.print('.');
  }
  Serial.println();

  if (WiFi.status() == WL_CONNECTED) {
    Serial.print("WiFi OK, IP=");
    Serial.println(WiFi.localIP());
  } else {
    Serial.println("WiFi connect timeout");
  }
}

static void pollInverterOnce() {
  uint16_t regs[8];
  uint16_t count = 0;

  bool okLoad = solarmanReadHolding(178, 1, regs, 8, count);
  int32_t loadW = -1;
  if (okLoad && count >= 1) loadW = regs[0];

  uint16_t vregUsed = voltageReg;
  int32_t voltRaw = -1;
  bool okVolt = solarmanReadHolding(voltageReg, 1, regs, 8, count);
  if (okVolt && count >= 1) voltRaw = regs[0];

  if (!isVoltageRawCandidate(voltRaw)) {
    const uint16_t candidates[] = {150, 76, 75, 77};
    for (size_t i = 0; i < sizeof(candidates) / sizeof(candidates[0]); i++) {
      uint16_t reg = candidates[i];
      if (reg == voltageReg) continue;
      bool ok = solarmanReadHolding(reg, 1, regs, 8, count);
      if (!ok || count < 1) continue;
      int32_t raw = regs[0];
      if (!isVoltageRawCandidate(raw)) continue;
      voltRaw = raw;
      vregUsed = reg;
      if (voltageReg != reg) {
        Serial.print("VREG_SWITCH ");
        Serial.print(voltageReg);
        Serial.print("->");
        Serial.print(reg);
        Serial.print(" raw=");
        Serial.println(raw);
        voltageReg = reg;
        saveVoltageRegPref(reg);
      }
      okVolt = true;
      break;
    }
  }

  bool grid = isVoltageRawCandidate(voltRaw);
  lastLoadW = loadW;
  lastVoltRaw = voltRaw;
  lastGrid = grid;
  lastPollOk = okLoad && okVolt;
  lastVregUsed = vregUsed;
  lastPollMs = millis();
  setGridLedState(grid);

  Serial.print("t=");
  Serial.print(lastPollMs);
  Serial.print(" seq=");
  Serial.print(v5Sequence);
  Serial.print(" load_ok=");
  Serial.print(okLoad ? 1 : 0);
  Serial.print(" load=");
  Serial.print(loadW);
  Serial.print(" volt_ok=");
  Serial.print(okVolt ? 1 : 0);
  Serial.print(" vreg=");
  Serial.print(vregUsed);
  Serial.print(" vraw=");
  Serial.print(voltRaw);
  Serial.print(" volt=");
  if (voltRaw >= 0) {
    Serial.print((float)voltRaw * 0.1f, 1);
  } else {
    Serial.print(-1);
  }
  Serial.print(" grid=");
  Serial.println(grid ? "ON" : "OFF");
}

void setup() {
  Serial.begin(115200);
  Serial.setTimeout(60000);
  delay(200);
  Serial.println();
  Serial.println("ESP32 Solarman V5 probe");
  u8g2.begin();
  u8g2.setContrast(255);
  pinMode(LED_NO_GRID_PIN, OUTPUT);
  digitalWrite(LED_NO_GRID_PIN, LOW);
  ledPwmBegin();
  setGridLedState(false);
  selfTestParser();
  voltageReg = loadVoltageRegPref();
  loadWiFiCreds();
  if (wifiSsid.length() == 0) {
    tryProvisionWiFiOverSerial(120000);
  }
  connectWiFi();
  drawScreen(lastLoadW, lastVoltRaw, lastGrid, "BOOT");
}

void loop() {
  updateLedAnimation();

  if (WiFi.status() != WL_CONNECTED) {
    setGridLedState(false);
    if ((uint32_t)(millis() - lastDisplayMs) >= 250) {
      drawScreen(lastLoadW, lastVoltRaw, lastGrid, "WIFI");
      lastDisplayMs = millis();
    }
    connectWiFi();
    delay(50);
    return;
  }

  uint32_t now = millis();
  if (lastPollMs == 0 || (uint32_t)(now - lastPollMs) >= 60000UL) {
    pollInverterOnce();
  }

  if ((uint32_t)(now - lastDisplayMs) >= 250) {
    drawScreen(lastLoadW, lastVoltRaw, lastGrid, lastPollOk ? "OK" : "ERR");
    lastDisplayMs = now;
  }

  delay(5);
}
