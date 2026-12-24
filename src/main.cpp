#include <Arduino.h>
#include <SPI.h>
#include <TFT_eSPI.h>
#include <XPT2046_Touchscreen.h>
#include <BluetoothSerial.h>
#include <Preferences.h>

// ============================================================================
// Hardware Pinout: ESP32-2432S028 (CYD / HW-458 2-USB)
// ============================================================================
#define XPT2046_IRQ   36
#define XPT2046_MOSI  32
#define XPT2046_MISO  39
#define XPT2046_CLK   25
#define XPT2046_CS    33

#define TFT_BL_PIN    21
#define BOOT_BTN_PIN  0

// Rear RGB LED (Active LOW on CYD)
#define RGB_R_PIN     4
#define RGB_G_PIN     16
#define RGB_B_PIN     17

#ifndef BOARD_VARIANT
#define BOARD_VARIANT "CYD-OBD2"
#endif

// ============================================================================
// UI Palette (RGB565 Dark Motorsport Theme)
// ============================================================================
#define COL_BG          0x0841  // Deep dark navy-black
#define COL_HEADER      0x10A3  // Slate header bar
#define COL_CARD        0x10C4  // Card background
#define COL_CARD_BORDER 0x2987  // Subtle steel border
#define COL_TEXT_MAIN   0xFFFF  // Crisp white
#define COL_TEXT_DIM    0x8C71  // Muted cool gray
#define COL_CYAN        0x07FF  // Accent cyan
#define COL_GREEN       0x07E8  // Emerald green
#define COL_AMBER       0xFD20  // Warning amber
#define COL_RED         0xF862  // Alert red
#define COL_BLUE        0x3C9F  // Cold / BT blue
#define COL_BAR_BG      0x2125  // Inactive gauge bar segment

// ============================================================================
// Shared OBD-II Telemetry State
// ============================================================================
enum BtState : uint8_t {
  BT_IDLE = 0,
  BT_SCANNING,
  BT_CONNECTING,
  BT_INIT_ELM,
  BT_CONNECTED,
  BT_ERROR
};

struct ObdData {
  int   speedKmh     = 0;      // PID 010D (0..255 km/h)
  int   rpm          = 0;      // PID 010C (0..8000 RPM)
  int   coolantC     = 0;      // PID 0105 (-40..215 C)
  float batteryV     = 0.0f;   // ATRV or PID 0142 (V)
  int   intakeC      = 0;      // PID 010F (-40..215 C)
  int   engineLoad   = 0;      // PID 0104 (0..100 %)
  bool  hasSpeed     = false;
  bool  hasRpm       = false;
  bool  hasCoolant   = false;
  bool  hasBattery   = false;
  bool  hasIntake    = false;
  bool  hasLoad      = false;
  BtState btState    = BT_IDLE;
  char  btStatus[28] = "STARTING...";
  uint32_t lastUpdateMs = 0;
};

// ============================================================================
// Global Objects & Synchronization
// ============================================================================
TFT_eSPI tft = TFT_eSPI();
TFT_eSprite bigSprite = TFT_eSprite(&tft);
TFT_eSprite smallSprite = TFT_eSprite(&tft);

SPIClass touchSPI(VSPI);
XPT2046_Touchscreen ts(XPT2046_CS, XPT2046_IRQ);

BluetoothSerial SerialBT;
Preferences prefs;

portMUX_TYPE dataMux = portMUX_INITIALIZER_UNLOCKED;
ObdData gObd;

// Persistent & Runtime Settings
volatile bool gDemoMode = false;
volatile bool gForceReconnect = false;
uint8_t gRotation = 1;       // 1 or 3 (landscape)
bool    gInvertColor = false;
bool    gSettingsOpen = false;

// Cached UI values to avoid unnecessary redraws
int     prevSpeed = -999;
int     prevRpm = -999;
int     prevRpmSegs = -1;
int     prevCoolant = -999;
int     prevBatDeci = -999;
int     prevIntake = -999;
int     prevLoad = -999;
int     prevBtState = -1;
String  prevStatusText = "";
bool    prevDemoMode = false;

// ============================================================================
// Helper: RGB LED Control (Active LOW)
// ============================================================================
void setRgbLed(bool r, bool g, bool b) {
  digitalWrite(RGB_R_PIN, r ? LOW : HIGH);
  digitalWrite(RGB_G_PIN, g ? LOW : HIGH);
  digitalWrite(RGB_B_PIN, b ? LOW : HIGH);
}

// ============================================================================
// Helper: Safe OBD Data Access
// ============================================================================
void setBtStatus(BtState st, const char* msg) {
  portENTER_CRITICAL(&dataMux);
  gObd.btState = st;
  strncpy(gObd.btStatus, msg, sizeof(gObd.btStatus) - 1);
  gObd.btStatus[sizeof(gObd.btStatus) - 1] = '\0';
  portEXIT_CRITICAL(&dataMux);
}

ObdData readObdSnapshot() {
  ObdData snap;
  portENTER_CRITICAL(&dataMux);
  snap = gObd;
  portEXIT_CRITICAL(&dataMux);
  return snap;
}

// ============================================================================
// ELM327 Command & Response Parser
// ============================================================================
String sendElmCommand(const char* cmd, uint32_t timeoutMs = 900) {
  while (SerialBT.available()) {
    SerialBT.read();
  }
  SerialBT.print(cmd);
  SerialBT.print('\r');

  String resp;
  resp.reserve(96);
  uint32_t start = millis();

  while (millis() - start < timeoutMs) {
    if (!SerialBT.connected()) {
      return "";
    }
    while (SerialBT.available()) {
      char c = (char)SerialBT.read();
      if (c == '>') {
        return resp;
      }
      if (c != '\0') {
        resp += c;
      }
    }
    vTaskDelay(pdMS_TO_TICKS(5));
  }
  return resp;
}

int hexNibble(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'A' && c <= 'F') return 10 + (c - 'A');
  if (c >= 'a' && c <= 'f') return 10 + (c - 'a');
  return -1;
}

bool parsePidBytes(const String& raw, const char* pidHex, uint8_t* outBytes, int count) {
  String clean;
  clean.reserve(raw.length());
  for (size_t i = 0; i < raw.length(); i++) {
    char c = raw[i];
    if (isxdigit((unsigned char)c)) {
      clean += (char)toupper((unsigned char)c);
    }
  }

  String marker = String("41") + pidHex;
  int idx = clean.indexOf(marker);
  if (idx < 0) return false;

  int pos = idx + marker.length();
  if (pos + count * 2 > (int)clean.length()) return false;

  for (int i = 0; i < count; i++) {
    int hi = hexNibble(clean[pos + i * 2]);
    int lo = hexNibble(clean[pos + i * 2 + 1]);
    if (hi < 0 || lo < 0) return false;
    outBytes[i] = (uint8_t)((hi << 4) | lo);
  }
  return true;
}

bool parseVoltageText(const String& raw, float& outV) {
  int len = raw.length();
  for (int i = 0; i < len; i++) {
    if (isdigit((unsigned char)raw[i])) {
      String num;
      while (i < len && (isdigit((unsigned char)raw[i]) || raw[i] == '.')) {
        num += raw[i++];
      }
      float v = num.toFloat();
      if (v >= 6.0f && v <= 19.0f) {
        outV = v;
        return true;
      }
    }
  }
  return false;
}

bool initElm327() {
  setBtStatus(BT_INIT_ELM, "INIT ELM327...");
  String r = sendElmCommand("ATZ", 1800);
  if (r.length() == 0) {
    // Some clones don't reply cleanly to ATZ first time; retry once
    vTaskDelay(pdMS_TO_TICKS(300));
    r = sendElmCommand("ATZ", 1800);
  }
  sendElmCommand("ATE0", 600);  // Echo off
  sendElmCommand("ATL0", 600);  // Linefeeds off
  sendElmCommand("ATS0", 600);  // Spaces off
  sendElmCommand("ATH0", 600);  // Headers off
  sendElmCommand("ATSP0", 800); // Auto protocol

  // Quick check if adapter responds
  String rv = sendElmCommand("ATRV", 1000);
  float v = 0;
  if (parseVoltageText(rv, v)) {
    portENTER_CRITICAL(&dataMux);
    gObd.batteryV = v;
    gObd.hasBattery = true;
    portEXIT_CRITICAL(&dataMux);
  }
  // Probe ECU with supported PIDs
  sendElmCommand("0100", 2500);
  return SerialBT.connected();
}

bool isLikelyElmName(const String& name) {
  String up = name;
  up.toUpperCase();
  return up.indexOf("OBD") >= 0 ||
         up.indexOf("ELM") >= 0 ||
         up.indexOf("V-LINK") >= 0 ||
         up.indexOf("VLINK") >= 0 ||
         up.indexOf("VGATE") >= 0 ||
         up.indexOf("KONNWEI") >= 0 ||
         up.indexOf("AUTEL") >= 0 ||
         up.indexOf("CAR") >= 0;
}

bool connectToElm327() {
  // 1. Try saved MAC address first (fastest reconnect in car)
  uint8_t savedMac[6] = {0};
  bool hasSavedMac = (prefs.getBytes("bt_mac", savedMac, 6) == 6);
  if (hasSavedMac) {
    setBtStatus(BT_CONNECTING, "CONNECTING SAVED...");
    SerialBT.setPin("1234");
    if (SerialBT.connect(savedMac)) {
      return true;
    }
  }

  // 2. Bluetooth Discovery scan to locate ELM327 adapter
  setBtStatus(BT_SCANNING, "SCANNING ELM327...");
  BTScanResults* results = SerialBT.discover(4500);
  if (results && results->getCount() > 0) {
    for (int i = 0; i < results->getCount(); i++) {
      if (gDemoMode) return false;
      BTAdvertisedDevice* dev = results->getDevice(i);
      if (!dev) continue;
      String name = dev->getName().c_str();
      Serial.printf("[BT] Found: %s (%s)\n", name.c_str(), dev->getAddress().toString().c_str());

      if (isLikelyElmName(name)) {
        char msg[28];
        snprintf(msg, sizeof(msg), "PAIR %.18s", name.c_str());
        setBtStatus(BT_CONNECTING, msg);

        uint8_t addr[6];
        memcpy(addr, dev->getAddress().getNative(), 6);

        SerialBT.setPin("1234");
        if (SerialBT.connect(addr)) {
          prefs.putBytes("bt_mac", addr, 6);
          return true;
        }
        SerialBT.setPin("0000");
        if (SerialBT.connect(addr)) {
          prefs.putBytes("bt_mac", addr, 6);
          return true;
        }
      }
    }
  }

  // 3. Fallback: try common default names directly
  const char* commonNames[] = {"OBDII", "ELM327", "OBD-II", "V-LINK"};
  for (const char* target : commonNames) {
    if (gDemoMode) return false;
    char msg[28];
    snprintf(msg, sizeof(msg), "TRYING %s...", target);
    setBtStatus(BT_CONNECTING, msg);
    SerialBT.setPin("1234");
    if (SerialBT.connect(target)) {
      return true;
    }
  }

  return false;
}

// ============================================================================
// Core 0 Task: Bluetooth ELM327 Connection & Polling
// ============================================================================
void obdTask(void* pvParameters) {
  (void)pvParameters;
  uint32_t cycle = 0;
  uint32_t failCount = 0;

  // Start Bluetooth in Master mode
  if (!SerialBT.begin("CYD-OBD2", true)) {
    setBtStatus(BT_ERROR, "BT INIT FAILED");
    vTaskDelete(nullptr);
    return;
  }

  for (;;) {
    if (gDemoMode) {
      if (SerialBT.connected()) {
        SerialBT.disconnect();
      }
      setBtStatus(BT_IDLE, "DEMO SIMULATION");
      vTaskDelay(pdMS_TO_TICKS(200));
      continue;
    }

    if (gForceReconnect) {
      gForceReconnect = false;
      if (SerialBT.connected()) {
        SerialBT.disconnect();
      }
      prefs.remove("bt_mac");
      vTaskDelay(pdMS_TO_TICKS(300));
    }

    if (!SerialBT.connected()) {
      if (connectToElm327()) {
        if (initElm327()) {
          failCount = 0;
          setBtStatus(BT_CONNECTED, "OBD2 CONNECTED");
        } else {
          SerialBT.disconnect();
          setBtStatus(BT_ERROR, "ELM INIT RETRY...");
        }
      } else {
        setBtStatus(BT_ERROR, "NO ELM327 FOUND");
        vTaskDelay(pdMS_TO_TICKS(2500));
      }
      continue;
    }

    // Connected: Poll fast PIDs every loop, slow PIDs every 3rd loop
    uint8_t b[2];
    bool anyOk = false;

    // 1. Speed (PID 01 0D)
    String r = sendElmCommand("010D", 650);
    if (parsePidBytes(r, "0D", b, 1)) {
      portENTER_CRITICAL(&dataMux);
      gObd.speedKmh = b[0];
      gObd.hasSpeed = true;
      gObd.lastUpdateMs = millis();
      portEXIT_CRITICAL(&dataMux);
      anyOk = true;
    }

    // 2. RPM (PID 01 0C)
    r = sendElmCommand("010C", 650);
    if (parsePidBytes(r, "0C", b, 2)) {
      int rpmVal = ((int)b[0] * 256 + (int)b[1]) / 4;
      portENTER_CRITICAL(&dataMux);
      gObd.rpm = rpmVal;
      gObd.hasRpm = true;
      gObd.lastUpdateMs = millis();
      portEXIT_CRITICAL(&dataMux);
      anyOk = true;
    }

    // 3. Engine Load (PID 01 04)
    r = sendElmCommand("0104", 650);
    if (parsePidBytes(r, "04", b, 1)) {
      int loadPct = ((int)b[0] * 100) / 255;
      portENTER_CRITICAL(&dataMux);
      gObd.engineLoad = loadPct;
      gObd.hasLoad = true;
      gObd.lastUpdateMs = millis();
      portEXIT_CRITICAL(&dataMux);
      anyOk = true;
    }

    // Slower-changing sensors: stagger 1 per cycle to keep Speed/RPM snappy
    uint8_t slowSlot = cycle % 3;
    if (slowSlot == 0) {
      // 4. Coolant Temp (PID 01 05)
      r = sendElmCommand("0105", 650);
      if (parsePidBytes(r, "05", b, 1)) {
        portENTER_CRITICAL(&dataMux);
        gObd.coolantC = (int)b[0] - 40;
        gObd.hasCoolant = true;
        gObd.lastUpdateMs = millis();
        portEXIT_CRITICAL(&dataMux);
        anyOk = true;
      }
    } else if (slowSlot == 1) {
      // 5. Battery Voltage (ATRV, fallback to PID 01 42)
      r = sendElmCommand("ATRV", 650);
      float volts = 0.0f;
      bool vOk = parseVoltageText(r, volts);
      if (!vOk) {
        r = sendElmCommand("0142", 650);
        if (parsePidBytes(r, "42", b, 2)) {
          volts = ((int)b[0] * 256 + (int)b[1]) / 1000.0f;
          vOk = true;
        }
      }
      if (vOk) {
        portENTER_CRITICAL(&dataMux);
        gObd.batteryV = volts;
        gObd.hasBattery = true;
        gObd.lastUpdateMs = millis();
        portEXIT_CRITICAL(&dataMux);
        anyOk = true;
      }
    } else {
      // 6. Intake Air Temp (PID 01 0F)
      r = sendElmCommand("010F", 650);
      if (parsePidBytes(r, "0F", b, 1)) {
        portENTER_CRITICAL(&dataMux);
        gObd.intakeC = (int)b[0] - 40;
        gObd.hasIntake = true;
        gObd.lastUpdateMs = millis();
        portEXIT_CRITICAL(&dataMux);
        anyOk = true;
      }
    }

    if (anyOk) {
      failCount = 0;
      setBtStatus(BT_CONNECTED, "OBD2 LIVE");
    } else {
      failCount++;
      if (failCount >= 8) {
        setBtStatus(BT_ERROR, "ECU NO DATA");
      }
      if (failCount >= 20) {
        SerialBT.disconnect();
        failCount = 0;
      }
    }

    cycle++;
    vTaskDelay(pdMS_TO_TICKS(30));
  }
}

// ============================================================================
// Demo Data Generator (for desk testing without car)
// ============================================================================
ObdData generateDemoData() {
  static float t = 0.0f;
  t += 0.045f;

  ObdData d;
  d.btState = BT_IDLE;
  strcpy(d.btStatus, "DEMO MODE");

  // Smooth realistic driving wave: acceleration + gear shifts
  float speedWave = 68.0f + 56.0f * sinf(t * 0.45f) + 12.0f * sinf(t * 1.1f);
  d.speedKmh = constrain((int)speedWave, 0, 180);

  // Sawtooth-ish RPM curve across simulated gears
  int gear = (d.speedKmh < 30) ? 1 : (d.speedKmh < 60) ? 2 : (d.speedKmh < 95) ? 3 : 4;
  float gearRatio = (gear == 1) ? 95.0f : (gear == 2) ? 62.0f : (gear == 3) ? 45.0f : 34.0f;
  d.rpm = constrain((int)(850 + d.speedKmh * gearRatio + 350.0f * sinf(t * 1.7f)), 780, 6800);

  d.coolantC   = constrain((int)(88 + 8 * sinf(t * 0.18f)), 70, 105);
  d.batteryV   = 13.9f + 0.4f * sinf(t * 0.3f);
  d.intakeC    = constrain((int)(34 + 6 * sinf(t * 0.25f)), 24, 58);
  d.engineLoad = constrain((int)(22 + (d.rpm / 95.0f) + 12.0f * sinf(t * 0.9f)), 10, 96);

  d.hasSpeed = d.hasRpm = d.hasCoolant = d.hasBattery = d.hasIntake = d.hasLoad = true;
  return d;
}

// ============================================================================
// UI Drawing: Static Layout & Dynamic Card Updaters
// ============================================================================
void invalidateCache() {
  prevSpeed = prevRpm = prevRpmSegs = prevCoolant = prevBatDeci = prevIntake = prevLoad = -999;
  prevBtState = -1;
  prevStatusText = "";
  prevDemoMode = !gDemoMode;
}

void drawCardFrame(int x, int y, int w, int h, const char* title, const char* unit, uint16_t accent) {
  tft.fillRoundRect(x, y, w, h, 7, COL_CARD);
  tft.drawRoundRect(x, y, w, h, 7, COL_CARD_BORDER);
  // Top accent bar inside card
  tft.fillRect(x + 8, y + 1, 28, 2, accent);

  tft.setTextDatum(TL_DATUM);
  tft.setTextColor(accent, COL_CARD);
  tft.drawString(title, x + 8, y + 5, 2);

  if (unit && unit[0]) {
    tft.setTextDatum(TR_DATUM);
    tft.setTextColor(COL_TEXT_DIM, COL_CARD);
    tft.drawString(unit, x + w - 8, y + 5, 2);
  }
}

void drawStaticDashboard() {
  tft.fillScreen(COL_BG);

  // Header bar (y: 0..20)
  tft.fillRect(0, 0, 320, 21, COL_HEADER);
  tft.drawFastHLine(0, 21, 320, COL_CARD_BORDER);

  // Hero Cards (y: 42..134, h=92)
  drawCardFrame(6,   42, 151, 92, "SPEED", "km/h", COL_CYAN);
  drawCardFrame(163, 42, 151, 92, "RPM",   "r/min", COL_AMBER);

  // Bottom 2x2 Metric Cards (h=46 each)
  drawCardFrame(6,   139, 151, 46, "COOLANT", "C",  COL_BLUE);
  drawCardFrame(163, 139, 151, 46, "BATTERY", "V",  COL_GREEN);
  drawCardFrame(6,   190, 151, 46, "INTAKE",  "C",  COL_CYAN);
  drawCardFrame(163, 190, 151, 46, "ENG LOAD","%",  COL_AMBER);

  invalidateCache();
}

void drawHeaderBar(const ObdData& d) {
  bool statusChanged = (prevBtState != (int)d.btState) ||
                       (prevStatusText != d.btStatus) ||
                       (prevDemoMode != gDemoMode);
  if (!statusChanged) return;

  prevBtState = (int)d.btState;
  prevStatusText = d.btStatus;
  prevDemoMode = gDemoMode;

  tft.fillRect(0, 0, 200, 20, COL_HEADER);

  uint16_t dotCol = COL_AMBER;
  if (gDemoMode) dotCol = COL_CYAN;
  else if (d.btState == BT_CONNECTED) dotCol = COL_GREEN;
  else if (d.btState == BT_ERROR) dotCol = COL_RED;
  else if (d.btState == BT_SCANNING || d.btState == BT_CONNECTING) dotCol = COL_BLUE;

  tft.fillCircle(10, 10, 4, dotCol);
  tft.setTextDatum(ML_DATUM);
  tft.setTextColor(COL_TEXT_MAIN, COL_HEADER);
  tft.drawString(d.btStatus, 20, 11, 2);

  // [DEMO/LIVE] button (x: 204..258, y: 2..18)
  uint16_t modeBg = gDemoMode ? COL_CYAN : 0x2146;
  uint16_t modeFg = gDemoMode ? TFT_BLACK : COL_TEXT_MAIN;
  tft.fillRoundRect(204, 2, 54, 17, 4, modeBg);
  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(modeFg, modeBg);
  tft.drawString(gDemoMode ? "DEMO" : "LIVE", 231, 11, 1);

  // [CFG] button (x: 262..314, y: 2..18)
  tft.fillRoundRect(262, 2, 52, 17, 4, 0x2987);
  tft.setTextColor(COL_TEXT_MAIN, 0x2987);
  tft.drawString("CFG", 288, 11, 1);
}

void drawRpmShiftBar(int rpm) {
  const int totalSegs = 32;
  int lit = constrain(map(rpm, 0, 7200, 0, totalSegs), 0, totalSegs);
  if (lit == prevRpmSegs) return;
  prevRpmSegs = lit;

  const int startX = 6;
  const int y = 25;
  const int segW = 8;
  const int gap = 2;
  const int h = 12;

  for (int i = 0; i < totalSegs; i++) {
    int sx = startX + i * (segW + gap);
    uint16_t col = COL_BAR_BG;
    if (i < lit) {
      if (i < 16)      col = COL_GREEN;
      else if (i < 24) col = COL_AMBER;
      else             col = COL_RED;
    }
    tft.fillRoundRect(sx, y, segW, h, 2, col);
  }
}

void drawProgressBar(int x, int y, int w, int h, int pct, uint16_t fillCol) {
  pct = constrain(pct, 0, 100);
  int fw = (w * pct) / 100;
  tft.fillRoundRect(x, y, w, h, 2, COL_BAR_BG);
  if (fw > 2) {
    tft.fillRoundRect(x, y, fw, h, 2, fillCol);
  }
}

void drawHeroValue(int x, int y, const char* text, uint16_t fgCol) {
  bigSprite.fillSprite(COL_CARD);
  bigSprite.setTextDatum(MC_DATUM);
  bigSprite.setTextColor(fgCol, COL_CARD);
  bigSprite.drawString(text, bigSprite.width() / 2, bigSprite.height() / 2 + 2, 6);
  bigSprite.pushSprite(x, y);
}

void drawSmallMetric(int cardX, int cardY, const char* text, uint16_t fgCol, int pct) {
  smallSprite.fillSprite(COL_CARD);
  smallSprite.setTextDatum(MR_DATUM);
  smallSprite.setTextColor(fgCol, COL_CARD);
  smallSprite.drawString(text, smallSprite.width() - 2, smallSprite.height() / 2, 4);
  smallSprite.pushSprite(cardX + 54, cardY + 12);

  drawProgressBar(cardX + 8, cardY + 38, 135, 4, pct, fgCol);
}

void updateDashboard(const ObdData& d) {
  drawHeaderBar(d);
  drawRpmShiftBar(d.hasRpm ? d.rpm : 0);

  // 1. SPEED
  int spVal = d.hasSpeed ? d.speedKmh : -1;
  if (spVal != prevSpeed) {
    prevSpeed = spVal;
    char buf[10];
    uint16_t col = COL_TEXT_MAIN;
    if (spVal < 0) {
      strcpy(buf, "---");
      col = COL_TEXT_DIM;
    } else {
      snprintf(buf, sizeof(buf), "%d", spVal);
      if (spVal >= 140) col = COL_RED;
      else if (spVal >= 115) col = COL_AMBER;
    }
    drawHeroValue(10, 66, buf, col);
    drawProgressBar(14, 123, 135, 5, spVal > 0 ? map(constrain(spVal, 0, 200), 0, 200, 0, 100) : 0,
                    spVal >= 140 ? COL_RED : COL_CYAN);
  }

  // 2. RPM
  int rpmVal = d.hasRpm ? d.rpm : -1;
  if (rpmVal != prevRpm) {
    prevRpm = rpmVal;
    char buf[10];
    uint16_t col = COL_TEXT_MAIN;
    if (rpmVal < 0) {
      strcpy(buf, "----");
      col = COL_TEXT_DIM;
    } else {
      snprintf(buf, sizeof(buf), "%d", rpmVal);
      if (rpmVal >= 5800) col = COL_RED;
      else if (rpmVal >= 4200) col = COL_AMBER;
    }
    drawHeroValue(167, 66, buf, col);
    drawProgressBar(171, 123, 135, 5, rpmVal > 0 ? map(constrain(rpmVal, 0, 7500), 0, 7500, 0, 100) : 0,
                    rpmVal >= 5800 ? COL_RED : COL_AMBER);
  }

  // 3. COOLANT TEMP
  int clVal = d.hasCoolant ? d.coolantC : -999;
  if (clVal != prevCoolant) {
    prevCoolant = clVal;
    char buf[12];
    uint16_t col = COL_GREEN;
    int pct = 0;
    if (clVal == -999) {
      strcpy(buf, "--");
      col = COL_TEXT_DIM;
    } else {
      snprintf(buf, sizeof(buf), "%d", clVal);
      if (clVal >= 100) col = COL_RED;
      else if (clVal < 60) col = COL_BLUE;
      pct = map(constrain(clVal, 20, 120), 20, 120, 0, 100);
    }
    drawSmallMetric(6, 139, buf, col, pct);
  }

  // 4. BATTERY VOLTAGE
  int batDeci = d.hasBattery ? (int)roundf(d.batteryV * 10.0f) : -999;
  if (batDeci != prevBatDeci) {
    prevBatDeci = batDeci;
    char buf[12];
    uint16_t col = COL_GREEN;
    int pct = 0;
    if (batDeci == -999) {
      strcpy(buf, "--.-");
      col = COL_TEXT_DIM;
    } else {
      snprintf(buf, sizeof(buf), "%.1f", batDeci / 10.0f);
      if (batDeci < 118 || batDeci > 152) col = COL_RED;
      else if (batDeci < 125) col = COL_AMBER;
      pct = map(constrain(batDeci, 105, 150), 105, 150, 0, 100);
    }
    drawSmallMetric(163, 139, buf, col, pct);
  }

  // 5. INTAKE AIR TEMP
  int iatVal = d.hasIntake ? d.intakeC : -999;
  if (iatVal != prevIntake) {
    prevIntake = iatVal;
    char buf[12];
    uint16_t col = COL_CYAN;
    int pct = 0;
    if (iatVal == -999) {
      strcpy(buf, "--");
      col = COL_TEXT_DIM;
    } else {
      snprintf(buf, sizeof(buf), "%d", iatVal);
      if (iatVal >= 60) col = COL_RED;
      else if (iatVal >= 48) col = COL_AMBER;
      pct = map(constrain(iatVal, 10, 80), 10, 80, 0, 100);
    }
    drawSmallMetric(6, 190, buf, col, pct);
  }

  // 6. ENGINE LOAD
  int ldVal = d.hasLoad ? d.engineLoad : -999;
  if (ldVal != prevLoad) {
    prevLoad = ldVal;
    char buf[12];
    uint16_t col = COL_GREEN;
    int pct = 0;
    if (ldVal == -999) {
      strcpy(buf, "--");
      col = COL_TEXT_DIM;
    } else {
      snprintf(buf, sizeof(buf), "%d", ldVal);
      if (ldVal >= 88) col = COL_RED;
      else if (ldVal >= 68) col = COL_AMBER;
      pct = constrain(ldVal, 0, 100);
    }
    drawSmallMetric(163, 190, buf, col, pct);
  }

  // Rear RGB Shift Light & Overheat Alert
  bool overheat = d.hasCoolant && d.coolantC >= 102;
  bool redline  = d.hasRpm && d.rpm >= 6000;
  if (overheat || redline) {
    bool blink = ((millis() / 150) % 2) == 0;
    setRgbLed(blink, false, false);
  } else if (!gDemoMode && (d.btState == BT_SCANNING || d.btState == BT_CONNECTING)) {
    bool pulse = ((millis() / 500) % 2) == 0;
    setRgbLed(false, false, pulse);
  } else {
    setRgbLed(false, false, false);
  }
}

// ============================================================================
// Settings Overlay (Rotate / Invert Color / Reconnect BT)
// ============================================================================
void drawSettingsScreen() {
  tft.fillScreen(COL_BG);
  tft.fillRect(0, 0, 320, 28, COL_HEADER);
  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(COL_CYAN, COL_HEADER);
  tft.drawString("DISPLAY & BT SETTINGS", 160, 14, 2);

  auto drawBtn = [](int x, int y, int w, int h, const char* label, uint16_t bg) {
    tft.fillRoundRect(x, y, w, h, 8, bg);
    tft.drawRoundRect(x, y, w, h, 8, COL_CARD_BORDER);
    tft.setTextDatum(MC_DATUM);
    tft.setTextColor(COL_TEXT_MAIN, bg);
    tft.drawString(label, x + w / 2, y + h / 2, 2);
  };

  drawBtn(16,  42, 288, 38, gRotation == 1 ? "ROTATE 180 DEG  (NOW: NORMAL)" : "ROTATE 180 DEG  (NOW: FLIPPED)", COL_CARD);
  drawBtn(16,  88, 288, 38, gInvertColor   ? "INVERT COLORS   (NOW: ON)"     : "INVERT COLORS   (NOW: OFF)",     COL_CARD);
  drawBtn(16, 134, 288, 38, "RESCAN / RECONNECT ELM327 BT", 0x1A68);
  drawBtn(16, 184, 288, 40, "BACK TO DASHBOARD", 0x04A3);

  tft.setTextDatum(BC_DATUM);
  tft.setTextColor(COL_TEXT_DIM, COL_BG);
  tft.drawString(BOARD_VARIANT " | BOOT=Demo / Hold=Invert", 160, 238, 1);
}

// ============================================================================
// Touchscreen & BOOT Button Input Handling
// ============================================================================
void applyDisplayConfig() {
  tft.setRotation(gRotation);
  tft.invertDisplay(gInvertColor);
  ts.setRotation(gRotation);
}

void handleTouch() {
  static uint32_t lastTouchMs = 0;
  if (!ts.tirqTouched() || !ts.touched()) return;
  if (millis() - lastTouchMs < 320) return;

  TS_Point p = ts.getPoint();
  if (p.z < 200) return;
  lastTouchMs = millis();

  int tx = constrain(map(p.x, 200, 3750, 0, 320), 0, 319);
  int ty = constrain(map(p.y, 240, 3800, 0, 240), 0, 239);
  Serial.printf("[TOUCH] raw(%d,%d) -> screen(%d,%d)\n", p.x, p.y, tx, ty);

  if (gSettingsOpen) {
    if (ty >= 40 && ty <= 82) {
      gRotation = (gRotation == 1) ? 3 : 1;
      prefs.putUChar("rot", gRotation);
      applyDisplayConfig();
      drawSettingsScreen();
    } else if (ty >= 86 && ty <= 128) {
      gInvertColor = !gInvertColor;
      prefs.putBool("inv", gInvertColor);
      applyDisplayConfig();
      drawSettingsScreen();
    } else if (ty >= 132 && ty <= 174) {
      gDemoMode = false;
      prefs.putBool("demo", false);
      gForceReconnect = true;
      gSettingsOpen = false;
      drawStaticDashboard();
    } else if (ty >= 180) {
      gSettingsOpen = false;
      drawStaticDashboard();
    }
    return;
  }

  // Dashboard touch zones
  // Top-right [DEMO/LIVE] button (generous touch area y: 0..38)
  if (ty <= 40 && tx >= 185 && tx <= 258) {
    gDemoMode = !gDemoMode;
    prefs.putBool("demo", gDemoMode);
    invalidateCache();
  }
  // Top-right [CFG] button
  else if (ty <= 40 && tx > 258) {
    gSettingsOpen = true;
    drawSettingsScreen();
  }
}

void handleBootButton() {
  static bool wasPressed = false;
  static uint32_t pressStartMs = 0;
  static bool longHandled = false;

  bool pressed = (digitalRead(BOOT_BTN_PIN) == LOW);
  if (pressed && !wasPressed) {
    wasPressed = true;
    pressStartMs = millis();
    longHandled = false;
  } else if (pressed && wasPressed && !longHandled && (millis() - pressStartMs > 1500)) {
    // Long press BOOT: toggle Invert Color (emergency fix if colors are inverted)
    longHandled = true;
    gInvertColor = !gInvertColor;
    prefs.putBool("inv", gInvertColor);
    applyDisplayConfig();
    if (gSettingsOpen) drawSettingsScreen();
    else drawStaticDashboard();
  } else if (!pressed && wasPressed) {
    wasPressed = false;
    if (!longHandled && (millis() - pressStartMs > 50)) {
      // Short press BOOT: toggle DEMO <-> LIVE
      gDemoMode = !gDemoMode;
      prefs.putBool("demo", gDemoMode);
      if (gSettingsOpen) {
        gSettingsOpen = false;
        drawStaticDashboard();
      } else {
        invalidateCache();
      }
    }
  }
}

// ============================================================================
// Arduino Setup & Loop
// ============================================================================
void setup() {
  Serial.begin(115200);
  delay(200);
  Serial.println("\n=== CYD OBD2 Dashboard Starting (" BOARD_VARIANT ") ===");

  pinMode(TFT_BL_PIN, OUTPUT);
  digitalWrite(TFT_BL_PIN, HIGH);

  pinMode(BOOT_BTN_PIN, INPUT_PULLUP);
  pinMode(RGB_R_PIN, OUTPUT);
  pinMode(RGB_G_PIN, OUTPUT);
  pinMode(RGB_B_PIN, OUTPUT);
  setRgbLed(false, false, false);

  // Load saved preferences (start in DEMO mode on very first boot so user sees UI immediately)
  prefs.begin("cyd_obd2", false);
  gRotation    = prefs.getUChar("rot", 1);
  gInvertColor = prefs.getBool("inv", false);
  gDemoMode    = prefs.getBool("demo", true);

  // Init TFT Display
  tft.init();
  applyDisplayConfig();

  // Create reusable anti-flicker sprites
  bigSprite.setColorDepth(16);
  bigSprite.createSprite(142, 48);
  smallSprite.setColorDepth(16);
  smallSprite.createSprite(90, 24);

  // Init XPT2046 Resistive Touchscreen on separate SPI bus
  touchSPI.begin(XPT2046_CLK, XPT2046_MISO, XPT2046_MOSI, XPT2046_CS);
  ts.begin(touchSPI);
  ts.setRotation(gRotation);

  // Splash Banner
  tft.fillScreen(COL_BG);
  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(COL_CYAN, COL_BG);
  tft.drawString("OBD-II CAR GAUGE", 160, 96, 4);
  tft.setTextColor(COL_TEXT_DIM, COL_BG);
  tft.drawString("ELM327 Bluetooth | " BOARD_VARIANT, 160, 128, 2);
  tft.setTextColor(COL_GREEN, COL_BG);
  tft.drawString("Tap DEMO/LIVE to switch mode", 160, 158, 2);
  delay(1400);

  drawStaticDashboard();

  // Start Bluetooth OBD-II Task on Core 0
  xTaskCreatePinnedToCore(
      obdTask,
      "obdTask",
      8192,
      nullptr,
      1,
      nullptr,
      0);
}

void loop() {
  handleTouch();
  handleBootButton();

  static uint32_t lastFrameMs = 0;
  if (!gSettingsOpen && (millis() - lastFrameMs >= 80)) {
    lastFrameMs = millis();
    ObdData snap = gDemoMode ? generateDemoData() : readObdSnapshot();
    updateDashboard(snap);
  }
  delay(10);
}
