#include <Arduino.h>
#include <SPI.h>
#include <TFT_eSPI.h>
#include <XPT2046_Touchscreen.h>
#include <BluetoothSerial.h>
#include <Preferences.h>
#include <math.h>

// ============================================================================
// Hardware Pinout: ESP32-2432S028 (CYD / HW-458)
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
#define BOARD_VARIANT "CYD-ILI9341"
#endif

// ============================================================================
// Mitsubishi Outlander PHEV (Thailand Spec: GG3W 2.4L 4B12, 13.8 kWh)
// Factory nominal HV battery capacity = 46.0 Ah (80 cells, ~300V nominal)
// ============================================================================
#define OUTLANDER_TH_NOMINAL_AH  46.0f
#define OUTLANDER_TH_MAX_RPM     6000  // 4B12 2.4L MIVEC Atkinson cycle
#define OUTLANDER_TH_PARALLEL_KMH 65   // Clutch lockup threshold (~65 km/h)

// ============================================================================
// UI Palette (RGB565 Dark Automotive Theme)
// ============================================================================
#define COL_BG          0x0841  // Deep dark navy-black
#define COL_HEADER      0x10A3  // Slate header bar
#define COL_CARD        0x10C4  // Card background
#define COL_CARD_BORDER 0x2987  // Subtle steel border
#define COL_TEXT_MAIN   0xFFFF  // Crisp white
#define COL_TEXT_DIM    0x8C71  // Muted cool gray
#define COL_CYAN        0x07FF  // EV / Accent cyan
#define COL_GREEN       0x07E8  // Emerald green (EV / Healthy)
#define COL_AMBER       0xFD20  // Warning / Hybrid amber
#define COL_RED         0xF862  // Alert red
#define COL_BLUE        0x3C9F  // Cold / BT blue
#define COL_PURPLE      0xB2BF  // Parallel hybrid accent
#define COL_BAR_BG      0x2125  // Inactive gauge bar segment

// ============================================================================
// Shared OBD-II + Mitsubishi BMU Telemetry State
// ============================================================================
enum BtState : uint8_t {
  BT_IDLE = 0,
  BT_SCANNING,
  BT_CONNECTING,
  BT_INIT_ELM,
  BT_CONNECTED,
  BT_ERROR
};

enum PageMode : uint8_t {
  PAGE_DRIVE = 0,   // Page 1: Speed, RPM, Coolant, 12V Batt, Intake, Eng Load + EV SOC badge
  PAGE_PHEV  = 1    // Page 2: HV SOC, HV Pack V, SOH/Ah, HV Bat Temp, Cell Diff mV, Fan/Motor Temp
};

struct ObdData {
  // Standard OBD-II (Engine ECU 7E0/7DF)
  int   speedKmh      = 0;      // PID 010D (km/h)
  int   rpm           = 0;      // PID 010C (RPM)
  int   coolantC      = 0;      // PID 0105 (C)
  float battery12V    = 0.0f;   // ATRV or PID 0142 (V)
  int   intakeC       = 0;      // PID 010F (C)
  int   engineLoad    = 0;      // PID 0104 (%)
  bool  hasSpeed      = false;
  bool  hasRpm        = false;
  bool  hasCoolant    = false;
  bool  hasBattery12V = false;
  bool  hasIntake     = false;
  bool  hasLoad       = false;

  // Mitsubishi Outlander PHEV BMU (CAN 0x761 -> 0x762, PID 2101)
  float hvSocReal     = 0.0f;   // d[0]*0.5 - 5 (%)
  float hvSocDisp     = 0.0f;   // d[1]*0.5 - 5 (%)
  float hvPackV       = 0.0f;   // uint16(d[8..9]) / 10.0 (V)
  float hvCapAh       = 0.0f;   // uint16(d[27..28]) / 10.0 (Ah, 46.0 Ah new)
  float hvRemAh       = 0.0f;   // uint16(d[29..30]) / 10.0 (Ah)
  float hvSohPct      = 0.0f;   // hvCapAh / 46.0 * 100 (%)
  int   hvTempMaxC    = 0;      // d[10] - 50 (C)
  int   hvTempMinC    = 0;      // d[12] - 50 (C)
  int   cellDiffMv    = 0;      // uint16(d[33..34]) or (maxV - minV) (mV)
  float cellMaxV      = 0.0f;   // uint16(d[2..3]) / 1000.0 (V)
  float cellMinV      = 0.0f;   // uint16(d[5..6]) / 1000.0 (V)
  int   batFanPct     = 0;      // d[39] (%)
  bool  hasBmu        = false;

  // Front/Rear Electric Motor Coolant Temp (CAN 0x755->0x756 / 0x753->0x754, 2101)
  int   fMotTempC     = 0;      // d[4] - 40 (C)
  int   rMotTempC     = 0;      // d[4] - 40 (C)
  bool  hasMotorTemp  = false;

  BtState btState     = BT_IDLE;
  char    btStatus[28] = "STARTING...";
  uint32_t lastUpdateMs = 0;
};

// ============================================================================
// Global Objects & Synchronization
// ============================================================================
TFT_eSPI tft = TFT_eSPI();
TFT_eSprite bigSprite   = TFT_eSprite(&tft);
TFT_eSprite smallSprite = TFT_eSprite(&tft);

SPIClass touchSPI(VSPI);
XPT2046_Touchscreen ts(XPT2046_CS, XPT2046_IRQ);

BluetoothSerial SerialBT;
Preferences prefs;

portMUX_TYPE dataMux = portMUX_INITIALIZER_UNLOCKED;
ObdData gObd;

// Persistent & Runtime Settings
volatile bool gDemoMode       = true;
volatile bool gForceReconnect = false;
volatile uint8_t gPage        = PAGE_DRIVE;
uint8_t gRotation             = 1;     // 1 or 3 (landscape)
bool    gInvertColor          = false;
bool    gSettingsOpen         = false;

// Cached UI state to avoid unnecessary redraws
int     prevTopBarVal = -999;
int     prevHeroL     = -9999;
int     prevHeroR     = -9999;
int     prevCard1     = -9999;
int     prevCard2     = -9999;
int     prevCard3     = -9999;
int     prevCard4     = -9999;
int     prevHeaderSig = -9999;
String  prevStatusTxt = "";

// ============================================================================
// Helper: RGB LED Control (Active LOW)
// ============================================================================
void setRgbLed(bool r, bool g, bool b) {
  digitalWrite(RGB_R_PIN, r ? LOW : HIGH);
  digitalWrite(RGB_G_PIN, g ? LOW : HIGH);
  digitalWrite(RGB_B_PIN, b ? LOW : HIGH);
}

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
// ELM327 Low-Level Command & ISO-TP Multi-Frame Parser
// ============================================================================
String sendElmCommand(const char* cmd, uint32_t timeoutMs = 950) {
  while (SerialBT.available()) {
    SerialBT.read();
  }
  SerialBT.print(cmd);
  SerialBT.print('\r');

  String resp;
  resp.reserve(256);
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

// Assemble ELM327 ISO-TP multi-frame or single-frame hex payload after marker (e.g. "410C" or "6101")
int extractIsoTpPayload(const String& raw, const char* marker, uint8_t* outBuf, int maxOut) {
  String flat;
  flat.reserve(raw.length());

  // Split by CR/LF; if a line has "N:" (ISO-TP formatted line), skip the prefix before ':'
  int start = 0;
  int len = raw.length();
  bool sawIndexedLine = false;

  while (start < len) {
    int end = start;
    while (end < len && raw[end] != '\r' && raw[end] != '\n') end++;

    String line = raw.substring(start, end);
    line.trim();
    start = end + 1;

    if (line.length() == 0) continue;
    String up = line;
    up.toUpperCase();
    if (up.indexOf("SEARCH") >= 0 || up.indexOf("NO DATA") >= 0 || up.indexOf("ERROR") >= 0 || up.indexOf("STOPPED") >= 0) {
      continue;
    }

    int colonIdx = up.indexOf(':');
    if (colonIdx >= 0 && colonIdx <= 2) {
      sawIndexedLine = true;
      for (int i = colonIdx + 1; i < (int)up.length(); i++) {
        if (isxdigit((unsigned char)up[i])) flat += up[i];
      }
    } else if (!sawIndexedLine) {
      // Skip pure 3-hex-digit ISO-TP byte-count header line (e.g. "03A")
      if (up.length() == 3 && isxdigit((unsigned char)up[0]) &&
          isxdigit((unsigned char)up[1]) && isxdigit((unsigned char)up[2])) {
        continue;
      }
      for (int i = 0; i < (int)up.length(); i++) {
        if (isxdigit((unsigned char)up[i])) flat += up[i];
      }
    }
  }

  int idx = flat.indexOf(marker);
  if (idx < 0) return 0;

  int pos = idx + (int)strlen(marker);
  int availBytes = ((int)flat.length() - pos) / 2;
  int count = min(availBytes, maxOut);

  for (int i = 0; i < count; i++) {
    int hi = hexNibble(flat[pos + i * 2]);
    int lo = hexNibble(flat[pos + i * 2 + 1]);
    if (hi < 0 || lo < 0) return i;
    outBuf[i] = (uint8_t)((hi << 4) | lo);
  }
  return count;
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
      if (v >= 6.0f && v <= 18.5f) {
        outV = v;
        return true;
      }
    }
  }
  return false;
}

// ============================================================================
// Mitsubishi Outlander PHEV (GG3W) CAN Session Helpers
// ============================================================================
void selectStandardObdHeader() {
  sendElmCommand("ATCRA", 300);      // Clear receive filter
  sendElmCommand("ATFCSM0", 300);    // Auto flow control
  sendElmCommand("ATSH7DF", 300);    // Standard OBD-II functional broadcast
}

bool pollOutlanderBmu() {
  // Switch to Mitsubishi BMU (0x761 TX -> 0x762 RX) with ISO-TP flow control
  sendElmCommand("ATSH761", 350);
  sendElmCommand("ATCRA762", 350);
  sendElmCommand("ATFCSH761", 350);
  sendElmCommand("ATFCSD300000", 350);
  sendElmCommand("ATFCSM1", 350);

  String r = sendElmCommand("2101", 1400);

  // Always restore standard OBD-II header immediately afterward
  selectStandardObdHeader();

  uint8_t d[64];
  int n = extractIsoTpPayload(r, "6101", d, sizeof(d));
  if (n < 31) {
    return false;
  }

  // Decode verified Mitsubishi Outlander PHEV GG3W BMU 2101 payload
  float socReal = constrain(d[0] * 0.5f - 5.0f, 0.0f, 100.0f);
  float socDisp = constrain(d[1] * 0.5f - 5.0f, 0.0f, 100.0f);
  float cMaxV   = ((uint16_t)d[2] << 8 | d[3]) / 1000.0f;
  float cMinV   = ((uint16_t)d[5] << 8 | d[6]) / 1000.0f;
  float packV   = ((uint16_t)d[8] << 8 | d[9]) / 10.0f;
  int   tMaxC   = (int)d[10] - 50;
  int   tMinC   = (int)d[12] - 50;
  float capAh   = ((uint16_t)d[27] << 8 | d[28]) / 10.0f;
  float remAh   = ((uint16_t)d[29] << 8 | d[30]) / 10.0f;

  int diffMv = 0;
  if (n >= 35) {
    diffMv = (int)((uint16_t)d[33] << 8 | d[34]);
  }
  if (diffMv <= 0 || diffMv > 2000) {
    if (cMaxV > 2.0f && cMinV > 2.0f && cMaxV >= cMinV) {
      diffMv = (int)roundf((cMaxV - cMinV) * 1000.0f);
    }
  }

  int fanPct = (n >= 40) ? constrain((int)d[39], 0, 100) : 0;

  // Sanity guard against corrupted frames
  if (packV < 150.0f || packV > 420.0f) {
    return false;
  }

  float sohPct = (capAh > 5.0f && capAh <= 70.0f)
                   ? constrain((capAh / OUTLANDER_TH_NOMINAL_AH) * 100.0f, 0.0f, 110.0f)
                   : 0.0f;

  portENTER_CRITICAL(&dataMux);
  gObd.hvSocReal  = socReal;
  gObd.hvSocDisp  = socDisp;
  gObd.cellMaxV   = cMaxV;
  gObd.cellMinV   = cMinV;
  gObd.hvPackV    = packV;
  gObd.hvTempMaxC = constrain(tMaxC, -30, 95);
  gObd.hvTempMinC = constrain(tMinC, -30, 95);
  gObd.hvCapAh    = capAh;
  gObd.hvRemAh    = remAh;
  gObd.hvSohPct   = sohPct;
  gObd.cellDiffMv = constrain(diffMv, 0, 999);
  gObd.batFanPct  = fanPct;
  gObd.hasBmu     = true;
  gObd.lastUpdateMs = millis();
  portEXIT_CRITICAL(&dataMux);
  return true;
}

bool pollOutlanderMotorTemps() {
  uint8_t d[16];
  bool ok = false;
  int fTemp = 0, rTemp = 0;

  // Front Motor / Inverter ECU (0x755 -> 0x756, PID 2101, byte 4 = coolant temp - 40)
  sendElmCommand("ATSH755", 300);
  sendElmCommand("ATCRA756", 300);
  String rf = sendElmCommand("2101", 800);
  if (extractIsoTpPayload(rf, "6101", d, sizeof(d)) >= 5) {
    int t = (int)d[4] - 40;
    if (t >= -30 && t <= 150) {
      fTemp = t;
      ok = true;
    }
  }

  // Rear Motor / Inverter ECU (0x753 -> 0x754, PID 2101, byte 4 = coolant temp - 40)
  sendElmCommand("ATSH753", 300);
  sendElmCommand("ATCRA754", 300);
  String rr = sendElmCommand("2101", 800);
  if (extractIsoTpPayload(rr, "6101", d, sizeof(d)) >= 5) {
    int t = (int)d[4] - 40;
    if (t >= -30 && t <= 150) {
      rTemp = t;
      ok = true;
    }
  }

  selectStandardObdHeader();

  if (ok) {
    portENTER_CRITICAL(&dataMux);
    gObd.fMotTempC    = fTemp;
    gObd.rMotTempC    = rTemp;
    gObd.hasMotorTemp = true;
    portEXIT_CRITICAL(&dataMux);
  }
  return ok;
}

bool initElm327Outlander() {
  setBtStatus(BT_INIT_ELM, "INIT PHEV CAN...");
  String r = sendElmCommand("ATZ", 1800);
  if (r.length() == 0) {
    vTaskDelay(pdMS_TO_TICKS(300));
    r = sendElmCommand("ATZ", 1800);
  }
  sendElmCommand("ATE0", 600);   // Echo off
  sendElmCommand("ATL0", 600);   // Linefeeds off
  sendElmCommand("ATS0", 600);   // Spaces off
  sendElmCommand("ATH0", 600);   // Headers off (clean ISO-TP framing)
  sendElmCommand("ATCAF1", 600); // CAN Auto Formatting ON
  sendElmCommand("ATSP6", 800);  // ISO 15765-4 CAN 11-bit 500kbps (Outlander PHEV GG3W)
  sendElmCommand("ATST64", 500); // Timeout ~400ms for responsive polling

  // Check 12V aux voltage via adapter
  String rv = sendElmCommand("ATRV", 900);
  float v = 0;
  if (parseVoltageText(rv, v)) {
    portENTER_CRITICAL(&dataMux);
    gObd.battery12V = v;
    gObd.hasBattery12V = true;
    portEXIT_CRITICAL(&dataMux);
  }

  // Probe BMU once on connect so HV SOC & SOH appear immediately
  pollOutlanderBmu();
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
  uint8_t savedMac[6] = {0};
  bool hasSavedMac = (prefs.getBytes("bt_mac", savedMac, 6) == 6);
  if (hasSavedMac) {
    setBtStatus(BT_CONNECTING, "CONNECT SAVED...");
    SerialBT.setPin("1234");
    if (SerialBT.connect(savedMac)) return true;
  }

  setBtStatus(BT_SCANNING, "SCAN ELM327...");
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
        snprintf(msg, sizeof(msg), "PAIR %.16s", name.c_str());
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

  const char* commonNames[] = {"OBDII", "ELM327", "OBD-II", "V-LINK"};
  for (const char* target : commonNames) {
    if (gDemoMode) return false;
    char msg[28];
    snprintf(msg, sizeof(msg), "TRY %s...", target);
    setBtStatus(BT_CONNECTING, msg);
    SerialBT.setPin("1234");
    if (SerialBT.connect(target)) return true;
  }

  return false;
}

// ============================================================================
// Core 0 Task: Bluetooth ELM327 + Mitsubishi Outlander PHEV Polling
// ============================================================================
void obdTask(void* pvParameters) {
  (void)pvParameters;
  uint32_t cycle = 0;
  uint32_t failCount = 0;
  uint32_t lastBmuMs = 0;
  uint32_t lastMotMs = 0;

  if (!SerialBT.begin("CYD-OUTLANDER", true)) {
    setBtStatus(BT_ERROR, "BT INIT FAIL");
    vTaskDelete(nullptr);
    return;
  }

  for (;;) {
    if (gDemoMode) {
      if (SerialBT.connected()) SerialBT.disconnect();
      setBtStatus(BT_IDLE, "DEMO PHEV");
      vTaskDelay(pdMS_TO_TICKS(200));
      continue;
    }

    if (gForceReconnect) {
      gForceReconnect = false;
      if (SerialBT.connected()) SerialBT.disconnect();
      prefs.remove("bt_mac");
      vTaskDelay(pdMS_TO_TICKS(300));
    }

    if (!SerialBT.connected()) {
      if (connectToElm327()) {
        if (initElm327Outlander()) {
          failCount = 0;
          lastBmuMs = millis();
          setBtStatus(BT_CONNECTED, "PHEV LIVE");
        } else {
          SerialBT.disconnect();
          setBtStatus(BT_ERROR, "ELM RETRY...");
        }
      } else {
        setBtStatus(BT_ERROR, "NO ELM327");
        vTaskDelay(pdMS_TO_TICKS(2500));
      }
      continue;
    }

    uint8_t b[4];
    bool anyOk = false;

    // Prioritize BMU polling when user is on Page 2 (PHEV Battery screen)
    uint32_t bmuIntervalMs = (gPage == PAGE_PHEV) ? 900 : 2200;
    if (millis() - lastBmuMs >= bmuIntervalMs) {
      lastBmuMs = millis();
      if (pollOutlanderBmu()) {
        anyOk = true;
      }
    }

    if (gPage == PAGE_PHEV && (millis() - lastMotMs >= 3500)) {
      lastMotMs = millis();
      if (pollOutlanderMotorTemps()) {
        anyOk = true;
      }
    }

    // Standard Engine OBD-II PIDs (7DF -> 7E8)
    // 1. Speed (PID 010D)
    String r = sendElmCommand("010D", 550);
    if (extractIsoTpPayload(r, "410D", b, 1) >= 1) {
      portENTER_CRITICAL(&dataMux);
      gObd.speedKmh = b[0];
      gObd.hasSpeed = true;
      gObd.lastUpdateMs = millis();
      portEXIT_CRITICAL(&dataMux);
      anyOk = true;
    }

    // 2. ICE Engine RPM (PID 010C)
    r = sendElmCommand("010C", 550);
    if (extractIsoTpPayload(r, "410C", b, 2) >= 2) {
      int rpmVal = ((int)b[0] * 256 + (int)b[1]) / 4;
      portENTER_CRITICAL(&dataMux);
      gObd.rpm = rpmVal;
      gObd.hasRpm = true;
      gObd.lastUpdateMs = millis();
      portEXIT_CRITICAL(&dataMux);
      anyOk = true;
    }

    // 3. Engine Load (PID 0104)
    r = sendElmCommand("0104", 550);
    if (extractIsoTpPayload(r, "4104", b, 1) >= 1) {
      int loadPct = ((int)b[0] * 100) / 255;
      portENTER_CRITICAL(&dataMux);
      gObd.engineLoad = loadPct;
      gObd.hasLoad = true;
      gObd.lastUpdateMs = millis();
      portEXIT_CRITICAL(&dataMux);
      anyOk = true;
    }

    // Stagger slower standard PIDs (Coolant, 12V Battery, Intake Temp)
    uint8_t slowSlot = cycle % 3;
    if (slowSlot == 0) {
      r = sendElmCommand("0105", 550);
      if (extractIsoTpPayload(r, "4105", b, 1) >= 1) {
        portENTER_CRITICAL(&dataMux);
        gObd.coolantC = (int)b[0] - 40;
        gObd.hasCoolant = true;
        gObd.lastUpdateMs = millis();
        portEXIT_CRITICAL(&dataMux);
        anyOk = true;
      }
    } else if (slowSlot == 1) {
      r = sendElmCommand("ATRV", 550);
      float volts = 0.0f;
      bool vOk = parseVoltageText(r, volts);
      if (!vOk) {
        r = sendElmCommand("0142", 550);
        if (extractIsoTpPayload(r, "4142", b, 2) >= 2) {
          volts = ((int)b[0] * 256 + (int)b[1]) / 1000.0f;
          vOk = true;
        }
      }
      if (vOk) {
        portENTER_CRITICAL(&dataMux);
        gObd.battery12V = volts;
        gObd.hasBattery12V = true;
        gObd.lastUpdateMs = millis();
        portEXIT_CRITICAL(&dataMux);
        anyOk = true;
      }
    } else {
      r = sendElmCommand("010F", 550);
      if (extractIsoTpPayload(r, "410F", b, 1) >= 1) {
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
      setBtStatus(BT_CONNECTED, "PHEV LIVE");
    } else {
      failCount++;
      if (failCount >= 8)  setBtStatus(BT_ERROR, "ECU NO DATA");
      if (failCount >= 22) {
        SerialBT.disconnect();
        failCount = 0;
      }
    }

    cycle++;
    vTaskDelay(pdMS_TO_TICKS(30));
  }
}

// ============================================================================
// Realistic Mitsubishi Outlander PHEV (Thailand) Demo Simulator
// Cycles smoothly through EV Drive -> Series Hybrid -> Parallel Hybrid
// ============================================================================
ObdData generateDemoData() {
  static float t = 0.0f;
  t += 0.04f;

  ObdData d;
  d.btState = BT_IDLE;

  float phase = fmodf(t, 24.0f);  // 24-unit loop: EV -> Series -> Parallel
  if (phase < 9.0f) {
    // Pure EV City Driving (0..58 km/h, ICE OFF!)
    d.speedKmh   = constrain((int)(28.0f + 26.0f * sinf(phase * 0.7f)), 0, 60);
    d.rpm        = 0;
    d.engineLoad = 0;
    d.coolantC   = 56;
  } else if (phase < 16.0f) {
    // Series Hybrid (engine generating power around 1800-3200 RPM)
    d.speedKmh   = constrain((int)(42.0f + 18.0f * sinf(phase * 0.8f)), 18, 62);
    d.rpm        = constrain((int)(2200 + 850 * sinf(phase * 1.1f)), 1400, 3400);
    d.engineLoad = constrain((int)(58 + 20 * sinf(phase * 1.1f)), 35, 85);
    d.coolantC   = 84;
  } else {
    // Parallel Hybrid Highway (70..125 km/h, engine directly driving front axle)
    d.speedKmh   = constrain((int)(96.0f + 28.0f * sinf(phase * 0.7f)), 68, 128);
    d.rpm        = constrain((int)(d.speedKmh * 27.5f), 1900, 3800);
    d.engineLoad = constrain((int)(48 + 26 * sinf(phase * 0.9f)), 30, 88);
    d.coolantC   = 89;
  }

  d.battery12V = 14.1f + 0.15f * sinf(t * 0.5f);  // DC-DC converter active
  d.intakeC    = constrain((int)(37 + 4 * sinf(t * 0.3f)), 32, 46);  // Typical Thailand ambient

  // Outlander PHEV GG3W 13.8 kWh (46.0 Ah nominal, 80-cell 300V pack)
  d.hvSocDisp  = constrain(72.0f - 18.0f * (0.5f + 0.5f * sinf(t * 0.12f)), 24.0f, 92.0f);
  d.hvSocReal  = d.hvSocDisp;
  d.hvPackV    = 296.0f + (d.hvSocDisp * 0.34f);  // ~304..327V
  d.hvCapAh    = 41.4f;                           // 90.0% SOH (41.4 / 46.0 Ah)
  d.hvRemAh    = d.hvCapAh * (d.hvSocDisp / 100.0f);
  d.hvSohPct   = (d.hvCapAh / OUTLANDER_TH_NOMINAL_AH) * 100.0f;
  d.hvTempMaxC = constrain((int)(34 + 3 * sinf(t * 0.2f)), 29, 41);
  d.hvTempMinC = d.hvTempMaxC - 2;
  d.cellDiffMv = constrain((int)(12 + 5 * sinf(t * 0.5f)), 6, 24);
  d.cellMaxV   = d.hvPackV / 80.0f + 0.006f;
  d.cellMinV   = d.hvPackV / 80.0f - 0.006f;
  d.batFanPct  = (d.hvTempMaxC >= 35) ? 45 : 20;
  d.fMotTempC  = 46 + (int)(6 * sinf(t * 0.25f));
  d.rMotTempC  = 43 + (int)(5 * sinf(t * 0.25f));

  d.hasSpeed = d.hasRpm = d.hasCoolant = d.hasBattery12V = d.hasIntake = d.hasLoad = true;
  d.hasBmu = d.hasMotorTemp = true;
  strcpy(d.btStatus, "DEMO PHEV");
  return d;
}

// ============================================================================
// Drive Mode Helper for Outlander PHEV (EV / SERIES / PARALLEL)
// ============================================================================
void getDriveMode(const ObdData& d, const char*& label, uint16_t& color) {
  if (!d.hasSpeed && !d.hasRpm) {
    label = d.btStatus;
    color = (d.btState == BT_ERROR) ? COL_RED : COL_BLUE;
    return;
  }
  if (d.rpm <= 100) {
    label = (d.speedKmh > 0) ? "EV DRIVE" : "EV READY";
    color = COL_GREEN;
  } else if (d.speedKmh >= OUTLANDER_TH_PARALLEL_KMH) {
    label = "PARALLEL";
    color = COL_PURPLE;
  } else {
    label = "SERIES HYB";
    color = COL_AMBER;
  }
}

// ============================================================================
// UI Drawing Helpers
// ============================================================================
void invalidateCache() {
  prevTopBarVal = prevHeroL = prevHeroR = prevCard1 = prevCard2 = prevCard3 = prevCard4 = -9999;
  prevHeaderSig = -9999;
  prevStatusTxt = "";
}

void drawCardFrame(int x, int y, int w, int h, const char* title, const char* unit, uint16_t accent) {
  tft.fillRoundRect(x, y, w, h, 7, COL_CARD);
  tft.drawRoundRect(x, y, w, h, 7, COL_CARD_BORDER);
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

  if (gPage == PAGE_DRIVE) {
    // Page 1: Outlander PHEV Driving + Engine Dashboard (all 6 core values + EV SOC)
    drawCardFrame(6,   42, 151, 92, "SPEED",    "km/h",  COL_CYAN);
    drawCardFrame(163, 42, 151, 92, "ICE RPM",  "r/min", COL_AMBER);

    drawCardFrame(6,   139, 151, 46, "COOLANT", "C",     COL_BLUE);
    drawCardFrame(163, 139, 151, 46, "12V BATT","V",     COL_GREEN);
    drawCardFrame(6,   190, 151, 46, "INTAKE",  "C",     COL_CYAN);
    drawCardFrame(163, 190, 151, 46, "ENG LOAD","%",     COL_AMBER);
  } else {
    // Page 2: Outlander PHEV 13.8kWh Drive Battery & Motor Monitor (BMU 0x761)
    drawCardFrame(6,   42, 151, 92, "EV SOC",   "%",     COL_GREEN);
    drawCardFrame(163, 42, 151, 92, "HV PACK",  "V",     COL_CYAN);

    drawCardFrame(6,   139, 151, 46, "SOH (46A)","%",    COL_GREEN);
    drawCardFrame(163, 139, 151, 46, "HV TEMP", "C",     COL_AMBER);
    drawCardFrame(6,   190, 151, 46, "CELL DIF","mV",    COL_CYAN);
    drawCardFrame(163, 190, 151, 46, "FAN/MOT", "%/C",   COL_BLUE);
  }

  invalidateCache();
}

void drawHeaderBar(const ObdData& d) {
  const char* modeLabel = nullptr;
  uint16_t modeCol = COL_AMBER;
  if (d.btState == BT_CONNECTED || gDemoMode) {
    getDriveMode(d, modeLabel, modeCol);
  } else {
    modeLabel = d.btStatus;
    modeCol = (d.btState == BT_ERROR) ? COL_RED : COL_BLUE;
  }

  int socInt = d.hasBmu ? (int)roundf(d.hvSocDisp) : -1;
  int sig = ((int)gPage << 12) | ((int)gDemoMode << 11) | ((int)d.btState << 8) | (socInt & 0xFF);
  String statusStr(modeLabel);

  if (sig == prevHeaderSig && statusStr == prevStatusTxt) return;
  prevHeaderSig = sig;
  prevStatusTxt = statusStr;

  tft.fillRect(0, 0, 178, 20, COL_HEADER);
  tft.fillCircle(9, 10, 4, modeCol);

  tft.setTextDatum(ML_DATUM);
  tft.setTextColor(modeCol, COL_HEADER);
  tft.drawString(modeLabel, 18, 11, 2);

  // Show compact EV SOC% pill on Drive page header!
  if (gPage == PAGE_DRIVE && d.hasBmu) {
    char socBuf[10];
    snprintf(socBuf, sizeof(socBuf), "EV %d%%", socInt);
    uint16_t sCol = (socInt <= 20) ? COL_RED : (socInt <= 35) ? COL_AMBER : COL_GREEN;
    tft.setTextDatum(MR_DATUM);
    tft.setTextColor(sCol, COL_HEADER);
    tft.drawString(socBuf, 176, 11, 2);
  }

  // 3 Top-Right Touch Pills: [BAT/DRV] [DEMO/LIVE] [CFG]
  // Pill 1: Page switch (x: 180..225)
  uint16_t pBg = (gPage == PAGE_PHEV) ? COL_GREEN : 0x1A68;
  uint16_t pFg = (gPage == PAGE_PHEV) ? TFT_BLACK : COL_TEXT_MAIN;
  tft.fillRoundRect(180, 2, 46, 17, 4, pBg);
  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(pFg, pBg);
  tft.drawString(gPage == PAGE_DRIVE ? "PHEV" : "DRV", 203, 11, 1);

  // Pill 2: DEMO / LIVE (x: 230..274)
  uint16_t mBg = gDemoMode ? COL_CYAN : 0x2146;
  uint16_t mFg = gDemoMode ? TFT_BLACK : COL_TEXT_MAIN;
  tft.fillRoundRect(230, 2, 44, 17, 4, mBg);
  tft.setTextColor(mFg, mBg);
  tft.drawString(gDemoMode ? "DEMO" : "LIVE", 252, 11, 1);

  // Pill 3: CFG (x: 278..315)
  tft.fillRoundRect(278, 2, 37, 17, 4, 0x2987);
  tft.setTextColor(COL_TEXT_MAIN, 0x2987);
  tft.drawString("CFG", 296, 11, 1);
}

void drawTopSegmentBar(int lit, bool isEvBar) {
  const int totalSegs = 32;
  lit = constrain(lit, 0, totalSegs);
  int encoded = (isEvBar ? 100 : 0) + lit;
  if (encoded == prevTopBarVal) return;
  prevTopBarVal = encoded;

  const int startX = 6;
  const int y = 25;
  const int segW = 8;
  const int gap = 2;
  const int h = 12;

  for (int i = 0; i < totalSegs; i++) {
    int sx = startX + i * (segW + gap);
    uint16_t col = COL_BAR_BG;
    if (i < lit) {
      if (isEvBar) {
        // HV Battery SOC bar: Red low -> Amber mid -> Green/Cyan full
        if (lit <= 6)       col = COL_RED;
        else if (lit <= 11) col = COL_AMBER;
        else                col = (i < 22) ? COL_GREEN : COL_CYAN;
      } else {
        // ICE RPM bar (Outlander 2.4L 4B12: 0..5500 RPM)
        if (i < 16)         col = COL_GREEN;
        else if (i < 24)    col = COL_AMBER;
        else                col = COL_RED;
      }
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

void drawHeroValue(int x, int y, const char* text, uint16_t fgCol, uint8_t font = 6) {
  bigSprite.fillSprite(COL_CARD);
  bigSprite.setTextDatum(MC_DATUM);
  bigSprite.setTextColor(fgCol, COL_CARD);
  bigSprite.drawString(text, bigSprite.width() / 2, bigSprite.height() / 2 + 2, font);
  bigSprite.pushSprite(x, y);
}

void drawSmallMetric(int cardX, int cardY, const char* text, uint16_t fgCol, int pct, uint8_t font = 4) {
  smallSprite.fillSprite(COL_CARD);
  smallSprite.setTextDatum(MR_DATUM);
  smallSprite.setTextColor(fgCol, COL_CARD);
  smallSprite.drawString(text, smallSprite.width() - 2, smallSprite.height() / 2, font);
  smallSprite.pushSprite(cardX + 54, cardY + 12);

  drawProgressBar(cardX + 8, cardY + 38, 135, 4, pct, fgCol);
}

// ============================================================================
// Page 1 Updater: Driving + Engine (Speed, RPM, Coolant, 12V, Intake, Load)
// ============================================================================
void updateDrivePage(const ObdData& d) {
  // Top bar automatically shows EV SOC bar when engine is OFF, or RPM bar when ICE is running
  if (d.hasRpm && d.rpm > 100) {
    int segs = map(constrain(d.rpm, 0, OUTLANDER_TH_MAX_RPM), 0, OUTLANDER_TH_MAX_RPM, 0, 32);
    drawTopSegmentBar(segs, false);
  } else if (d.hasBmu) {
    int segs = map(constrain((int)roundf(d.hvSocDisp), 0, 100), 0, 100, 0, 32);
    drawTopSegmentBar(segs, true);
  } else {
    drawTopSegmentBar(0, true);
  }

  // 1. SPEED
  int spVal = d.hasSpeed ? d.speedKmh : -1;
  if (spVal != prevHeroL) {
    prevHeroL = spVal;
    char buf[10];
    uint16_t col = COL_TEXT_MAIN;
    if (spVal < 0) {
      strcpy(buf, "---");
      col = COL_TEXT_DIM;
    } else {
      snprintf(buf, sizeof(buf), "%d", spVal);
      if (spVal >= 135) col = COL_RED;
      else if (spVal >= 115) col = COL_AMBER;
    }
    drawHeroValue(10, 66, buf, col, 6);
    drawProgressBar(14, 123, 135, 5, spVal > 0 ? map(constrain(spVal, 0, 180), 0, 180, 0, 100) : 0,
                    spVal >= 135 ? COL_RED : COL_CYAN);
  }

  // 2. ICE RPM (shows "EV" cleanly when 0 RPM so PHEV driver knows engine is off)
  int rpmVal = d.hasRpm ? d.rpm : -1;
  if (rpmVal != prevHeroR) {
    prevHeroR = rpmVal;
    char buf[10];
    uint16_t col = COL_TEXT_MAIN;
    uint8_t font = 6;
    if (rpmVal < 0) {
      strcpy(buf, "----");
      col = COL_TEXT_DIM;
    } else if (rpmVal == 0) {
      strcpy(buf, "EV");
      col = COL_GREEN;
      font = 4;
    } else {
      snprintf(buf, sizeof(buf), "%d", rpmVal);
      if (rpmVal >= 4800) col = COL_RED;
      else if (rpmVal >= 3600) col = COL_AMBER;
    }
    drawHeroValue(167, 66, buf, col, font);
    drawProgressBar(171, 123, 135, 5, rpmVal > 0 ? map(constrain(rpmVal, 0, OUTLANDER_TH_MAX_RPM), 0, OUTLANDER_TH_MAX_RPM, 0, 100) : 0,
                    rpmVal == 0 ? COL_GREEN : (rpmVal >= 4800 ? COL_RED : COL_AMBER));
  }

  // 3. COOLANT TEMP
  int clVal = d.hasCoolant ? d.coolantC : -999;
  if (clVal != prevCard1) {
    prevCard1 = clVal;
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

  // 4. 12V AUX BATTERY
  int batDeci = d.hasBattery12V ? (int)roundf(d.battery12V * 10.0f) : -999;
  if (batDeci != prevCard2) {
    prevCard2 = batDeci;
    char buf[12];
    uint16_t col = COL_GREEN;
    int pct = 0;
    if (batDeci == -999) {
      strcpy(buf, "--.-");
      col = COL_TEXT_DIM;
    } else {
      snprintf(buf, sizeof(buf), "%.1f", batDeci / 10.0f);
      if (batDeci < 118 || batDeci > 152) col = COL_RED;
      else if (batDeci < 126) col = COL_AMBER;
      pct = map(constrain(batDeci, 105, 150), 105, 150, 0, 100);
    }
    drawSmallMetric(163, 139, buf, col, pct);
  }

  // 5. INTAKE AIR TEMP
  int iatVal = d.hasIntake ? d.intakeC : -999;
  if (iatVal != prevCard3) {
    prevCard3 = iatVal;
    char buf[12];
    uint16_t col = COL_CYAN;
    int pct = 0;
    if (iatVal == -999) {
      strcpy(buf, "--");
      col = COL_TEXT_DIM;
    } else {
      snprintf(buf, sizeof(buf), "%d", iatVal);
      if (iatVal >= 62) col = COL_RED;
      else if (iatVal >= 50) col = COL_AMBER;
      pct = map(constrain(iatVal, 15, 80), 15, 80, 0, 100);
    }
    drawSmallMetric(6, 190, buf, col, pct);
  }

  // 6. ENGINE LOAD
  int ldVal = d.hasLoad ? d.engineLoad : -999;
  if (ldVal != prevCard4) {
    prevCard4 = ldVal;
    char buf[12];
    uint16_t col = COL_GREEN;
    int pct = 0;
    if (ldVal == -999) {
      strcpy(buf, "--");
      col = COL_TEXT_DIM;
    } else {
      snprintf(buf, sizeof(buf), "%d", ldVal);
      if (ldVal >= 88) col = COL_RED;
      else if (ldVal >= 70) col = COL_AMBER;
      pct = constrain(ldVal, 0, 100);
    }
    drawSmallMetric(163, 190, buf, col, pct);
  }
}

// ============================================================================
// Page 2 Updater: Outlander PHEV 13.8kWh Drive Battery & Motor Watchdog
// ============================================================================
void updatePhevPage(const ObdData& d) {
  int socDeci = d.hasBmu ? (int)roundf(d.hvSocDisp * 10.0f) : -999;
  drawTopSegmentBar(d.hasBmu ? map(constrain((int)roundf(d.hvSocDisp), 0, 100), 0, 100, 0, 32) : 0, true);

  // 1. EV SOC (%)
  if (socDeci != prevHeroL) {
    prevHeroL = socDeci;
    char buf[10];
    uint16_t col = COL_GREEN;
    int pct = 0;
    if (socDeci == -999) {
      strcpy(buf, "--.-");
      col = COL_TEXT_DIM;
    } else {
      snprintf(buf, sizeof(buf), "%.1f", socDeci / 10.0f);
      pct = constrain(socDeci / 10, 0, 100);
      if (pct <= 20) col = COL_RED;
      else if (pct <= 35) col = COL_AMBER;
    }
    drawHeroValue(10, 66, buf, col, 6);
    drawProgressBar(14, 123, 135, 5, pct, col);
  }

  // 2. HV PACK VOLTAGE (V) — 300V nominal (80 cells: ~260V..336V)
  int hvVDeci = d.hasBmu ? (int)roundf(d.hvPackV * 10.0f) : -999;
  if (hvVDeci != prevHeroR) {
    prevHeroR = hvVDeci;
    char buf[10];
    uint16_t col = COL_CYAN;
    int pct = 0;
    if (hvVDeci == -999) {
      strcpy(buf, "---");
      col = COL_TEXT_DIM;
    } else {
      snprintf(buf, sizeof(buf), "%.0f", hvVDeci / 10.0f);
      pct = map(constrain(hvVDeci, 2600, 3360), 2600, 3360, 0, 100);
      if (hvVDeci < 2750) col = COL_RED;
      else if (hvVDeci < 2900) col = COL_AMBER;
    }
    drawHeroValue(167, 66, buf, col, 6);
    drawProgressBar(171, 123, 135, 5, pct, col);
  }

  // 3. SOH (%) & Capacity Ah (Thai 13.8 kWh = 46.0 Ah new)
  int sohKey = d.hasBmu ? ((int)roundf(d.hvSohPct * 10.0f) * 1000 + (int)roundf(d.hvCapAh * 10.0f)) : -999;
  if (sohKey != prevCard1) {
    prevCard1 = sohKey;
    char buf[14];
    uint16_t col = COL_GREEN;
    int pct = 0;
    if (sohKey == -999) {
      strcpy(buf, "--");
      col = COL_TEXT_DIM;
    } else {
      snprintf(buf, sizeof(buf), "%.0f%% %.0fA", d.hvSohPct, d.hvCapAh);
      pct = constrain((int)roundf(d.hvSohPct), 0, 100);
      if (pct < 70) col = COL_RED;
      else if (pct < 80) col = COL_AMBER;
    }
    drawSmallMetric(6, 139, buf, col, pct, 2);
  }

  // 4. HV BATTERY TEMP (Max / Min C) — vital in Thailand climate!
  int hvTempKey = d.hasBmu ? (d.hvTempMaxC * 100 + d.hvTempMinC) : -999;
  if (hvTempKey != prevCard2) {
    prevCard2 = hvTempKey;
    char buf[14];
    uint16_t col = COL_GREEN;
    int pct = 0;
    if (hvTempKey == -999) {
      strcpy(buf, "--");
      col = COL_TEXT_DIM;
    } else {
      snprintf(buf, sizeof(buf), "%d/%d", d.hvTempMaxC, d.hvTempMinC);
      pct = map(constrain(d.hvTempMaxC, 15, 55), 15, 55, 0, 100);
      if (d.hvTempMaxC >= 43) col = COL_RED;
      else if (d.hvTempMaxC >= 38) col = COL_AMBER;
    }
    drawSmallMetric(163, 139, buf, col, pct, 4);
  }

  // 5. CELL VOLTAGE DIFF (mV)
  int diffVal = d.hasBmu ? d.cellDiffMv : -999;
  if (diffVal != prevCard3) {
    prevCard3 = diffVal;
    char buf[12];
    uint16_t col = COL_CYAN;
    int pct = 0;
    if (diffVal == -999) {
      strcpy(buf, "--");
      col = COL_TEXT_DIM;
    } else {
      snprintf(buf, sizeof(buf), "%d", diffVal);
      pct = map(constrain(diffVal, 0, 80), 0, 80, 0, 100);
      if (diffVal >= 50) col = COL_RED;
      else if (diffVal >= 30) col = COL_AMBER;
      else col = COL_GREEN;
    }
    drawSmallMetric(6, 190, buf, col, pct, 4);
  }

  // 6. BATTERY FAN DUTY (%) & MOTOR COOLANT TEMP (C)
  int fanMotKey = d.hasBmu ? (d.batFanPct * 200 + (d.hasMotorTemp ? max(d.fMotTempC, d.rMotTempC) : 0)) : -999;
  if (fanMotKey != prevCard4) {
    prevCard4 = fanMotKey;
    char buf[14];
    uint16_t col = COL_BLUE;
    int pct = 0;
    if (fanMotKey == -999) {
      strcpy(buf, "--");
      col = COL_TEXT_DIM;
    } else {
      int motT = d.hasMotorTemp ? max(d.fMotTempC, d.rMotTempC) : 0;
      if (d.hasMotorTemp) snprintf(buf, sizeof(buf), "%d%%/%dC", d.batFanPct, motT);
      else                snprintf(buf, sizeof(buf), "F %d%%", d.batFanPct);
      pct = constrain(d.batFanPct, 0, 100);
      if (motT >= 75 || d.batFanPct >= 80) col = COL_AMBER;
    }
    drawSmallMetric(163, 190, buf, col, pct, 2);
  }
}

void updateDashboard(const ObdData& d) {
  drawHeaderBar(d);

  if (gPage == PAGE_DRIVE) {
    updateDrivePage(d);
  } else {
    updatePhevPage(d);
  }

  // Rear RGB Alert LED: Engine overheat (>=100C), HV Battery hot (>=43C), or high RPM
  bool overheat = (d.hasCoolant && d.coolantC >= 100) || (d.hasBmu && d.hvTempMaxC >= 43);
  bool highRpm  = d.hasRpm && d.rpm >= 5000;
  if (overheat || highRpm) {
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
  tft.drawString("OUTLANDER PHEV TH - SETTINGS", 160, 14, 2);

  auto drawBtn = [](int x, int y, int w, int h, const char* label, uint16_t bg) {
    tft.fillRoundRect(x, y, w, h, 8, bg);
    tft.drawRoundRect(x, y, w, h, 8, COL_CARD_BORDER);
    tft.setTextDatum(MC_DATUM);
    tft.setTextColor(COL_TEXT_MAIN, bg);
    tft.drawString(label, x + w / 2, y + h / 2, 2);
  };

  drawBtn(16,  40, 288, 38, gRotation == 1 ? "ROTATE 180 DEG  (NORMAL)" : "ROTATE 180 DEG  (FLIPPED)", COL_CARD);
  drawBtn(16,  86, 288, 38, gInvertColor   ? "INVERT COLORS   (ON)"     : "INVERT COLORS   (OFF)",     COL_CARD);
  drawBtn(16, 132, 288, 38, "RESCAN / RECONNECT ELM327 BT", 0x1A68);
  drawBtn(16, 180, 288, 42, "BACK TO DASHBOARD", 0x04A3);

  tft.setTextDatum(BC_DATUM);
  tft.setTextColor(COL_TEXT_DIM, COL_BG);
  tft.drawString("GG3W 2.4L 13.8kWh | Tap Screen=Page | BOOT=Mode", 160, 238, 1);
}

// ============================================================================
// Touchscreen & BOOT Button Input Handling
// ============================================================================
void applyDisplayConfig() {
  tft.setRotation(gRotation);
  tft.invertDisplay(gInvertColor);
  ts.setRotation(gRotation);
}

void switchPage() {
  gPage = (gPage == PAGE_DRIVE) ? PAGE_PHEV : PAGE_DRIVE;
  prefs.putUChar("page", gPage);
  drawStaticDashboard();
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

  if (gSettingsOpen) {
    if (ty >= 38 && ty <= 80) {
      gRotation = (gRotation == 1) ? 3 : 1;
      prefs.putUChar("rot", gRotation);
      applyDisplayConfig();
      drawSettingsScreen();
    } else if (ty >= 84 && ty <= 126) {
      gInvertColor = !gInvertColor;
      prefs.putBool("inv", gInvertColor);
      applyDisplayConfig();
      drawSettingsScreen();
    } else if (ty >= 130 && ty <= 172) {
      gDemoMode = false;
      prefs.putBool("demo", false);
      gForceReconnect = true;
      gSettingsOpen = false;
      drawStaticDashboard();
    } else if (ty >= 178) {
      gSettingsOpen = false;
      drawStaticDashboard();
    }
    return;
  }

  // Dashboard touch zones
  if (ty <= 40 && tx >= 175 && tx < 228) {
    // [PHEV / DRV] button
    switchPage();
  } else if (ty <= 40 && tx >= 228 && tx < 276) {
    // [DEMO / LIVE] button
    gDemoMode = !gDemoMode;
    prefs.putBool("demo", gDemoMode);
    invalidateCache();
  } else if (ty <= 40 && tx >= 276) {
    // [CFG] button
    gSettingsOpen = true;
    drawSettingsScreen();
  } else if (ty > 48) {
    // Tap anywhere on the gauge body to flip easily between DRIVE and PHEV Battery pages while driving!
    switchPage();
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
    longHandled = true;
    gInvertColor = !gInvertColor;
    prefs.putBool("inv", gInvertColor);
    applyDisplayConfig();
    if (gSettingsOpen) drawSettingsScreen();
    else drawStaticDashboard();
  } else if (!pressed && wasPressed) {
    wasPressed = false;
    if (!longHandled && (millis() - pressStartMs > 50)) {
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
  Serial.println("\n=== Mitsubishi Outlander PHEV (TH GG3W) CYD Gauge Starting ===");

  pinMode(TFT_BL_PIN, OUTPUT);
  digitalWrite(TFT_BL_PIN, HIGH);

  pinMode(BOOT_BTN_PIN, INPUT_PULLUP);
  pinMode(RGB_R_PIN, OUTPUT);
  pinMode(RGB_G_PIN, OUTPUT);
  pinMode(RGB_B_PIN, OUTPUT);
  setRgbLed(false, false, false);

  prefs.begin("cyd_ophev", false);
  gRotation    = prefs.getUChar("rot", 1);
  gInvertColor = prefs.getBool("inv", false);
  gDemoMode    = prefs.getBool("demo", true);
  gPage        = prefs.getUChar("page", PAGE_DRIVE);
  if (gPage > PAGE_PHEV) gPage = PAGE_DRIVE;

  tft.init();
  applyDisplayConfig();

  bigSprite.setColorDepth(16);
  bigSprite.createSprite(142, 48);
  smallSprite.setColorDepth(16);
  smallSprite.createSprite(90, 24);

  touchSPI.begin(XPT2046_CLK, XPT2046_MISO, XPT2046_MOSI, XPT2046_CS);
  ts.begin(touchSPI);
  ts.setRotation(gRotation);

  // Outlander PHEV Thailand Splash Screen
  tft.fillScreen(COL_BG);
  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(COL_RED, COL_BG);
  tft.drawString("MITSUBISHI", 160, 74, 4);
  tft.setTextColor(COL_CYAN, COL_BG);
  tft.drawString("OUTLANDER PHEV", 160, 108, 4);
  tft.setTextColor(COL_TEXT_DIM, COL_BG);
  tft.drawString("Thailand 2.4L GG3W (13.8kWh / 46Ah)", 160, 140, 2);
  tft.setTextColor(COL_GREEN, COL_BG);
  tft.drawString("Tap screen: DRIVE <-> PHEV BAT", 160, 170, 2);
  delay(1600);

  drawStaticDashboard();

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
