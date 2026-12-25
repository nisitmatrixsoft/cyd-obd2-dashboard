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
// Mitsubishi Outlander PHEV (Thailand Spec: GG3W 2.4L 4B12, 13.8 kWh, 45L)
// - Factory HV battery capacity: 46.0 Ah (~300V nominal, 80 cells, 13.8 kWh)
// - Hybrid reserve floor: ~26% real SOC (dash shows 0 EV bars below ~26%)
// - Real-world Thailand EV efficiency (with A/C): ~5.2 km/kWh (~52-55 km new)
// - Fuel tank: 45 L, hybrid cruising ~13.5 km/L (~607 km on full tank)
// ============================================================================
#define OUTLANDER_TH_NOMINAL_AH    46.0f
#define OUTLANDER_TH_SOC_FLOOR     26.0f
#define OUTLANDER_TH_KM_PER_KWH    5.2f
#define OUTLANDER_TH_FUEL_TANK_L   45.0f
#define OUTLANDER_TH_KM_PER_LITER  13.5f
#define OUTLANDER_TH_MAX_RPM       6000
#define OUTLANDER_TH_PARALLEL_KMH  65

// ============================================================================
// UI Palette (RGB565 Dark Automotive Theme)
// ============================================================================
#define COL_BG          0x0841
#define COL_HEADER      0x10A3
#define COL_CARD        0x10C4
#define COL_CARD_BORDER 0x2987
#define COL_TEXT_MAIN   0xFFFF
#define COL_TEXT_DIM    0x8C71
#define COL_CYAN        0x07FF
#define COL_GREEN       0x07E8
#define COL_AMBER       0xFD20
#define COL_RED         0xF862
#define COL_BLUE        0x3C9F
#define COL_PURPLE      0xB2BF
#define COL_BAR_BG      0x2125

// ============================================================================
// Shared OBD-II + Mitsubishi BMU Telemetry State
// ============================================================================
enum BtState : uint8_t {
  BT_IDLE = 0,
  BT_SCANNING,
  BT_CONNECTING,
  BT_INIT_ELM,
  BT_NO_ECU,
  BT_CONNECTED,
  BT_ERROR
};

enum ScreenView : uint8_t {
  VIEW_DRIVE    = 0,
  VIEW_PHEV     = 1,
  VIEW_SETTINGS = 2,
  VIEW_DIAG     = 3
};

struct ObdData {
  // Standard OBD-II (Engine ECU 7E0/7DF)
  int   speedKmh      = 0;
  int   rpm           = 0;
  int   coolantC      = 0;
  float battery12V    = 0.0f;
  int   intakeC       = 0;
  int   engineLoad    = 0;
  int   fuelPct       = 0;      // PID 012F (0..100 %)
  bool  hasSpeed      = false;
  bool  hasRpm        = false;
  bool  hasCoolant    = false;
  bool  hasBattery12V = false;
  bool  hasIntake     = false;
  bool  hasLoad       = false;
  bool  hasFuel       = false;

  // Mitsubishi Outlander PHEV BMU (CAN 0x761 -> 0x762, PID 2101)
  float hvSocReal     = 0.0f;
  float hvSocDisp     = 0.0f;
  float hvPackV       = 0.0f;
  float hvCapAh       = 0.0f;
  float hvRemAh       = 0.0f;
  float hvSohPct      = 0.0f;
  float hvUsableKwh   = 0.0f;   // Remaining usable EV energy (kWh)
  int   evRangeKm     = 0;      // Estimated pure EV range (km)
  int   totalRangeKm  = 0;      // Estimated EV + Fuel combined range (km)
  int   hvTempMaxC    = 0;
  int   hvTempMinC    = 0;
  int   cellDiffMv    = 0;
  float cellMaxV      = 0.0f;
  float cellMinV      = 0.0f;
  int   batFanPct     = 0;
  bool  hasBmu        = false;

  // Diagnostic snapshots (visible in CFG -> OBD DIAG)
  char  diagElmVer[32]  = "-";
  char  diagProto[32]   = "-";
  char  diagAtrv[24]    = "-";
  char  diagStd[36]     = "-";
  char  diagBmu[44]     = "-";
  int   diagBmuBytes    = 0;
  char  diagFuel[24]    = "-";

  BtState btState       = BT_IDLE;
  char    btStatus[28]  = "STARTING...";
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

volatile bool    gDemoMode       = true;
volatile bool    gForceReconnect = false;
volatile uint8_t gView           = VIEW_DRIVE;
uint8_t          gLastMainPage   = VIEW_DRIVE;
uint8_t          gRotation       = 1;
bool             gInvertColor    = false;

// Cached UI state to prevent flicker
int     prevTopBarVal = -9999;
int     prevHeroL     = -9999;
int     prevHeroR     = -9999;
int     prevCard1     = -9999;
int     prevCard2     = -9999;
int     prevCard3     = -9999;
int     prevCard4     = -9999;
int     prevHeaderSig = -9999;
String  prevStatusTxt = "";

// ============================================================================
// Helpers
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

void saveDiagField(char* dst, size_t dstSize, const String& raw) {
  String clean;
  clean.reserve(dstSize);
  for (size_t i = 0; i < raw.length() && clean.length() < dstSize - 1; i++) {
    char c = raw[i];
    if (c == '\r' || c == '\n') {
      if (clean.length() > 0 && clean[clean.length() - 1] != ' ') clean += ' ';
    } else if (c >= 32 && c <= 126) {
      clean += c;
    }
  }
  clean.trim();
  if (clean.length() == 0) clean = "(empty)";
  portENTER_CRITICAL(&dataMux);
  strncpy(dst, clean.c_str(), dstSize - 1);
  dst[dstSize - 1] = '\0';
  portEXIT_CRITICAL(&dataMux);
}

ObdData readObdSnapshot() {
  ObdData snap;
  portENTER_CRITICAL(&dataMux);
  snap = gObd;
  portEXIT_CRITICAL(&dataMux);
  return snap;
}

// Compute EV usable energy (kWh), pure EV range (km), and combined EV+Fuel range (km)
void computeRangesLocked() {
  float capAh = (gObd.hvCapAh > 5.0f && gObd.hvCapAh <= 70.0f) ? gObd.hvCapAh : OUTLANDER_TH_NOMINAL_AH;
  float packNominalKwh = (capAh * 300.0f) / 1000.0f; // 46Ah * 300V = 13.8 kWh

  // Usable EV fraction above the ~26% hybrid reserve floor
  float soc = gObd.hvSocDisp;
  float usableFrac = constrain((soc - OUTLANDER_TH_SOC_FLOOR) / (100.0f - OUTLANDER_TH_SOC_FLOOR), 0.0f, 1.0f);
  float usableMaxKwh = packNominalKwh * ((100.0f - OUTLANDER_TH_SOC_FLOOR) / 100.0f); // ~10.2 kWh new
  gObd.hvUsableKwh = usableFrac * usableMaxKwh;
  gObd.evRangeKm = (int)roundf(gObd.hvUsableKwh * OUTLANDER_TH_KM_PER_KWH);

  int fuelRangeKm = 0;
  if (gObd.hasFuel) {
    float liters = (constrain(gObd.fuelPct, 0, 100) / 100.0f) * OUTLANDER_TH_FUEL_TANK_L;
    fuelRangeKm = (int)roundf(liters * OUTLANDER_TH_KM_PER_LITER);
  }
  gObd.totalRangeKm = gObd.evRangeKm + fuelRangeKm;
}

// ============================================================================
// ELM327 Low-Level Command & Multi-Format ISO-TP Parser
// ============================================================================
String sendElmCommand(const char* cmd, uint32_t timeoutMs = 1000) {
  while (SerialBT.available()) {
    SerialBT.read();
  }
  SerialBT.print(cmd);
  SerialBT.print('\r');

  String resp;
  resp.reserve(320);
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

int extractIsoTpPayload(const String& raw, const char* marker, uint8_t* outBuf, int maxOut) {
  String flat;
  flat.reserve(raw.length());

  int start = 0;
  int len = raw.length();
  bool sawIndexed = false;
  bool sawRawFirstFrame = false;

  while (start < len) {
    int end = start;
    while (end < len && raw[end] != '\r' && raw[end] != '\n') end++;

    String line = raw.substring(start, end);
    line.trim();
    start = end + 1;

    if (line.length() == 0) continue;
    String up = line;
    up.toUpperCase();

    if (up.indexOf("SEARCH") >= 0 || up.indexOf("NO DATA") >= 0 ||
        up.indexOf("ERROR") >= 0  || up.indexOf("STOPPED") >= 0 ||
        up.indexOf("UNABLE") >= 0 || up == "?" || up == "OK") {
      continue;
    }

    int colonIdx = up.indexOf(':');
    if (colonIdx >= 0 && colonIdx <= 2) {
      sawIndexed = true;
      for (int i = colonIdx + 1; i < (int)up.length(); i++) {
        if (isxdigit((unsigned char)up[i])) flat += up[i];
      }
      continue;
    }

    String hexLine;
    hexLine.reserve(up.length());
    for (int i = 0; i < (int)up.length(); i++) {
      if (isxdigit((unsigned char)up[i])) hexLine += up[i];
    }
    if (hexLine.length() == 0) continue;
    if (hexLine.length() == 3) continue;

    if ((hexLine.length() % 2 == 1) && hexLine.length() >= 7) {
      hexLine = hexLine.substring(3);
    }

    if (!sawIndexed) {
      if (!sawRawFirstFrame && hexLine.length() >= 8 && hexLine[0] == '1' && hexLine.indexOf(marker) == 4) {
        sawRawFirstFrame = true;
        flat += hexLine.substring(4);
        continue;
      }
      if (sawRawFirstFrame && hexLine.length() >= 4 && hexLine[0] == '2') {
        flat += hexLine.substring(2);
        continue;
      }
      if (hexLine.length() >= 6 && hexLine[0] == '0' && hexLine.indexOf(marker) == 2) {
        flat += hexLine.substring(2);
        continue;
      }
      flat += hexLine;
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
bool gUseManualFc = true;

void selectStandardObdHeader() {
  sendElmCommand("ATCRA", 250);
  sendElmCommand("ATFCSM0", 250);
  sendElmCommand("ATSH7DF", 250);
}

bool decodeBmu2101(const uint8_t* d, int n) {
  if (n < 14) return false;
  if (d[0] == 0xFF && d[1] == 0xFF) return false;

  float socReal = constrain(d[0] * 0.5f - 5.0f, 0.0f, 100.0f);
  float socDisp = constrain(d[1] * 0.5f - 5.0f, 0.0f, 100.0f);
  float cMaxV   = ((uint16_t)d[2] << 8 | d[3]) / 1000.0f;
  float cMinV   = ((uint16_t)d[5] << 8 | d[6]) / 1000.0f;
  float packV   = ((uint16_t)d[8] << 8 | d[9]) / 10.0f;

  if (packV < 180.0f || packV > 420.0f) {
    if (cMaxV >= 2.5f && cMaxV <= 4.5f && cMinV >= 2.5f && cMinV <= 4.5f) {
      packV = ((cMaxV + cMinV) * 0.5f) * 80.0f;
    } else {
      packV = 0.0f;
    }
  }

  int tMaxC = (int)d[10] - 50;
  int tMinC = (int)d[12] - 50;

  float capAh = 0.0f;
  float remAh = 0.0f;
  float sohPct = 0.0f;
  if (n >= 31) {
    capAh = ((uint16_t)d[27] << 8 | d[28]) / 10.0f;
    remAh = ((uint16_t)d[29] << 8 | d[30]) / 10.0f;
    if (capAh > 5.0f && capAh <= 70.0f) {
      sohPct = constrain((capAh / OUTLANDER_TH_NOMINAL_AH) * 100.0f, 0.0f, 110.0f);
    }
  }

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

  portENTER_CRITICAL(&dataMux);
  gObd.hvSocReal  = socReal;
  gObd.hvSocDisp  = socDisp;
  gObd.cellMaxV   = cMaxV;
  gObd.cellMinV   = cMinV;
  gObd.hvPackV    = packV;
  gObd.hvTempMaxC = constrain(tMaxC, -30, 95);
  gObd.hvTempMinC = constrain(tMinC, -30, 95);
  if (capAh > 5.0f) {
    gObd.hvCapAh  = capAh;
    gObd.hvRemAh  = remAh;
    gObd.hvSohPct = sohPct;
  }
  gObd.cellDiffMv = constrain(diffMv, 0, 999);
  gObd.batFanPct  = fanPct;
  gObd.hasBmu     = true;
  computeRangesLocked();
  gObd.lastUpdateMs = millis();
  portEXIT_CRITICAL(&dataMux);
  return true;
}

bool pollOutlanderBmu() {
  uint8_t d[64];
  String r;
  int n = 0;

  sendElmCommand("ATSH761", 300);
  sendElmCommand("ATCRA762", 300);

  if (gUseManualFc) {
    String fc1 = sendElmCommand("ATFCSH761", 300);
    sendElmCommand("ATFCSD300000", 300);
    String fc3 = sendElmCommand("ATFCSM1", 300);
    if (fc1.indexOf('?') >= 0 || fc3.indexOf('?') >= 0) {
      gUseManualFc = false;
      sendElmCommand("ATFCSM0", 250);
    }
  } else {
    sendElmCommand("ATFCSM0", 250);
  }

  r = sendElmCommand("2101", 1500);
  n = extractIsoTpPayload(r, "6101", d, sizeof(d));

  if (n < 14 && gUseManualFc) {
    sendElmCommand("ATFCSM0", 250);
    String r2 = sendElmCommand("2101", 1500);
    int n2 = extractIsoTpPayload(r2, "6101", d, sizeof(d));
    if (n2 >= 14) {
      gUseManualFc = false;
      r = r2;
      n = n2;
    }
  }

  saveDiagField(gObd.diagBmu, sizeof(gObd.diagBmu), r);
  portENTER_CRITICAL(&dataMux);
  gObd.diagBmuBytes = n;
  portEXIT_CRITICAL(&dataMux);

  selectStandardObdHeader();
  return decodeBmu2101(d, n);
}

bool initElm327Outlander() {
  setBtStatus(BT_INIT_ELM, "INIT ELM327...");
  gUseManualFc = true;

  String r = sendElmCommand("ATZ", 1800);
  if (r.length() == 0) {
    vTaskDelay(pdMS_TO_TICKS(300));
    r = sendElmCommand("ATZ", 1800);
  }
  String ver = sendElmCommand("ATI", 600);
  saveDiagField(gObd.diagElmVer, sizeof(gObd.diagElmVer), ver.length() ? ver : r);

  sendElmCommand("ATE0", 500);
  sendElmCommand("ATL0", 500);
  sendElmCommand("ATS0", 500);
  sendElmCommand("ATH0", 500);
  sendElmCommand("ATCAF1", 500);
  sendElmCommand("ATST64", 500);

  sendElmCommand("ATSP6", 700);
  selectStandardObdHeader();
  String probe = sendElmCommand("0100", 2000);
  if (probe.indexOf("41") < 0) {
    sendElmCommand("ATSP0", 700);
    probe = sendElmCommand("0100", 2500);
  }
  saveDiagField(gObd.diagStd, sizeof(gObd.diagStd), probe);

  String dp = sendElmCommand("ATDP", 600);
  saveDiagField(gObd.diagProto, sizeof(gObd.diagProto), dp);

  String rv = sendElmCommand("ATRV", 800);
  saveDiagField(gObd.diagAtrv, sizeof(gObd.diagAtrv), rv);
  float v = 0;
  if (parseVoltageText(rv, v)) {
    portENTER_CRITICAL(&dataMux);
    gObd.battery12V = v;
    gObd.hasBattery12V = true;
    portEXIT_CRITICAL(&dataMux);
  }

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
  uint32_t noEcuCount = 0;
  uint32_t lastBmuMs = 0;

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
          noEcuCount = 0;
          lastBmuMs = millis();
          setBtStatus(BT_NO_ECU, "BT OK/WAIT ECU");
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
    bool ecuOk = false;

    // Poll BMU (0x761 2101) for HV Battery Level, SOH, Temp & EV Range
    uint32_t bmuIntervalMs = (gView == VIEW_PHEV || gView == VIEW_DIAG) ? 1000 : 2000;
    if (millis() - lastBmuMs >= bmuIntervalMs) {
      lastBmuMs = millis();
      if (pollOutlanderBmu()) {
        ecuOk = true;
      }
    }

    // Standard Engine OBD-II PIDs (7DF -> 7E8)
    String r = sendElmCommand("010D", 550);
    if (extractIsoTpPayload(r, "410D", b, 1) >= 1) {
      portENTER_CRITICAL(&dataMux);
      gObd.speedKmh = b[0];
      gObd.hasSpeed = true;
      gObd.lastUpdateMs = millis();
      portEXIT_CRITICAL(&dataMux);
      ecuOk = true;
    }

    r = sendElmCommand("010C", 550);
    if (extractIsoTpPayload(r, "410C", b, 2) >= 2) {
      int rpmVal = ((int)b[0] * 256 + (int)b[1]) / 4;
      portENTER_CRITICAL(&dataMux);
      gObd.rpm = rpmVal;
      gObd.hasRpm = true;
      gObd.lastUpdateMs = millis();
      portEXIT_CRITICAL(&dataMux);
      ecuOk = true;
    } else if (cycle % 4 == 0) {
      saveDiagField(gObd.diagStd, sizeof(gObd.diagStd), r);
    }

    r = sendElmCommand("0104", 550);
    if (extractIsoTpPayload(r, "4104", b, 1) >= 1) {
      int loadPct = ((int)b[0] * 100) / 255;
      portENTER_CRITICAL(&dataMux);
      gObd.engineLoad = loadPct;
      gObd.hasLoad = true;
      gObd.lastUpdateMs = millis();
      portEXIT_CRITICAL(&dataMux);
      ecuOk = true;
    }

    // Stagger slower standard PIDs: Coolant, 12V, Intake, Fuel Tank Level (012F)
    uint8_t slowSlot = cycle % 4;
    if (slowSlot == 0) {
      r = sendElmCommand("0105", 550);
      if (extractIsoTpPayload(r, "4105", b, 1) >= 1) {
        portENTER_CRITICAL(&dataMux);
        gObd.coolantC = (int)b[0] - 40;
        gObd.hasCoolant = true;
        gObd.lastUpdateMs = millis();
        portEXIT_CRITICAL(&dataMux);
        ecuOk = true;
      }
    } else if (slowSlot == 1) {
      r = sendElmCommand("ATRV", 550);
      saveDiagField(gObd.diagAtrv, sizeof(gObd.diagAtrv), r);
      float volts = 0.0f;
      bool vOk = parseVoltageText(r, volts);
      if (!vOk) {
        r = sendElmCommand("0142", 550);
        if (extractIsoTpPayload(r, "4142", b, 2) >= 2) {
          volts = ((int)b[0] * 256 + (int)b[1]) / 1000.0f;
          vOk = true;
          ecuOk = true;
        }
      }
      if (vOk) {
        portENTER_CRITICAL(&dataMux);
        gObd.battery12V = volts;
        gObd.hasBattery12V = true;
        portEXIT_CRITICAL(&dataMux);
      }
    } else if (slowSlot == 2) {
      r = sendElmCommand("010F", 550);
      if (extractIsoTpPayload(r, "410F", b, 1) >= 1) {
        portENTER_CRITICAL(&dataMux);
        gObd.intakeC = (int)b[0] - 40;
        gObd.hasIntake = true;
        gObd.lastUpdateMs = millis();
        portEXIT_CRITICAL(&dataMux);
        ecuOk = true;
      }
    } else {
      // Fuel Tank Level (PID 01 2F) -> used for Combined EV + Fuel Range
      r = sendElmCommand("012F", 550);
      saveDiagField(gObd.diagFuel, sizeof(gObd.diagFuel), r);
      if (extractIsoTpPayload(r, "412F", b, 1) >= 1) {
        portENTER_CRITICAL(&dataMux);
        gObd.fuelPct = ((int)b[0] * 100) / 255;
        gObd.hasFuel = true;
        computeRangesLocked();
        portEXIT_CRITICAL(&dataMux);
        ecuOk = true;
      }
    }

    if (ecuOk) {
      noEcuCount = 0;
      setBtStatus(BT_CONNECTED, "PHEV LIVE");
    } else {
      noEcuCount++;
      if (noEcuCount >= 3)  setBtStatus(BT_NO_ECU, "BT OK/NO ECU");
      if (noEcuCount >= 24) {
        SerialBT.disconnect();
        noEcuCount = 0;
      }
    }

    cycle++;
    vTaskDelay(pdMS_TO_TICKS(30));
  }
}

// ============================================================================
// Realistic Mitsubishi Outlander PHEV (Thailand) Demo Simulator
// ============================================================================
ObdData generateDemoData() {
  static float t = 0.0f;
  t += 0.04f;

  ObdData d;
  d.btState = BT_IDLE;

  float phase = fmodf(t, 24.0f);
  if (phase < 9.0f) {
    d.speedKmh   = constrain((int)(28.0f + 26.0f * sinf(phase * 0.7f)), 0, 60);
    d.rpm        = 0;
    d.engineLoad = 0;
    d.coolantC   = 56;
  } else if (phase < 16.0f) {
    d.speedKmh   = constrain((int)(42.0f + 18.0f * sinf(phase * 0.8f)), 18, 62);
    d.rpm        = constrain((int)(2200 + 850 * sinf(phase * 1.1f)), 1400, 3400);
    d.engineLoad = constrain((int)(58 + 20 * sinf(phase * 1.1f)), 35, 85);
    d.coolantC   = 84;
  } else {
    d.speedKmh   = constrain((int)(96.0f + 28.0f * sinf(phase * 0.7f)), 68, 128);
    d.rpm        = constrain((int)(d.speedKmh * 27.5f), 1900, 3800);
    d.engineLoad = constrain((int)(48 + 26 * sinf(phase * 0.9f)), 30, 88);
    d.coolantC   = 89;
  }

  d.battery12V = 14.1f + 0.15f * sinf(t * 0.5f);
  d.intakeC    = constrain((int)(37 + 4 * sinf(t * 0.3f)), 32, 46);
  d.fuelPct    = 72;
  d.hvSocDisp  = constrain(76.0f - 22.0f * (0.5f + 0.5f * sinf(t * 0.12f)), 26.0f, 94.0f);
  d.hvSocReal  = d.hvSocDisp;
  d.hvPackV    = 296.0f + (d.hvSocDisp * 0.34f);
  d.hvCapAh    = 41.4f;
  d.hvRemAh    = d.hvCapAh * (d.hvSocDisp / 100.0f);
  d.hvSohPct   = (d.hvCapAh / OUTLANDER_TH_NOMINAL_AH) * 100.0f;

  float usableFrac = constrain((d.hvSocDisp - OUTLANDER_TH_SOC_FLOOR) / (100.0f - OUTLANDER_TH_SOC_FLOOR), 0.0f, 1.0f);
  float packKwh = (d.hvCapAh * 300.0f) / 1000.0f;
  d.hvUsableKwh  = usableFrac * packKwh * ((100.0f - OUTLANDER_TH_SOC_FLOOR) / 100.0f);
  d.evRangeKm    = (int)roundf(d.hvUsableKwh * OUTLANDER_TH_KM_PER_KWH);
  d.totalRangeKm = d.evRangeKm + (int)roundf((d.fuelPct / 100.0f) * OUTLANDER_TH_FUEL_TANK_L * OUTLANDER_TH_KM_PER_LITER);

  d.hvTempMaxC = constrain((int)(34 + 3 * sinf(t * 0.2f)), 29, 41);
  d.hvTempMinC = d.hvTempMaxC - 2;
  d.cellDiffMv = constrain((int)(12 + 5 * sinf(t * 0.5f)), 6, 24);
  d.batFanPct  = (d.hvTempMaxC >= 35) ? 45 : 20;

  d.hasSpeed = d.hasRpm = d.hasCoolant = d.hasBattery12V = d.hasIntake = d.hasLoad = d.hasFuel = true;
  d.hasBmu = true;
  strcpy(d.btStatus, "DEMO PHEV");
  return d;
}

// ============================================================================
// Drive Mode Helper
// ============================================================================
void getDriveMode(const ObdData& d, const char*& label, uint16_t& color) {
  if (!d.hasSpeed && !d.hasRpm) {
    label = d.btStatus;
    color = (d.btState == BT_ERROR) ? COL_RED : (d.btState == BT_NO_ECU ? COL_AMBER : COL_BLUE);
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
// UI Drawing Helpers (Zero-Overlap + Battery & Range Prominent)
// ============================================================================
void invalidateCache() {
  prevTopBarVal = prevHeroL = prevHeroR = prevCard1 = prevCard2 = prevCard3 = prevCard4 = -9999;
  prevHeaderSig = -9999;
  prevStatusTxt = "";
}

void drawHeroCardFrame(int x, int y, int w, int h, const char* title, const char* unit, uint16_t accent) {
  tft.fillRoundRect(x, y, w, h, 7, COL_CARD);
  tft.drawRoundRect(x, y, w, h, 7, COL_CARD_BORDER);
  tft.fillRect(x + 8, y + 1, 28, 2, accent);

  tft.setTextDatum(TL_DATUM);
  tft.setTextColor(accent, COL_CARD);
  tft.drawString(title, x + 8, y + 4, 2);

  if (unit && unit[0]) {
    tft.setTextDatum(TR_DATUM);
    tft.setTextColor(COL_TEXT_DIM, COL_CARD);
    tft.drawString(unit, x + w - 8, y + 4, 2);
  }
}

void drawSmallCardFrame(int x, int y, int w, int h, const char* title, const char* unit, uint16_t accent) {
  tft.fillRoundRect(x, y, w, h, 7, COL_CARD);
  tft.drawRoundRect(x, y, w, h, 7, COL_CARD_BORDER);
  tft.fillRect(x + 8, y + 1, 26, 2, accent);

  tft.setTextDatum(TL_DATUM);
  tft.setTextColor(accent, COL_CARD);
  tft.drawString(title, x + 8, y + 4, 1);

  if (unit && unit[0]) {
    tft.setTextDatum(TR_DATUM);
    tft.setTextColor(COL_TEXT_DIM, COL_CARD);
    tft.drawString(unit, x + w - 8, y + 4, 1);
  }
}

void drawStaticDashboard() {
  tft.fillScreen(COL_BG);
  tft.fillRect(0, 0, 320, 21, COL_HEADER);
  tft.drawFastHLine(0, 21, 320, COL_CARD_BORDER);

  if (gView == VIEW_DRIVE) {
    // Dedicated EV Battery & Driving Range Strip (y: 24..46, h=22)
    tft.fillRoundRect(6, 24, 308, 22, 5, COL_CARD);
    tft.drawRoundRect(6, 24, 308, 22, 5, COL_CARD_BORDER);

    // Hero Cards (y: 50..134, h=84)
    drawHeroCardFrame(6,   50, 151, 84, "SPEED",    "km/h",  COL_CYAN);
    drawHeroCardFrame(163, 50, 151, 84, "ICE RPM",  "r/min", COL_AMBER);

    // Bottom 2x2 Cards (h=46)
    drawSmallCardFrame(6,   139, 151, 46, "COOLANT",  "C",   COL_BLUE);
    drawSmallCardFrame(163, 139, 151, 46, "12V BATT", "V",   COL_GREEN);
    drawSmallCardFrame(6,   190, 151, 46, "INTAKE",   "C",   COL_CYAN);
    drawSmallCardFrame(163, 190, 151, 46, "ENG LOAD", "%",   COL_AMBER);
  } else {
    // Page 2: EV BATTERY LEVEL & DRIVING RANGE HERO VIEW
    drawHeroCardFrame(6,   42, 151, 92, "EV BATT",  "%",     COL_GREEN);
    drawHeroCardFrame(163, 42, 151, 92, "EV RANGE", "km",    COL_CYAN);

    drawSmallCardFrame(6,   139, 151, 46, "HV PACK",    "V / kWh",   COL_CYAN);
    drawSmallCardFrame(163, 139, 151, 46, "SOH (46Ah)", "% / Ah",    COL_GREEN);
    drawSmallCardFrame(6,   190, 151, 46, "HV TEMP",    "Max/Min C", COL_AMBER);
    drawSmallCardFrame(163, 190, 151, 46, "CELL / FAN", "mV / %",    COL_BLUE);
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
    modeCol = (d.btState == BT_ERROR) ? COL_RED : (d.btState == BT_NO_ECU ? COL_AMBER : COL_BLUE);
  }

  int sig = ((int)gView << 12) | ((int)gDemoMode << 11) | ((int)d.btState << 8);
  String statusStr(modeLabel);

  if (sig == prevHeaderSig && statusStr == prevStatusTxt) return;
  prevHeaderSig = sig;
  prevStatusTxt = statusStr;

  tft.fillRect(0, 0, 178, 20, COL_HEADER);
  tft.fillCircle(9, 10, 4, modeCol);

  tft.setTextDatum(ML_DATUM);
  tft.setTextColor(modeCol, COL_HEADER);
  tft.drawString(modeLabel, 18, 11, 2);

  uint16_t pBg = (gView == VIEW_PHEV) ? COL_GREEN : 0x1A68;
  uint16_t pFg = (gView == VIEW_PHEV) ? TFT_BLACK : COL_TEXT_MAIN;
  tft.fillRoundRect(180, 2, 46, 17, 4, pBg);
  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(pFg, pBg);
  tft.drawString(gView == VIEW_DRIVE ? "PHEV" : "DRV", 203, 11, 1);

  uint16_t mBg = gDemoMode ? COL_CYAN : 0x2146;
  uint16_t mFg = gDemoMode ? TFT_BLACK : COL_TEXT_MAIN;
  tft.fillRoundRect(230, 2, 44, 17, 4, mBg);
  tft.setTextColor(mFg, mBg);
  tft.drawString(gDemoMode ? "DEMO" : "LIVE", 252, 11, 1);

  tft.fillRoundRect(278, 2, 37, 17, 4, 0x2987);
  tft.setTextColor(COL_TEXT_MAIN, 0x2987);
  tft.drawString("CFG", 296, 11, 1);
}

void drawTopSegmentBar(int lit) {
  const int totalSegs = 32;
  lit = constrain(lit, 0, totalSegs);
  if (lit == prevTopBarVal) return;
  prevTopBarVal = lit;

  const int startX = 6;
  const int y = 25;
  const int segW = 8;
  const int gap = 2;
  const int h = 12;

  for (int i = 0; i < totalSegs; i++) {
    int sx = startX + i * (segW + gap);
    uint16_t col = COL_BAR_BG;
    if (i < lit) {
      if (lit <= 6)       col = COL_RED;
      else if (lit <= 11) col = COL_AMBER;
      else                col = (i < 22) ? COL_GREEN : COL_CYAN;
    }
    tft.fillRoundRect(sx, y, segW, h, 2, col);
  }
}

// Page 1 Compact Battery Level + EV/Total Range Strip (y: 24..46)
void drawDriveBatteryRangeStrip(const ObdData& d) {
  int socInt = d.hasBmu ? (int)roundf(d.hvSocDisp) : -1;
  int rngKey = d.hasBmu ? (socInt * 10000 + d.evRangeKm * 100 + (d.hasFuel ? d.fuelPct : 99)) : -1;
  if (rngKey == prevTopBarVal) return;
  prevTopBarVal = rngKey;

  tft.fillRoundRect(7, 25, 306, 20, 4, COL_CARD);

  // Left: Battery icon + Percentage
  uint16_t batCol = !d.hasBmu ? COL_TEXT_DIM : (socInt <= 20 ? COL_RED : (socInt <= 35 ? COL_AMBER : COL_GREEN));
  tft.drawRect(13, 30, 18, 10, batCol);
  tft.fillRect(31, 32, 2, 6, batCol);
  if (d.hasBmu) {
    int fillW = map(constrain(socInt, 0, 100), 0, 100, 0, 14);
    if (fillW > 0) tft.fillRect(15, 32, fillW, 6, batCol);
  }

  char batTxt[12];
  if (d.hasBmu) snprintf(batTxt, sizeof(batTxt), "%d%%", socInt);
  else          strcpy(batTxt, "--%");
  tft.setTextDatum(ML_DATUM);
  tft.setTextColor(batCol, COL_CARD);
  tft.drawString(batTxt, 38, 35, 2);

  // Middle: Battery bar (x: 80..176)
  tft.fillRoundRect(80, 31, 96, 8, 3, COL_BAR_BG);
  if (d.hasBmu) {
    int bw = map(constrain(socInt, 0, 100), 0, 100, 0, 96);
    if (bw > 3) tft.fillRoundRect(80, 31, bw, 8, 3, batCol);
  }

  // Right: EV Range km (and total km if fuel PID available)
  char rngTxt[24];
  if (d.hasBmu) {
    if (d.hasFuel && d.totalRangeKm > d.evRangeKm) {
      snprintf(rngTxt, sizeof(rngTxt), "EV %dkm (%d)", d.evRangeKm, d.totalRangeKm);
    } else {
      snprintf(rngTxt, sizeof(rngTxt), "EV %d km", d.evRangeKm);
    }
  } else {
    strcpy(rngTxt, "EV -- km");
  }
  tft.setTextDatum(MR_DATUM);
  tft.setTextColor(d.hasBmu ? COL_CYAN : COL_TEXT_DIM, COL_CARD);
  tft.drawString(rngTxt, 308, 35, 2);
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
  smallSprite.setTextDatum(MC_DATUM);
  smallSprite.setTextColor(fgCol, COL_CARD);
  smallSprite.drawString(text, smallSprite.width() / 2, smallSprite.height() / 2 + 1, font);
  smallSprite.pushSprite(cardX + 8, cardY + 14);

  drawProgressBar(cardX + 8, cardY + 40, 135, 3, pct, fgCol);
}

// ============================================================================
// Page 1 Updater: Driving + Engine + Always-Visible Battery & Range Strip
// ============================================================================
void updateDrivePage(const ObdData& d) {
  drawDriveBatteryRangeStrip(d);

  int spVal = d.hasSpeed ? d.speedKmh : -1;
  if (spVal != prevHeroL) {
    prevHeroL = spVal;
    char buf[10];
    uint16_t col = COL_TEXT_MAIN;
    if (spVal < 0) { strcpy(buf, "---"); col = COL_TEXT_DIM; }
    else {
      snprintf(buf, sizeof(buf), "%d", spVal);
      if (spVal >= 135) col = COL_RED;
      else if (spVal >= 115) col = COL_AMBER;
    }
    drawHeroValue(10, 70, buf, col, 6);
    drawProgressBar(14, 124, 135, 5, spVal > 0 ? map(constrain(spVal, 0, 180), 0, 180, 0, 100) : 0,
                    spVal >= 135 ? COL_RED : COL_CYAN);
  }

  int rpmVal = d.hasRpm ? d.rpm : -1;
  if (rpmVal != prevHeroR) {
    prevHeroR = rpmVal;
    char buf[10];
    uint16_t col = COL_TEXT_MAIN;
    uint8_t font = 6;
    if (rpmVal < 0) { strcpy(buf, "----"); col = COL_TEXT_DIM; }
    else if (rpmVal == 0) { strcpy(buf, "EV"); col = COL_GREEN; font = 4; }
    else {
      snprintf(buf, sizeof(buf), "%d", rpmVal);
      if (rpmVal >= 4800) col = COL_RED;
      else if (rpmVal >= 3600) col = COL_AMBER;
    }
    drawHeroValue(167, 70, buf, col, font);
    drawProgressBar(171, 124, 135, 5, rpmVal > 0 ? map(constrain(rpmVal, 0, OUTLANDER_TH_MAX_RPM), 0, OUTLANDER_TH_MAX_RPM, 0, 100) : 0,
                    rpmVal == 0 ? COL_GREEN : (rpmVal >= 4800 ? COL_RED : COL_AMBER));
  }

  int clVal = d.hasCoolant ? d.coolantC : -999;
  if (clVal != prevCard1) {
    prevCard1 = clVal;
    char buf[12];
    uint16_t col = COL_GREEN;
    int pct = 0;
    if (clVal == -999) { strcpy(buf, "--"); col = COL_TEXT_DIM; }
    else {
      snprintf(buf, sizeof(buf), "%d", clVal);
      if (clVal >= 100) col = COL_RED;
      else if (clVal < 60) col = COL_BLUE;
      pct = map(constrain(clVal, 20, 120), 20, 120, 0, 100);
    }
    drawSmallMetric(6, 139, buf, col, pct, 4);
  }

  int batDeci = d.hasBattery12V ? (int)roundf(d.battery12V * 10.0f) : -999;
  if (batDeci != prevCard2) {
    prevCard2 = batDeci;
    char buf[12];
    uint16_t col = COL_GREEN;
    int pct = 0;
    if (batDeci == -999) { strcpy(buf, "--.-"); col = COL_TEXT_DIM; }
    else {
      snprintf(buf, sizeof(buf), "%.1f", batDeci / 10.0f);
      if (batDeci < 118 || batDeci > 152) col = COL_RED;
      else if (batDeci < 126) col = COL_AMBER;
      pct = map(constrain(batDeci, 105, 150), 105, 150, 0, 100);
    }
    drawSmallMetric(163, 139, buf, col, pct, 4);
  }

  int iatVal = d.hasIntake ? d.intakeC : -999;
  if (iatVal != prevCard3) {
    prevCard3 = iatVal;
    char buf[12];
    uint16_t col = COL_CYAN;
    int pct = 0;
    if (iatVal == -999) { strcpy(buf, "--"); col = COL_TEXT_DIM; }
    else {
      snprintf(buf, sizeof(buf), "%d", iatVal);
      if (iatVal >= 62) col = COL_RED;
      else if (iatVal >= 50) col = COL_AMBER;
      pct = map(constrain(iatVal, 15, 80), 15, 80, 0, 100);
    }
    drawSmallMetric(6, 190, buf, col, pct, 4);
  }

  int ldVal = d.hasLoad ? d.engineLoad : -999;
  if (ldVal != prevCard4) {
    prevCard4 = ldVal;
    char buf[12];
    uint16_t col = COL_GREEN;
    int pct = 0;
    if (ldVal == -999) { strcpy(buf, "--"); col = COL_TEXT_DIM; }
    else {
      snprintf(buf, sizeof(buf), "%d", ldVal);
      if (ldVal >= 88) col = COL_RED;
      else if (ldVal >= 70) col = COL_AMBER;
      pct = constrain(ldVal, 0, 100);
    }
    drawSmallMetric(163, 190, buf, col, pct, 4);
  }
}

// ============================================================================
// Page 2 Updater: EV BATTERY LEVEL & DRIVING RANGE FOCUS + BMU HEALTH
// ============================================================================
void updatePhevPage(const ObdData& d) {
  int socDeci = d.hasBmu ? (int)roundf(d.hvSocDisp * 10.0f) : -999;
  drawTopSegmentBar(d.hasBmu ? map(constrain((int)roundf(d.hvSocDisp), 0, 100), 0, 100, 0, 32) : 0);

  // Hero Left: EV BATTERY (%) + usable kWh
  if (socDeci != prevHeroL) {
    prevHeroL = socDeci;
    char buf[10];
    uint16_t col = COL_GREEN;
    int pct = 0;
    if (socDeci == -999) { strcpy(buf, "--.-"); col = COL_TEXT_DIM; }
    else {
      snprintf(buf, sizeof(buf), "%.1f", socDeci / 10.0f);
      pct = constrain(socDeci / 10, 0, 100);
      if (pct <= 20) col = COL_RED;
      else if (pct <= 35) col = COL_AMBER;
    }
    drawHeroValue(10, 62, buf, col, 6);

    // Sub-label: usable kWh
    tft.fillRect(14, 111, 135, 11, COL_CARD);
    tft.setTextDatum(MC_DATUM);
    tft.setTextColor(COL_TEXT_DIM, COL_CARD);
    if (d.hasBmu) {
      char sub[22];
      snprintf(sub, sizeof(sub), "USABLE %.1f kWh", d.hvUsableKwh);
      tft.drawString(sub, 81, 116, 1);
    }
    drawProgressBar(14, 124, 135, 5, pct, col);
  }

  // Hero Right: EV RANGE (km) + Total EV+Fuel Range
  int rngKey = d.hasBmu ? (d.evRangeKm * 1000 + (d.hasFuel ? d.totalRangeKm : 0)) : -999;
  if (rngKey != prevHeroR) {
    prevHeroR = rngKey;
    char buf[10];
    uint16_t col = COL_CYAN;
    int pct = 0;
    if (rngKey == -999) { strcpy(buf, "---"); col = COL_TEXT_DIM; }
    else {
      snprintf(buf, sizeof(buf), "%d", d.evRangeKm);
      pct = map(constrain(d.evRangeKm, 0, 55), 0, 55, 0, 100);
      if (d.evRangeKm <= 8) col = COL_RED;
      else if (d.evRangeKm <= 18) col = COL_AMBER;
    }
    drawHeroValue(167, 62, buf, col, 6);

    // Sub-label: Total Range (EV + Fuel)
    tft.fillRect(171, 111, 135, 11, COL_CARD);
    tft.setTextDatum(MC_DATUM);
    tft.setTextColor(COL_TEXT_DIM, COL_CARD);
    if (d.hasBmu) {
      char sub[24];
      if (d.hasFuel) snprintf(sub, sizeof(sub), "TOT %dkm | FUEL %d%%", d.totalRangeKm, d.fuelPct);
      else           snprintf(sub, sizeof(sub), "OUTLANDER 13.8kWh");
      tft.drawString(sub, 238, 116, 1);
    }
    drawProgressBar(171, 124, 135, 5, pct, col);
  }

  // Card 1: HV PACK VOLTAGE (V)
  int hvVKey = (d.hasBmu && d.hvPackV > 100.0f) ? (int)roundf(d.hvPackV * 10.0f) : -999;
  if (hvVKey != prevCard1) {
    prevCard1 = hvVKey;
    char buf[14];
    uint16_t col = COL_CYAN;
    int pct = 0;
    if (hvVKey == -999) { strcpy(buf, "--"); col = COL_TEXT_DIM; }
    else {
      snprintf(buf, sizeof(buf), "%.0fV", d.hvPackV);
      pct = map(constrain(hvVKey, 2600, 3360), 2600, 3360, 0, 100);
      if (hvVKey < 2750) col = COL_RED;
      else if (hvVKey < 2900) col = COL_AMBER;
    }
    drawSmallMetric(6, 139, buf, col, pct, 4);
  }

  // Card 2: SOH (%) & Capacity Ah
  int sohKey = (d.hasBmu && d.hvCapAh > 5.0f) ? ((int)roundf(d.hvSohPct * 10.0f) * 1000 + (int)roundf(d.hvCapAh * 10.0f)) : -999;
  if (sohKey != prevCard2) {
    prevCard2 = sohKey;
    char buf[16];
    uint16_t col = COL_GREEN;
    int pct = 0;
    if (sohKey == -999) { strcpy(buf, "--"); col = COL_TEXT_DIM; }
    else {
      snprintf(buf, sizeof(buf), "%.0f%%  %.1fA", d.hvSohPct, d.hvCapAh);
      pct = constrain((int)roundf(d.hvSohPct), 0, 100);
      if (pct < 70) col = COL_RED;
      else if (pct < 80) col = COL_AMBER;
    }
    drawSmallMetric(163, 139, buf, col, pct, 2);
  }

  // Card 3: HV BATTERY TEMP (Max / Min C)
  int hvTempKey = d.hasBmu ? (d.hvTempMaxC * 100 + d.hvTempMinC) : -999;
  if (hvTempKey != prevCard3) {
    prevCard3 = hvTempKey;
    char buf[14];
    uint16_t col = COL_GREEN;
    int pct = 0;
    if (hvTempKey == -999) { strcpy(buf, "--"); col = COL_TEXT_DIM; }
    else {
      snprintf(buf, sizeof(buf), "%d / %d", d.hvTempMaxC, d.hvTempMinC);
      pct = map(constrain(d.hvTempMaxC, 15, 55), 15, 55, 0, 100);
      if (d.hvTempMaxC >= 43) col = COL_RED;
      else if (d.hvTempMaxC >= 38) col = COL_AMBER;
    }
    drawSmallMetric(6, 190, buf, col, pct, 4);
  }

  // Card 4: CELL DIFF (mV) & FAN (%)
  int cfKey = d.hasBmu ? (d.cellDiffMv * 200 + d.batFanPct) : -999;
  if (cfKey != prevCard4) {
    prevCard4 = cfKey;
    char buf[16];
    uint16_t col = COL_BLUE;
    int pct = 0;
    if (cfKey == -999) { strcpy(buf, "--"); col = COL_TEXT_DIM; }
    else {
      snprintf(buf, sizeof(buf), "%dmV / %d%%", d.cellDiffMv, d.batFanPct);
      pct = map(constrain(d.cellDiffMv, 0, 80), 0, 80, 0, 100);
      if (d.cellDiffMv >= 50) col = COL_RED;
      else if (d.cellDiffMv >= 30) col = COL_AMBER;
      else col = COL_GREEN;
    }
    drawSmallMetric(163, 190, buf, col, pct, 2);
  }
}

void updateDashboard(const ObdData& d) {
  drawHeaderBar(d);
  if (gView == VIEW_DRIVE) updateDrivePage(d);
  else                     updatePhevPage(d);

  bool overheat = (d.hasCoolant && d.coolantC >= 100) || (d.hasBmu && d.hvTempMaxC >= 43);
  bool highRpm  = d.hasRpm && d.rpm >= 5000;
  if (overheat || highRpm) {
    setRgbLed(((millis() / 150) % 2) == 0, false, false);
  } else if (!gDemoMode && (d.btState == BT_SCANNING || d.btState == BT_CONNECTING)) {
    setRgbLed(false, false, ((millis() / 500) % 2) == 0);
  } else {
    setRgbLed(false, false, false);
  }
}

// ============================================================================
// Settings & Raw OBD Diagnostics Screens
// ============================================================================
void drawSettingsScreen() {
  tft.fillScreen(COL_BG);
  tft.fillRect(0, 0, 320, 26, COL_HEADER);
  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(COL_CYAN, COL_HEADER);
  tft.drawString("OUTLANDER PHEV TH - SETTINGS", 160, 13, 2);

  auto drawBtn = [](int x, int y, int w, int h, const char* label, uint16_t bg) {
    tft.fillRoundRect(x, y, w, h, 7, bg);
    tft.drawRoundRect(x, y, w, h, 7, COL_CARD_BORDER);
    tft.setTextDatum(MC_DATUM);
    tft.setTextColor(COL_TEXT_MAIN, bg);
    tft.drawString(label, x + w / 2, y + h / 2, 2);
  };

  drawBtn(16,  34, 288, 34, gRotation == 1 ? "ROTATE 180 DEG  (NORMAL)" : "ROTATE 180 DEG  (FLIPPED)", COL_CARD);
  drawBtn(16,  74, 288, 34, gInvertColor   ? "INVERT COLORS   (ON)"     : "INVERT COLORS   (OFF)",     COL_CARD);
  drawBtn(16, 114, 288, 34, "RESCAN / RECONNECT ELM327", 0x1A68);
  drawBtn(16, 154, 288, 34, "OBD RAW DIAGNOSTICS",       0x4208);
  drawBtn(16, 196, 288, 36, "BACK TO DASHBOARD",         0x04A3);
}

void drawDiagScreen(const ObdData& d) {
  tft.fillScreen(COL_BG);
  tft.fillRect(0, 0, 320, 24, COL_HEADER);
  tft.setTextDatum(ML_DATUM);
  tft.setTextColor(COL_CYAN, COL_HEADER);
  tft.drawString("OBD RAW DIAG (Tap to Back)", 8, 12, 2);

  int y = 32;
  auto row = [&](const char* k, const char* v, uint16_t vc) {
    tft.setTextDatum(TL_DATUM);
    tft.setTextColor(COL_AMBER, COL_BG);
    tft.drawString(k, 8, y, 2);
    tft.setTextColor(vc, COL_BG);
    tft.drawString(v, 76, y, 2);
    y += 24;
  };

  row("STATUS:", d.btStatus, d.btState == BT_CONNECTED ? COL_GREEN : COL_RED);
  row("ELM:",    d.diagElmVer, COL_TEXT_MAIN);
  row("PROTO:",  d.diagProto, COL_CYAN);
  row("12V:",    d.diagAtrv, COL_GREEN);
  row("STD:",    d.diagStd, COL_TEXT_MAIN);

  char bmuHdr[20];
  snprintf(bmuHdr, sizeof(bmuHdr), "BMU(%d):", d.diagBmuBytes);
  row(bmuHdr, d.diagBmu, d.diagBmuBytes >= 14 ? COL_GREEN : COL_RED);
  row("FUEL:",   d.diagFuel, COL_TEXT_DIM);

  tft.setTextDatum(BC_DATUM);
  tft.setTextColor(COL_TEXT_DIM, COL_BG);
  tft.drawString(gUseManualFc ? "FC=MANUAL (ATFCSM1) | Tap screen to return" : "FC=AUTO (ATFCSM0) | Tap screen to return", 160, 236, 1);
}

// ============================================================================
// Input Handling
// ============================================================================
void applyDisplayConfig() {
  tft.setRotation(gRotation);
  tft.invertDisplay(gInvertColor);
  ts.setRotation(gRotation);
}

void switchMainPage() {
  gView = (gView == VIEW_DRIVE) ? VIEW_PHEV : VIEW_DRIVE;
  gLastMainPage = gView;
  prefs.putUChar("page", gView);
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

  if (gView == VIEW_DIAG) {
    gView = gLastMainPage;
    drawStaticDashboard();
    return;
  }

  if (gView == VIEW_SETTINGS) {
    if (ty >= 32 && ty <= 70) {
      gRotation = (gRotation == 1) ? 3 : 1;
      prefs.putUChar("rot", gRotation);
      applyDisplayConfig();
      drawSettingsScreen();
    } else if (ty >= 72 && ty <= 110) {
      gInvertColor = !gInvertColor;
      prefs.putBool("inv", gInvertColor);
      applyDisplayConfig();
      drawSettingsScreen();
    } else if (ty >= 112 && ty <= 150) {
      gDemoMode = false;
      prefs.putBool("demo", false);
      gForceReconnect = true;
      gView = gLastMainPage;
      drawStaticDashboard();
    } else if (ty >= 152 && ty <= 190) {
      gView = VIEW_DIAG;
      drawDiagScreen(readObdSnapshot());
    } else if (ty >= 194) {
      gView = gLastMainPage;
      drawStaticDashboard();
    }
    return;
  }

  if (ty <= 40 && tx >= 175 && tx < 228) {
    switchMainPage();
  } else if (ty <= 40 && tx >= 228 && tx < 276) {
    gDemoMode = !gDemoMode;
    prefs.putBool("demo", gDemoMode);
    invalidateCache();
  } else if (ty <= 40 && tx >= 276) {
    gView = VIEW_SETTINGS;
    drawSettingsScreen();
  } else if (ty > 48) {
    switchMainPage();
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
    if (gView == VIEW_SETTINGS) drawSettingsScreen();
    else if (gView == VIEW_DIAG) drawDiagScreen(readObdSnapshot());
    else drawStaticDashboard();
  } else if (!pressed && wasPressed) {
    wasPressed = false;
    if (!longHandled && (millis() - pressStartMs > 50)) {
      gDemoMode = !gDemoMode;
      prefs.putBool("demo", gDemoMode);
      if (gView == VIEW_SETTINGS || gView == VIEW_DIAG) {
        gView = gLastMainPage;
        drawStaticDashboard();
      } else {
        invalidateCache();
      }
    }
  }
}

// ============================================================================
// Setup & Loop
// ============================================================================
void setup() {
  Serial.begin(115200);
  delay(200);
  Serial.println("\n=== Mitsubishi Outlander PHEV (TH GG3W) CYD Gauge v3 ===");

  pinMode(TFT_BL_PIN, OUTPUT);
  digitalWrite(TFT_BL_PIN, HIGH);

  pinMode(BOOT_BTN_PIN, INPUT_PULLUP);
  pinMode(RGB_R_PIN, OUTPUT);
  pinMode(RGB_G_PIN, OUTPUT);
  pinMode(RGB_B_PIN, OUTPUT);
  setRgbLed(false, false, false);

  prefs.begin("cyd_ophev", false);
  gRotation     = prefs.getUChar("rot", 1);
  gInvertColor  = prefs.getBool("inv", false);
  gDemoMode     = prefs.getBool("demo", true);
  gLastMainPage = prefs.getUChar("page", VIEW_DRIVE);
  if (gLastMainPage > VIEW_PHEV) gLastMainPage = VIEW_DRIVE;
  gView = gLastMainPage;

  tft.init();
  applyDisplayConfig();

  bigSprite.setColorDepth(16);
  bigSprite.createSprite(142, 46);
  smallSprite.setColorDepth(16);
  smallSprite.createSprite(135, 24);

  touchSPI.begin(XPT2046_CLK, XPT2046_MISO, XPT2046_MOSI, XPT2046_CS);
  ts.begin(touchSPI);
  ts.setRotation(gRotation);

  tft.fillScreen(COL_BG);
  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(COL_RED, COL_BG);
  tft.drawString("MITSUBISHI", 160, 74, 4);
  tft.setTextColor(COL_CYAN, COL_BG);
  tft.drawString("OUTLANDER PHEV", 160, 108, 4);
  tft.setTextColor(COL_TEXT_DIM, COL_BG);
  tft.drawString("Thailand 2.4L GG3W (v3 Range+Batt)", 160, 140, 2);
  tft.setTextColor(COL_GREEN, COL_BG);
  tft.drawString("Tap screen: DRIVE <-> EV RANGE", 160, 170, 2);
  delay(1400);

  drawStaticDashboard();

  xTaskCreatePinnedToCore(obdTask, "obdTask", 8192, nullptr, 1, nullptr, 0);
}

void loop() {
  handleTouch();
  handleBootButton();

  static uint32_t lastFrameMs = 0;
  static uint32_t lastDiagMs = 0;

  if (gView == VIEW_DIAG) {
    if (millis() - lastDiagMs >= 1000) {
      lastDiagMs = millis();
      drawDiagScreen(readObdSnapshot());
    }
  } else if (gView == VIEW_DRIVE || gView == VIEW_PHEV) {
    if (millis() - lastFrameMs >= 80) {
      lastFrameMs = millis();
      ObdData snap = gDemoMode ? generateDemoData() : readObdSnapshot();
      updateDashboard(snap);
    }
  }
  delay(10);
}
