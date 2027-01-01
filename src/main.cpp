#include <Arduino.h>
#include <SPI.h>
#include <TFT_eSPI.h>
#include <XPT2046_Touchscreen.h>
#ifdef USE_BLE_OBD
#include <NimBLEDevice.h>
#else
#include <BluetoothSerial.h>
#endif
#include <Preferences.h>
#include <math.h>
#include "app_config.h"
#include "ota_manager.h"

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
// ============================================================================
#define OUTLANDER_TH_NOMINAL_AH    46.0f
#define OUTLANDER_TH_SOC_FLOOR     26.0f
#define OUTLANDER_TH_KM_PER_KWH    5.2f
#define OUTLANDER_TH_FUEL_TANK_L   45.0f
#define OUTLANDER_TH_KM_PER_LITER  13.5f
#define OUTLANDER_TH_MAX_RPM       6000
#define OUTLANDER_TH_PARALLEL_KMH  65
#define OUTLANDER_CELL_COUNT       80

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
#define COL_SUB_CARD    0x1926

// ============================================================================
// Shared OBD-II + Mitsubishi PHEV Telemetry State (5 Pages)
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
  VIEW_DRIVE    = 0,  // Page 1: Circular Speedometer, EV Range, ICE RPM, HV Temp, Mot Temp, Fuel
  VIEW_BATT     = 1,  // Page 2: EV Batt %, EV Range, HV Pack V, SOH/Ah, HV Temp, Bat Fan
  VIEW_DETAIL   = 2,  // Page 3: Cell Max/Min/Avg, Resistance, Max Power IN/OUT kW, AC Charge Count
  VIEW_CELLS    = 3,  // Page 4: 80-Cell Voltage Bar Chart (C01-40 / C41-80)
  VIEW_CHASSIS  = 4,  // Page 5: Gear/Regen B0-B5, S-AWC, 2D G-Force, 4W Speed, Steering, Brake, ODO/SVC
  VIEW_SETTINGS = 5,
  VIEW_DIAG     = 6
};

struct ObdData {
  // --- Engine & Standard OBD-II (7DF -> 7E8) ---
  int   speedKmh      = 0;
  int   rpm           = 0;
  int   fuelPct       = 0;      // PID 012F or 6A0 21A3
  float battery12V    = 0.0f;   // ATRV (kept for DIAG)
  bool  hasSpeed      = false;
  bool  hasRpm        = false;
  bool  hasFuel       = false;

  // --- HV Battery BMU (0x761 -> 0x762, PID 2101) ---
  float hvSocReal     = 0.0f;
  float hvSocDisp     = 0.0f;
  float hvPackV       = 0.0f;
  float hvCapAh       = 0.0f;
  float hvRemAh       = 0.0f;
  float hvSohPct      = 0.0f;
  float hvUsableKwh   = 0.0f;
  int   evRangeKm     = 0;
  int   totalRangeKm  = 0;
  int   hvTempMaxC    = 0;
  int   hvTempMinC    = 0;
  int   batFanPct     = 0;
  float cellMaxV      = 0.0f;
  float cellMinV      = 0.0f;
  float cellAvgV      = 0.0f;
  uint8_t cellMaxId   = 1;
  uint8_t cellMinId   = 1;
  int   cellDiffMv    = 0;
  float resMaxMohm    = 0.0f;
  float resMinMohm    = 0.0f;
  float maxInKw       = 0.0f;
  float maxOutKw      = 0.0f;
  bool  hasBmu        = false;
  bool  hasHvTemp     = false;  // Verified HV module temps from BMU 0x761 PID 2103
  bool  hasStdSoc     = false;  // Fallback SOC via Standard OBD-II PID 015B (for ELM327 v2.1)

  // --- 80 Individual Cell Voltages (0x761 -> 0x762, PID 2102) ---
  uint16_t cellMv[OUTLANDER_CELL_COUNT] = {0};
  bool  hasCells      = false;

  // --- On-Board Charger OBC (0x765 -> 0x766, PID 2101) ---
  uint16_t chgCount100V = 0;
  uint16_t chgCount200V = 0;
  bool  hasObc          = false;

  // --- Front & Rear Motor/Inverter Coolant Temp (0x755 / 0x753, PID 2101) ---
  int   fMotTempC     = 0;
  int   rMotTempC     = 0;
  bool  hasMotorTemp  = false;

  // --- Gear / Regen / Brake Pressure (0x7E2 -> 0x7EA) ---
  char  gearChar      = '-';    // 'P', 'R', 'N', 'D', 'B'
  uint8_t regenB      = 0;      // 0..5
  int   brakeBar      = 0;      // 0..100+ bar
  bool  hasGear       = false;
  bool  hasBrakeP     = false;

  // --- S-AWC & Chassis (0x7B6 -> 0x7B7) & Cluster (0x6A0 -> 0x514) ---
  uint8_t awcMode     = 0;      // 0=NORMAL, 1=SNOW, 2=LOCK, 3=SPORT
  float steerDeg      = 0.0f;
  float latG          = 0.0f;
  float longG         = 0.0f;
  int   wFL           = 0;
  int   wFR           = 0;
  int   wRL           = 0;
  int   wRR           = 0;
  bool  brakeSwitch   = false;
  bool  pkbSwitch     = false;
  uint32_t odoKm      = 0;
  uint32_t svcKm      = 0;
  uint8_t  svcMonths  = 0;
  bool  hasChassis    = false;
  bool  hasWheelSpd   = false;
  bool  hasOdo        = false;

  // --- Diagnostics ---
  char  diagBtName[24]  = "-";
  char  diagElmVer[32]  = "-";
  char  diagProto[32]   = "-";
  char  diagAtrv[20]    = "-";
  char  diagStd[32]     = "-";
  char  diag5B[24]      = "-";
  char  diagBmu[40]     = "-";
  int   diagBmuBytes    = 0;
  int   diagCellCount   = 0;
  char  diagAwc[32]     = "-";

  BtState btState       = BT_IDLE;
  char    btStatus[28]  = "STARTING...";
  uint32_t lastUpdateMs = 0;
};

// ============================================================================
// Global Objects & State
// ============================================================================
TFT_eSPI tft = TFT_eSPI();
TFT_eSprite bigSprite   = TFT_eSprite(&tft);
TFT_eSprite smallSprite = TFT_eSprite(&tft);
TFT_eSprite radarSprite = TFT_eSprite(&tft);

SPIClass touchSPI(VSPI);
XPT2046_Touchscreen ts(XPT2046_CS, XPT2046_IRQ);

#ifdef USE_BLE_OBD
NimBLEClient*               gBleClient    = nullptr;
NimBLERemoteCharacteristic* gChrWrite     = nullptr;
NimBLERemoteCharacteristic* gChrNotify    = nullptr;
String                      gBleRxBuf;
SemaphoreHandle_t           gBleRxMux     = nullptr;
volatile bool               gBlePrompt    = false;
volatile uint32_t           gBleRxBytes   = 0;
bool                        gBleWriteResp = true;
char                        gBleSvcTag[12]= "-";
#else
BluetoothSerial SerialBT;
#endif
Preferences prefs;
AppConfig gCfg;

portMUX_TYPE dataMux = portMUX_INITIALIZER_UNLOCKED;
ObdData gObd;

volatile bool    gDemoMode       = true;
volatile bool    gForceReconnect = false;
volatile uint8_t gView           = VIEW_DRIVE;
uint8_t          gLastMainPage   = VIEW_DRIVE;
uint8_t          gRotation       = 1;
bool             gInvertColor    = false;
bool             gUseManualFc    = true;
uint8_t          gCustomEcuMode  = 0;     // 0=Full(ATSH+ATCRA+FC), 1=AutoFC(ATSH+ATCRA), 2=Light(ATSH only)
const char*      gElmEol         = "\r";
bool             gElmSawPrompt   = false;
bool             gConnectedSaved = false;
uint8_t          gBadInitCount   = 0;

// Cached UI redraw signatures
int     prevTopBarVal = -99999;
int     prevHeroL     = -99999;
int     prevHeroR     = -99999;
int     prevCard1     = -99999;
int     prevCard2     = -99999;
int     prevCard3     = -99999;
int     prevCard4     = -99999;
int     prevCard5     = -99999;
int     prevCard6     = -99999;
int     prevHeaderSig = -99999;
String  prevStatusTxt = "";
uint32_t prevCellsDrawMs = 0;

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

void setDiagBtName(const char* name) {
  portENTER_CRITICAL(&dataMux);
  strncpy(gObd.diagBtName, name, sizeof(gObd.diagBtName) - 1);
  gObd.diagBtName[sizeof(gObd.diagBtName) - 1] = '\0';
  portEXIT_CRITICAL(&dataMux);
}

String stripEchoPrefix(const String& raw, const char* sentCmd) {
  String s = raw;
  s.trim();
  if (sentCmd && sentCmd[0] != '\0') {
    String cmdUp = String(sentCmd);
    cmdUp.trim();
    cmdUp.toUpperCase();
    String sUp = s;
    sUp.toUpperCase();
    if (sUp.startsWith(cmdUp)) {
      int cut = cmdUp.length();
      if (cut == (int)s.length() || s[cut] == '\r' || s[cut] == '\n' || s[cut] == ' ') {
        s = s.substring(cut);
        s.trim();
      }
    }
  }
  return s;
}

void saveDiagField(char* dst, size_t dstSize, const String& raw, const char* sentCmd = nullptr) {
  String src = sentCmd ? stripEchoPrefix(raw, sentCmd) : raw;
  String clean;
  clean.reserve(dstSize);
  for (size_t i = 0; i < src.length() && clean.length() < dstSize - 1; i++) {
    char c = src[i];
    if (c == '\r' || c == '\n') {
      if (clean.length() > 0 && clean[clean.length() - 1] != ' ') clean += ' ';
    } else if (c >= 32 && c <= 126) {
      clean += c;
    }
  }
  clean.trim();
  if (clean.length() == 0) {
    String rawTrim = raw;
    rawTrim.trim();
    if (sentCmd && rawTrim.length() > 0) {
      clean = String(sentCmd) + " (echo)";
    } else {
      clean = "(empty)";
    }
  }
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

void computeRangesLocked() {
  float capAh = (gObd.hvCapAh > 5.0f && gObd.hvCapAh <= 80.0f) ? gObd.hvCapAh : gCfg.nominalAh;
  float floorPct = constrain(gCfg.socFloor, 10.0f, 45.0f);

  // 80-cell NMC pack averages ~310V under normal EV discharge (3.875V/cell)
  if (gObd.hvCapAh > 5.0f && gObd.hvRemAh > 0.1f) {
    float reserveAh = capAh * (floorPct / 100.0f);
    float usableAh  = max(0.0f, gObd.hvRemAh - reserveAh);
    gObd.hvUsableKwh = (usableAh * 310.0f) / 1000.0f;
  } else {
    float packNominalKwh = (capAh * 310.0f) / 1000.0f;
    float usableFrac = constrain((gObd.hvSocDisp - floorPct) / (100.0f - floorPct), 0.0f, 1.0f);
    float usableMaxKwh = packNominalKwh * ((100.0f - floorPct) / 100.0f);
    gObd.hvUsableKwh = usableFrac * usableMaxKwh;
  }
  gObd.evRangeKm = (int)roundf(gObd.hvUsableKwh * gCfg.kmPerKwh);

  int fuelRangeKm = 0;
  if (gObd.hasFuel) {
    float liters = (constrain(gObd.fuelPct, 0, 100) / 100.0f) * gCfg.fuelTankL;
    fuelRangeKm = (int)roundf(liters * gCfg.kmPerLiter);
  }
  gObd.totalRangeKm = gObd.evRangeKm + fuelRangeKm;
}

const char* awcModeName(uint8_t mode) {
  switch (mode) {
    case 0: return "NORMAL";
    case 1: return "SNOW";
    case 2: return "LOCK";
    case 3: return "SPORT";
    default: return "4WD";
  }
}

uint16_t awcModeColor(uint8_t mode) {
  switch (mode) {
    case 1: return COL_BLUE;
    case 2: return COL_AMBER;
    case 3: return COL_RED;
    default: return COL_PURPLE;
  }
}

// ============================================================================
// ELM327 Low-Level Transport (BLE 4.0 NimBLE for Vgate iCar Pro OR BT Classic)
// ============================================================================
#ifdef USE_BLE_OBD
void bleNotifyCallback(NimBLERemoteCharacteristic* chr, uint8_t* data, size_t len, bool isNotify) {
  (void)chr; (void)isNotify;
  if (!data || len == 0) return;
  gBleRxBytes += len;
  if (gBleRxMux && xSemaphoreTake(gBleRxMux, pdMS_TO_TICKS(50)) == pdTRUE) {
    for (size_t i = 0; i < len; i++) {
      char c = (char)data[i];
      if (c == '>') {
        gBlePrompt = true;
      } else if (c != '\0') {
        gBleRxBuf += c;
      }
    }
    xSemaphoreGive(gBleRxMux);
  }
}

bool obdTransportBegin() {
  if (!gBleRxMux) gBleRxMux = xSemaphoreCreateMutex();
  NimBLEDevice::init("CYD-OUTLANDER");
  NimBLEDevice::setMTU(185);
  NimBLEDevice::setPower(ESP_PWR_LVL_P9);
  return (gBleRxMux != nullptr);
}

bool obdTransportConnected() {
  return gBleClient && gBleClient->isConnected() && gChrWrite != nullptr;
}

void obdTransportDisconnect() {
  if (gBleClient && gBleClient->isConnected()) {
    gBleClient->disconnect();
  }
  gChrWrite = nullptr;
  gChrNotify = nullptr;
}

void obdTransportDrain() {
  if (gBleRxMux && xSemaphoreTake(gBleRxMux, pdMS_TO_TICKS(50)) == pdTRUE) {
    gBleRxBuf = "";
    gBlePrompt = false;
    xSemaphoreGive(gBleRxMux);
  }
}

bool obdTransportWriteRaw(const uint8_t* data, size_t len) {
  if (!obdTransportConnected() || !data || len == 0) return false;
  if (gChrWrite->writeValue(data, len, gBleWriteResp)) return true;
  if (gChrWrite->writeValue(data, len, !gBleWriteResp)) {
    gBleWriteResp = !gBleWriteResp;
    return true;
  }
  return false;
}

String sendElmCommand(const char* cmd, uint32_t timeoutMs = 1000, bool* outGotPrompt = nullptr) {
  if (outGotPrompt) *outGotPrompt = false;
  if (!obdTransportConnected()) return "";

  obdTransportDrain();

  char txBuf[48];
  int txLen = snprintf(txBuf, sizeof(txBuf), "%s%s", cmd, gElmEol);
  if (txLen <= 0) return "";
  if (txLen >= (int)sizeof(txBuf)) txLen = (int)sizeof(txBuf) - 1;
  if (!obdTransportWriteRaw((const uint8_t*)txBuf, (size_t)txLen)) return "";

  uint32_t start = millis();
  while (!gBlePrompt && (millis() - start < timeoutMs)) {
    if (!obdTransportConnected()) return "";
    vTaskDelay(pdMS_TO_TICKS(5));
  }

  String resp;
  if (gBleRxMux && xSemaphoreTake(gBleRxMux, pdMS_TO_TICKS(100)) == pdTRUE) {
    resp = gBleRxBuf;
    if (gBlePrompt) {
      gElmSawPrompt = true;
      if (outGotPrompt) *outGotPrompt = true;
    }
    xSemaphoreGive(gBleRxMux);
  }
  return resp;
}
#else
bool obdTransportBegin() {
  return SerialBT.begin("CYD-OUTLANDER", true);
}

bool obdTransportConnected() {
  return SerialBT.connected();
}

void obdTransportDisconnect() {
  if (SerialBT.connected()) SerialBT.disconnect();
}

void obdTransportDrain() {
  while (SerialBT.available()) SerialBT.read();
}

bool obdTransportWriteRaw(const uint8_t* data, size_t len) {
  if (!SerialBT.connected() || !data || len == 0) return false;
  return SerialBT.write(data, len) == len;
}

String sendElmCommand(const char* cmd, uint32_t timeoutMs = 1000, bool* outGotPrompt = nullptr) {
  if (outGotPrompt) *outGotPrompt = false;
  obdTransportDrain();
  char txBuf[48];
  int txLen = snprintf(txBuf, sizeof(txBuf), "%s%s", cmd, gElmEol);
  if (txLen > 0) {
    if (txLen >= (int)sizeof(txBuf)) txLen = (int)sizeof(txBuf) - 1;
    SerialBT.write((const uint8_t*)txBuf, (size_t)txLen);
  }

  String resp;
  resp.reserve(timeoutMs > 1600 ? 640 : 280);
  uint32_t start = millis();

  while (millis() - start < timeoutMs) {
    if (!SerialBT.connected()) return "";
    while (SerialBT.available()) {
      char c = (char)SerialBT.read();
      if (c == '>') {
        gElmSawPrompt = true;
        if (outGotPrompt) *outGotPrompt = true;
        return resp;
      }
      if (c != '\0') resp += c;
    }
    vTaskDelay(pdMS_TO_TICKS(5));
  }
  return resp;
}
#endif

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
    if (hexLine.length() == 0 || hexLine.length() == 3) continue;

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
      while (i < len && (isdigit((unsigned char)raw[i]) || raw[i] == '.')) num += raw[i++];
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
// Mitsubishi Outlander PHEV ECU Polling Helpers
// ============================================================================
void selectStandardObdHeader() {
  if (gCustomEcuMode < 2) {
    sendElmCommand("ATCRA", 500);
    sendElmCommand("ATFCSM0", 500);
  }
  sendElmCommand("ATSH7DF", 500);
}

void selectCustomEcu(const char* txHdr, const char* rxHdr, bool useFc) {
  char cmd[20];
  snprintf(cmd, sizeof(cmd), "ATSH%s", txHdr);
  sendElmCommand(cmd, 500);

  // Mode 2 (Light): ATSH only — avoids ATCRA/ATFC* that break some ELM327 v2.1 clones
  if (gCustomEcuMode == 2) return;

  snprintf(cmd, sizeof(cmd), "ATCRA%s", rxHdr);
  String rc = sendElmCommand(cmd, 500);
  if (rc.indexOf('?') >= 0 && gCfg.fcMode == 0) {
    gCustomEcuMode = 2;
    gUseManualFc = false;
    return;
  }

  if (useFc && gUseManualFc && gCustomEcuMode == 0) {
    snprintf(cmd, sizeof(cmd), "ATFCSH%s", txHdr);
    String r1 = sendElmCommand(cmd, 500);
    String r2 = sendElmCommand("ATFCSD300000", 500);
    String r3 = sendElmCommand("ATFCSM1", 500);
    if (r1.indexOf('?') >= 0 || r2.indexOf('?') >= 0 || r3.indexOf('?') >= 0) {
      gUseManualFc = false;
      gCustomEcuMode = 1;
      sendElmCommand("ATFCSM0", 500);
    }
  } else {
    sendElmCommand("ATFCSM0", 500);
  }
}

// Standard OBD-II Mode 01 PID 5B (Hybrid Battery Pack Remaining Charge)
// Works over 7DF -> 7E8 even on cheap ELM327 v2.1 clones that block ATSH761!
bool pollStandardSoc015B() {
  uint8_t b[2];
  String r = sendElmCommand("015B", 700);
  saveDiagField(gObd.diag5B, sizeof(gObd.diag5B), r, "015B");
  if (extractIsoTpPayload(r, "415B", b, 1) >= 1) {
    float soc5b = constrain((b[0] * 100.0f) / 255.0f, 0.0f, 100.0f);
    portENTER_CRITICAL(&dataMux);
    gObd.hasStdSoc = true;
    if (!gObd.hasBmu) {
      gObd.hvSocDisp = soc5b;
      gObd.hvSocReal = soc5b;
      computeRangesLocked();
    }
    gObd.lastUpdateMs = millis();
    portEXIT_CRITICAL(&dataMux);
    return true;
  }
  return false;
}

bool pollOutlanderBmu2101() {
  uint8_t d[64];
  selectCustomEcu("761", "762", true);
  String r = sendElmCommand("2101", 1500);
  int n = extractIsoTpPayload(r, "6101", d, sizeof(d));

  // Stage 2: fallback from Manual FC (M0) -> Auto FC (M1)
  if (n < 14 && gCustomEcuMode == 0 && gCfg.fcMode == 0) {
    sendElmCommand("ATFCSM0", 500);
    String r2 = sendElmCommand("2101", 1500);
    int n2 = extractIsoTpPayload(r2, "6101", d, sizeof(d));
    if (n2 > n) {
      r = r2;
      n = n2;
      if (n2 >= 2) {
        gUseManualFc = false;
        gCustomEcuMode = 1;
      }
    }
  }

  // Stage 3: fallback to Light Mode (M2: ATSH761 ONLY, clearing ATCRA filter)
  // Fixes ELM327 v2.1 clones whose ATCRA762 blocks incoming 762 frames
  if (n < 14 && gCustomEcuMode < 2 && gCfg.fcMode == 0) {
    sendElmCommand("ATCRA", 500);
    sendElmCommand("ATFCSM0", 500);
    sendElmCommand("ATSH761", 500);
    String r3 = sendElmCommand("2101", 1500);
    int n3 = extractIsoTpPayload(r3, "6101", d, sizeof(d));
    if (n3 > n) {
      r = r3;
      n = n3;
      if (n3 >= 2) {
        gUseManualFc = false;
        gCustomEcuMode = 2;
      }
    }
  }

  saveDiagField(gObd.diagBmu, sizeof(gObd.diagBmu), r, "2101");
  portENTER_CRITICAL(&dataMux);
  gObd.diagBmuBytes = n;
  portEXIT_CRITICAL(&dataMux);

  selectStandardObdHeader();
  if (n < 2 || (d[0] == 0xFF && d[1] == 0xFF)) return false;

  float socReal = constrain(d[0] * 0.5f - 5.0f, 0.0f, 100.0f);
  float socDisp = constrain(d[1] * 0.5f - 5.0f, 0.0f, 100.0f);

  // Even a 4-byte 1st-frame reply (when FC fails on a clone) already contains Real/Disp SOC!
  if (n < 14) {
    portENTER_CRITICAL(&dataMux);
    gObd.hvSocReal  = socReal;
    gObd.hvSocDisp  = socDisp;
    gObd.hasStdSoc  = true;
    computeRangesLocked();
    gObd.lastUpdateMs = millis();
    portEXIT_CRITICAL(&dataMux);
    return true;
  }

  float cMaxV   = ((uint16_t)d[2] << 8 | d[3]) / 1000.0f;
  uint8_t cMaxId = (d[4] == 0) ? 1 : constrain(d[4], (uint8_t)1, (uint8_t)80);
  float cMinV   = ((uint16_t)d[5] << 8 | d[6]) / 1000.0f;
  uint8_t cMinId = (d[7] == 0) ? 1 : constrain(d[7], (uint8_t)1, (uint8_t)80);
  float packV   = ((uint16_t)d[8] << 8 | d[9]) / 10.0f;

  if (packV < 180.0f || packV > 420.0f) {
    if (cMaxV >= 2.5f && cMaxV <= 4.5f && cMinV >= 2.5f && cMinV <= 4.5f) {
      packV = ((cMaxV + cMinV) * 0.5f) * OUTLANDER_CELL_COUNT;
    } else {
      packV = 0.0f;
    }
  }

  float resMax = (n >= 27) ? (d[25] / 10.0f) : 0.0f;
  float resMin = (n >= 27) ? (d[26] / 10.0f) : 0.0f;
  float capAh  = (n >= 29) ? (((uint16_t)d[27] << 8 | d[28]) / 10.0f) : 0.0f;
  float remAh  = (n >= 31) ? (((uint16_t)d[29] << 8 | d[30]) / 10.0f) : 0.0f;
  float maxIn  = (n >= 33) ? (d[31] / 4.0f) : 0.0f;
  float maxOut = (n >= 33) ? (d[32] / 4.0f) : 0.0f;

  int diffMv = (n >= 35) ? (int)((uint16_t)d[33] << 8 | d[34]) : 0;
  if ((diffMv <= 0 || diffMv > 2000) && cMaxV > 2.0f && cMinV > 2.0f && cMaxV >= cMinV) {
    diffMv = (int)roundf((cMaxV - cMinV) * 1000.0f);
  }
  int fanPct = (n >= 40) ? constrain((int)d[39], 0, 100) : 0;
  float cAvgV = (n >= 50) ? (((uint16_t)d[48] << 8 | d[49]) / 1000.0f) : ((cMaxV + cMinV) * 0.5f);
  if (cAvgV < 2.0f || cAvgV > 4.6f) cAvgV = (cMaxV + cMinV) * 0.5f;

  float sohPct = (capAh > 5.0f && capAh <= 80.0f)
                   ? constrain((capAh / gCfg.nominalAh) * 100.0f, 0.0f, 110.0f)
                   : 0.0f;

  portENTER_CRITICAL(&dataMux);
  gObd.hvSocReal  = socReal;
  gObd.hvSocDisp  = socDisp;
  gObd.cellMaxV   = cMaxV;
  gObd.cellMinV   = cMinV;
  gObd.cellAvgV   = cAvgV;
  gObd.cellMaxId  = cMaxId;
  gObd.cellMinId  = cMinId;
  gObd.hvPackV    = packV;
  if (n >= 27) {
    gObd.resMaxMohm = resMax;
    gObd.resMinMohm = resMin;
  }
  if (capAh > 5.0f) {
    gObd.hvCapAh  = capAh;
    gObd.hvRemAh  = remAh;
    gObd.hvSohPct = sohPct;
  }
  if (n >= 33) {
    gObd.maxInKw  = maxIn;
    gObd.maxOutKw = maxOut;
  }
  gObd.cellDiffMv = constrain(diffMv, 0, 999);
  gObd.batFanPct  = fanPct;
  gObd.hasBmu     = true;
  computeRangesLocked();
  gObd.lastUpdateMs = millis();
  portEXIT_CRITICAL(&dataMux);
  return true;
}

// Verified Mitsubishi BMU 0x761 -> 0x762 PID 2103: Battery Module Temperature Sensors (byte - 50 C)
bool pollOutlanderBmuTemps2103() {
  uint8_t d[80];
  selectCustomEcu("761", "762", true);
  String r = sendElmCommand("2103", 1600);
  int n = extractIsoTpPayload(r, "6103", d, sizeof(d));
  selectStandardObdHeader();

  if (n < 6) return false;

  int maxT = -999;
  int minT =  999;
  int valid = 0;
  for (int i = 0; i < n; i++) {
    uint8_t raw = d[i];
    if (raw == 0x00 || raw == 0xFE || raw == 0xFF) continue;
    int t = (int)raw - 50;
    if (t < -25 || t > 85) continue;
    if (t > maxT) maxT = t;
    if (t < minT) minT = t;
    valid++;
  }
  if (valid < 4) return false;

  portENTER_CRITICAL(&dataMux);
  gObd.hvTempMaxC = maxT;
  gObd.hvTempMinC = minT;
  gObd.hasHvTemp  = true;
  gObd.lastUpdateMs = millis();
  portEXIT_CRITICAL(&dataMux);
  return true;
}

bool pollOutlanderCells2102() {
  uint8_t d[176];
  selectCustomEcu("761", "762", true);
  String r = sendElmCommand("2102", 2400);
  int n = extractIsoTpPayload(r, "6102", d, sizeof(d));
  selectStandardObdHeader();

  int numCells = min(n / 2, OUTLANDER_CELL_COUNT);
  portENTER_CRITICAL(&dataMux);
  gObd.diagCellCount = numCells;
  portEXIT_CRITICAL(&dataMux);

  if (numCells < 40) return false;

  uint16_t tmp[OUTLANDER_CELL_COUNT] = {0};
  uint16_t mx = 0, mn = 65000;
  uint8_t mxId = 1, mnId = 1;
  uint32_t sum = 0;
  int valid = 0;

  for (int i = 0; i < numCells; i++) {
    uint16_t mv = ((uint16_t)d[i * 2] << 8) | d[i * 2 + 1];
    tmp[i] = mv;
    if (mv >= 2000 && mv <= 4600) {
      valid++;
      sum += mv;
      if (mv > mx) { mx = mv; mxId = i + 1; }
      if (mv < mn) { mn = mv; mnId = i + 1; }
    }
  }
  if (valid < 40) return false;

  portENTER_CRITICAL(&dataMux);
  memcpy(gObd.cellMv, tmp, sizeof(tmp));
  gObd.hasCells   = true;
  gObd.cellMaxV   = mx / 1000.0f;
  gObd.cellMinV   = mn / 1000.0f;
  gObd.cellAvgV   = (sum / (float)valid) / 1000.0f;
  gObd.cellMaxId  = mxId;
  gObd.cellMinId  = mnId;
  gObd.cellDiffMv = (mx >= mn) ? (mx - mn) : 0;
  portEXIT_CRITICAL(&dataMux);
  return true;
}

bool pollOutlanderObc() {
  uint8_t d[16];
  selectCustomEcu("765", "766", true);
  String r = sendElmCommand("2101", 900);
  int n = extractIsoTpPayload(r, "6101", d, sizeof(d));
  selectStandardObdHeader();

  if (n < 4) return false;
  uint16_t c100 = ((uint16_t)d[0] << 8) | d[1];
  uint16_t c200 = ((uint16_t)d[2] << 8) | d[3];

  portENTER_CRITICAL(&dataMux);
  gObd.chgCount100V = c100;
  gObd.chgCount200V = c200;
  gObd.hasObc       = true;
  portEXIT_CRITICAL(&dataMux);
  return true;
}

bool pollOutlanderMotorTemps() {
  uint8_t d[16];
  bool ok = false;
  int fTemp = 0, rTemp = 0;

  selectCustomEcu("755", "756", true);
  String rf = sendElmCommand("2101", 750);
  if (extractIsoTpPayload(rf, "6101", d, sizeof(d)) >= 5) {
    int t = (int)d[4] - 40;
    if (t >= -30 && t <= 150) { fTemp = t; ok = true; }
  }

  selectCustomEcu("753", "754", true);
  String rr = sendElmCommand("2101", 750);
  if (extractIsoTpPayload(rr, "6101", d, sizeof(d)) >= 5) {
    int t = (int)d[4] - 40;
    if (t >= -30 && t <= 150) { rTemp = t; ok = true; }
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

// Page 5: Section 4 — Gear/Regen (0x7E2), S-AWC/G-Force/Steering/4W Speed/PKB (0x7B6), ODO/SVC (0x6A0)
bool pollOutlanderChassis(bool includeSlowCluster) {
  uint8_t d[24];
  bool anyOk = false;

  // 1. EV-ECU (0x7E2 -> 0x7EA): Gear + Regen B0-B5 (2124) & Brake Pressure (2103)
  selectCustomEcu("7E2", "7EA", true);
  String r = sendElmCommand("2124", 750);
  if (extractIsoTpPayload(r, "6124", d, sizeof(d)) >= 4) {
    uint8_t sel = d[3];
    char gc = 'D';
    if (sel & 0x80)      gc = 'P';
    else if (sel & 0x40) gc = 'R';
    else if (sel & 0x20) gc = 'N';
    else if (sel & 0x10) gc = 'D';
    uint8_t regB = constrain((uint8_t)(sel & 0x0F), (uint8_t)0, (uint8_t)5);
    if (gc == 'D' && regB > 0) gc = 'B';

    portENTER_CRITICAL(&dataMux);
    gObd.gearChar = gc;
    gObd.regenB   = regB;
    gObd.hasGear  = true;
    portEXIT_CRITICAL(&dataMux);
    anyOk = true;
  }

  r = sendElmCommand("2103", 850);
  if (extractIsoTpPayload(r, "6103", d, sizeof(d)) >= 14) {
    portENTER_CRITICAL(&dataMux);
    gObd.brakeBar  = d[13];
    gObd.hasBrakeP = true;
    portEXIT_CRITICAL(&dataMux);
    anyOk = true;
  }

  // 2. S-AWC ECU (0x7B6 -> 0x7B7): 4WD Mode, Steering, 4W Speed, G-Force, Brake/PKB/ODO
  selectCustomEcu("7B6", "7B7", true);

  r = sendElmCommand("2101", 650);
  saveDiagField(gObd.diagAwc, sizeof(gObd.diagAwc), r);
  if (extractIsoTpPayload(r, "6101", d, sizeof(d)) >= 1) {
    portENTER_CRITICAL(&dataMux);
    gObd.awcMode    = d[0];
    gObd.hasChassis = true;
    portEXIT_CRITICAL(&dataMux);
    anyOk = true;
  }

  r = sendElmCommand("2104", 650);
  if (extractIsoTpPayload(r, "6104", d, sizeof(d)) >= 2) {
    float deg = (((uint16_t)d[0] << 8) | d[1]) * 0.5f - 2048.0f;
    if (deg >= -720.0f && deg <= 720.0f) {
      portENTER_CRITICAL(&dataMux);
      gObd.steerDeg   = deg;
      gObd.hasChassis = true;
      portEXIT_CRITICAL(&dataMux);
      anyOk = true;
    }
  }

  r = sendElmCommand("210A", 650);
  if (extractIsoTpPayload(r, "610A", d, sizeof(d)) >= 4) {
    float latG  = ((d[2] * 0.1f) - 12.8f) / 9.81f;
    float longG = ((d[3] * 0.1f) - 12.8f) / 9.81f;
    portENTER_CRITICAL(&dataMux);
    gObd.latG       = constrain(latG,  -1.5f, 1.5f);
    gObd.longG      = constrain(longG, -1.5f, 1.5f);
    gObd.hasChassis = true;
    portEXIT_CRITICAL(&dataMux);
    anyOk = true;
  }

  r = sendElmCommand("2107", 850);
  if (extractIsoTpPayload(r, "6107", d, sizeof(d)) >= 16) {
    int fl = (((uint16_t)d[8]  << 8) | d[9])  / 100;
    int fr = (((uint16_t)d[10] << 8) | d[11]) / 100;
    int rl = (((uint16_t)d[12] << 8) | d[13]) / 100;
    int rr = (((uint16_t)d[14] << 8) | d[15]) / 100;
    portENTER_CRITICAL(&dataMux);
    gObd.wFL = fl; gObd.wFR = fr; gObd.wRL = rl; gObd.wRR = rr;
    gObd.hasWheelSpd = true;
    portEXIT_CRITICAL(&dataMux);
    anyOk = true;
  }

  r = sendElmCommand("210D", 800);
  if (extractIsoTpPayload(r, "610D", d, sizeof(d)) >= 8) {
    bool brk = (d[0] & 0x01) != 0;
    bool pkb = (d[1] & 0x01) != 0;
    uint32_t odo = (((uint32_t)d[5] << 16) | ((uint32_t)d[6] << 8) | d[7]) / 10;
    portENTER_CRITICAL(&dataMux);
    gObd.brakeSwitch = brk;
    gObd.pkbSwitch   = pkb;
    if (odo > 0 && odo < 999999) {
      gObd.odoKm  = odo;
      gObd.hasOdo = true;
    }
    portEXIT_CRITICAL(&dataMux);
    anyOk = true;
  }

  // 3. Instrument Cluster (0x6A0 -> 0x514): Odometer & Service Reminder (periodic)
  if (includeSlowCluster) {
    selectCustomEcu("6A0", "514", true);
    r = sendElmCommand("21AD", 650);
    if (extractIsoTpPayload(r, "61AD", d, sizeof(d)) >= 3) {
      uint32_t odo = ((uint32_t)d[0] << 16) | ((uint32_t)d[1] << 8) | d[2];
      if (odo > 0 && odo < 999999) {
        portENTER_CRITICAL(&dataMux);
        gObd.odoKm  = odo;
        gObd.hasOdo = true;
        portEXIT_CRITICAL(&dataMux);
      }
    }
    r = sendElmCommand("21BC", 650);
    if (extractIsoTpPayload(r, "61BC", d, sizeof(d)) >= 5) {
      portENTER_CRITICAL(&dataMux);
      gObd.svcKm     = (uint32_t)d[0] * 100;
      gObd.svcMonths = d[4];
      portEXIT_CRITICAL(&dataMux);
    }
    if (!gObd.hasFuel) {
      r = sendElmCommand("21A3", 650);
      if (extractIsoTpPayload(r, "61A3", d, sizeof(d)) >= 3) {
        int fl = constrain((int)d[2] - 16, 0, 100);
        portENTER_CRITICAL(&dataMux);
        gObd.fuelPct = fl;
        gObd.hasFuel = true;
        computeRangesLocked();
        portEXIT_CRITICAL(&dataMux);
      }
    }
  }

  selectStandardObdHeader();
  return anyOk;
}

bool hasRealElmReply(const String& raw, const char* sentCmd) {
  String s = stripEchoPrefix(raw, sentCmd);
  s.toUpperCase();
  return s.indexOf("ELM") >= 0 || s.indexOf("OBD") >= 0 ||
         s.indexOf("STN") >= 0 || s.indexOf("VGATE") >= 0 ||
         s.indexOf("VLINK") >= 0 || s.indexOf("OK") >= 0 ||
         s.indexOf("?") >= 0 || s.length() >= 3;
}

bool initElm327Outlander() {
  setBtStatus(BT_INIT_ELM, "INIT ELM327...");
  gUseManualFc = (gCfg.fcMode != 2);
  gCustomEcuMode = (gCfg.fcMode == 2) ? 1 : 0;
  gElmEol = "\r";
  gElmSawPrompt = false;

  // Give link time to settle and wake up ELM327 / Vgate
  vTaskDelay(pdMS_TO_TICKS(250));
  obdTransportDrain();
  obdTransportWriteRaw((const uint8_t*)"\r\n", 2);
  vTaskDelay(pdMS_TO_TICKS(150));
  obdTransportDrain();

  // Auto-detect EOL & BLE write response mode
  bool gotPrompt = false;
  String probeAti = sendElmCommand("ATI", 900, &gotPrompt);
#ifdef USE_BLE_OBD
  if (!gotPrompt && probeAti.length() == 0) {
    // Flip Write-With-Response vs Write-Without-Response and retry ATI with \r
    gBleWriteResp = !gBleWriteResp;
    probeAti = sendElmCommand("ATI", 1000, &gotPrompt);
  }
#endif
  if (!gotPrompt && !hasRealElmReply(probeAti, "ATI")) {
    gElmEol = "\r\n";
    obdTransportWriteRaw((const uint8_t*)"\r\n", 2);
    vTaskDelay(pdMS_TO_TICKS(250));
    obdTransportDrain();
    probeAti = sendElmCommand("ATI", 1100, &gotPrompt);
  }

  bool gotZ = false;
  String r = sendElmCommand("ATZ", 2500, &gotZ);
  vTaskDelay(pdMS_TO_TICKS(250));
  obdTransportDrain();
  if (!gotZ && !hasRealElmReply(r, "ATZ")) {
    r = sendElmCommand("ATZ", 2500, &gotZ);
    vTaskDelay(pdMS_TO_TICKS(200));
    obdTransportDrain();
  }

  sendElmCommand("ATE0", 600);
  String ver = sendElmCommand("ATI", 800);
  if (hasRealElmReply(ver, "ATI")) {
    saveDiagField(gObd.diagElmVer, sizeof(gObd.diagElmVer), ver, "ATI");
  } else if (hasRealElmReply(probeAti, "ATI")) {
    saveDiagField(gObd.diagElmVer, sizeof(gObd.diagElmVer), probeAti, "ATI");
  } else if (hasRealElmReply(r, "ATZ")) {
    saveDiagField(gObd.diagElmVer, sizeof(gObd.diagElmVer), r, "ATZ");
  } else {
    saveDiagField(gObd.diagElmVer, sizeof(gObd.diagElmVer), ver.length() ? ver : r, "ATI");
  }

  sendElmCommand("ATL0", 500);
  sendElmCommand("ATS0", 500);
  sendElmCommand("ATH0", 500);
  sendElmCommand("ATAL", 500);
  sendElmCommand("ATCAF1", 500);
  sendElmCommand("ATST64", 500);

  sendElmCommand("ATSP6", 700);
  selectStandardObdHeader();
  String probe = sendElmCommand("0100", 2500);
  if (probe.indexOf("41") < 0) {
    sendElmCommand("ATSP0", 700);
    probe = sendElmCommand("0100", 3500);
  }
  saveDiagField(gObd.diagStd, sizeof(gObd.diagStd), probe, "0100");
  vTaskDelay(pdMS_TO_TICKS(60));
  obdTransportDrain();

  String dp = sendElmCommand("ATDP", 1000);
  saveDiagField(gObd.diagProto, sizeof(gObd.diagProto), dp, "ATDP");
  vTaskDelay(pdMS_TO_TICKS(40));

  String rv = sendElmCommand("ATRV", 1000);
  saveDiagField(gObd.diagAtrv, sizeof(gObd.diagAtrv), rv, "ATRV");
  float v = 0;
  if (parseVoltageText(rv, v)) {
    portENTER_CRITICAL(&dataMux);
    gObd.battery12V = v;
    portEXIT_CRITICAL(&dataMux);
  }

  // Probe Standard OBD-II PID 015B (Hybrid SOC %) before switching headers
  pollStandardSoc015B();

  // Probe Mitsubishi BMU 0x761 -> 0x762 PID 2101 (auto-falls back M0 -> M1 -> M2)
  if (pollOutlanderBmu2101()) {
    pollOutlanderBmuTemps2103();
  }

  // If connected via auto-saved MAC and the device never responded like an ELM327,
  // clear the saved MAC after 2 failed inits so it automatically rescans.
  if (gElmSawPrompt || hasRealElmReply(ver, "ATI") || hasRealElmReply(probeAti, "ATI")) {
    gBadInitCount = 0;
  } else if (gConnectedSaved && gCfg.btTarget.length() == 0) {
    gBadInitCount++;
    if (gBadInitCount >= 2) {
      prefs.remove("bt_mac");
      prefs.remove("bt_name");
      prefs.remove("ble_mac");
      prefs.remove("ble_type");
      gBadInitCount = 0;
    }
  }

  return obdTransportConnected();
}

bool parseMacString(const String& s, uint8_t out[6]) {
  unsigned int b[6];
  if (sscanf(s.c_str(), "%2x:%2x:%2x:%2x:%2x:%2x",
             &b[0], &b[1], &b[2], &b[3], &b[4], &b[5]) == 6) {
    for (int i = 0; i < 6; i++) out[i] = (uint8_t)b[i];
    return true;
  }
  return false;
}

bool isLikelyElmName(const String& name) {
  String up = name;
  up.toUpperCase();
  return up.indexOf("OBD") >= 0 || up.indexOf("ELM") >= 0 ||
         up.indexOf("V-LINK") >= 0 || up.indexOf("VLINK") >= 0 ||
         up.indexOf("VGATE") >= 0 || up.indexOf("ICAR") >= 0 ||
         up.indexOf("VIECAR") >= 0 || up.indexOf("CARISTA") >= 0 ||
         up.indexOf("KONNWEI") >= 0 || up.indexOf("AUTEL") >= 0;
}

#ifdef USE_BLE_OBD
bool trySubscribeChr(NimBLERemoteCharacteristic* cN) {
  if (!cN) return false;
  // CRITICAL: BLE CCCD (0x2902) requires ATT Write Request (3rd param response=true)!
  // Vgate IOS-Vlink (0x18F0 / 0x2AF0) silently ignores Write-Without-Response on CCCD.
  if (cN->canNotify()) {
    if (cN->subscribe(true, bleNotifyCallback, true)) return true;
    if (cN->subscribe(true, bleNotifyCallback, false)) return true;
  }
  if (cN->canIndicate()) {
    if (cN->subscribe(false, bleNotifyCallback, true)) return true;
    if (cN->subscribe(false, bleNotifyCallback, false)) return true;
  }
  return false;
}

bool bindVgateBleCharacteristics(NimBLEClient* client) {
  gBleRxBytes = 0;
  strcpy(gBleSvcTag, "-");

  // 1. Known 16-bit Vgate iCar Pro BLE 4.0 / ELM327 BLE triplets
  struct Uuid16Triplet { uint16_t svc; uint16_t rxNotify; uint16_t txWrite; const char* tag; };
  const Uuid16Triplet table16[] = {
    {0x18F0, 0x2AF0, 0x2AF1, "18F0"}, // Vgate iCar Pro BLE 4.0 / 2S / vLinker (primary)
    {0xFFF0, 0xFFF1, 0xFFF2, "FFF0"}, // Generic ELM327 BLE / Vgate alt
    {0xFFE0, 0xFFE1, 0xFFE1, "FFE0"}  // HM-10 / Viecar / Vgate alt
  };
  for (const auto& t : table16) {
    NimBLERemoteService* svc = client->getService(NimBLEUUID(t.svc));
    if (!svc) continue;
    NimBLERemoteCharacteristic* cN = svc->getCharacteristic(NimBLEUUID(t.rxNotify));
    NimBLERemoteCharacteristic* cW = svc->getCharacteristic(NimBLEUUID(t.txWrite));
    if (cN && cW && trySubscribeChr(cN)) {
      gChrNotify    = cN;
      gChrWrite     = cW;
      gBleWriteResp = cW->canWrite(); // Prefer Write-With-Response (required by Vgate 2AF1)
      strncpy(gBleSvcTag, t.tag, sizeof(gBleSvcTag) - 1);
      return true;
    }
  }

  // 2. Known 128-bit Vgate & Nordic UART Services
  struct Uuid128Triplet { const char* svc; const char* rxNotify; const char* txWrite; const char* tag; };
  const Uuid128Triplet table128[] = {
    {"e7810a71-73ae-499d-8c15-faa9aef0c3f2",
     "bef8d6c9-9c21-4c9e-b632-bd58c1009f9f",
     "bef8d6c9-9c21-4c9e-b632-bd58c1009f9f",
     "E781"},
    {"6e400001-b5a3-f393-e0a9-e50e24dcca9e",
     "6e400003-b5a3-f393-e0a9-e50e24dcca9e",
     "6e400002-b5a3-f393-e0a9-e50e24dcca9e",
     "NUS"}
  };
  for (const auto& t : table128) {
    NimBLERemoteService* svc = client->getService(NimBLEUUID(t.svc));
    if (!svc) continue;
    NimBLERemoteCharacteristic* cN = svc->getCharacteristic(NimBLEUUID(t.rxNotify));
    NimBLERemoteCharacteristic* cW = svc->getCharacteristic(NimBLEUUID(t.txWrite));
    if (cN && cW && trySubscribeChr(cN)) {
      gChrNotify    = cN;
      gChrWrite     = cW;
      gBleWriteResp = cW->canWrite();
      strncpy(gBleSvcTag, t.tag, sizeof(gBleSvcTag) - 1);
      return true;
    }
  }

  // 3. Dynamic Generic GATT Fallback: find any custom service with Notify/Indicate + Write
  std::vector<NimBLERemoteService*>* svcs = client->getServices(true);
  if (svcs) {
    for (NimBLERemoteService* svc : *svcs) {
      if (!svc) continue;
      std::string su = svc->getUUID().toString();
      if (su == "0x1800" || su == "0x1801" || su == "0x180a") continue;
      std::vector<NimBLERemoteCharacteristic*>* chrs = svc->getCharacteristics(true);
      if (!chrs) continue;
      NimBLERemoteCharacteristic* foundN = nullptr;
      NimBLERemoteCharacteristic* foundW = nullptr;
      for (NimBLERemoteCharacteristic* c : *chrs) {
        if (!c) continue;
        if (!foundN && (c->canNotify() || c->canIndicate())) foundN = c;
        if (!foundW && (c->canWrite() || c->canWriteNoResponse())) foundW = c;
      }
      if (foundN && foundW && trySubscribeChr(foundN)) {
        gChrNotify    = foundN;
        gChrWrite     = foundW;
        gBleWriteResp = foundW->canWrite();
        snprintf(gBleSvcTag, sizeof(gBleSvcTag), "%.8s", su.c_str());
        return true;
      }
    }
  }
  return false;
}

bool isLikelyBleObd(const String& name, NimBLEAdvertisedDevice* dev) {
  if (gCfg.btTarget.length() > 0) {
    String tgt = gCfg.btTarget; tgt.toUpperCase();
    String nm = name; nm.toUpperCase();
    String addr = String(dev->getAddress().toString().c_str()); addr.toUpperCase();
    if (nm.indexOf(tgt) >= 0 || addr == tgt) return true;
  }
  if (dev->isAdvertisingService(NimBLEUUID((uint16_t)0x18F0)) ||
      dev->isAdvertisingService(NimBLEUUID((uint16_t)0xFFF0)) ||
      dev->isAdvertisingService(NimBLEUUID((uint16_t)0xFFE0)) ||
      dev->isAdvertisingService(NimBLEUUID("e7810a71-73ae-499d-8c15-faa9aef0c3f2"))) {
    return true;
  }
  return isLikelyElmName(name);
}

bool connectToElm327() {
  gConnectedSaved = false;
  if (!gBleClient) {
    gBleClient = NimBLEDevice::createClient();
    gBleClient->setConnectTimeout(6);
  }
  if (obdTransportConnected()) return true;

  // 1. Try previously saved BLE address first (instant reconnect!)
  String savedAddr = prefs.getString("ble_mac", "");
  uint8_t savedType = prefs.getUChar("ble_type", 0);
  if (savedAddr.length() >= 17 && gCfg.btTarget.length() == 0) {
    setBtStatus(BT_CONNECTING, "CONN SAVED BLE...");
    NimBLEAddress addr(savedAddr.c_str(), savedType);
    if (gBleClient->connect(addr)) {
      if (bindVgateBleCharacteristics(gBleClient)) {
        gConnectedSaved = true;
        String savedName = prefs.getString("bt_name", "Vgate BLE");
        String lbl = "BLE:" + savedName;
        setDiagBtName(lbl.c_str());
        return true;
      }
      gBleClient->disconnect();
    }
  }

  // 2. Active BLE 4.0 scan for Vgate iCar Pro (IOS-Vlink / 0x18F0 / 0xFFF0 / 0xFFE0)
  setBtStatus(BT_SCANNING, "SCAN BLE VGATE...");
  NimBLEScan* scan = NimBLEDevice::getScan();
  scan->setActiveScan(true);
  scan->setInterval(60);
  scan->setWindow(45);
  NimBLEScanResults results = scan->start(5, false);

  int count = results.getCount();
  for (int i = 0; i < count; i++) {
    if (gDemoMode) { scan->clearResults(); return false; }
    NimBLEAdvertisedDevice dev = results.getDevice(i);
    String name = dev.getName().c_str();
    if (!isLikelyBleObd(name, &dev)) continue;

    String dispName = name.length() ? name : String(dev.getAddress().toString().c_str());
    char msg[28];
    snprintf(msg, sizeof(msg), "BLE %.18s", dispName.c_str());
    setBtStatus(BT_CONNECTING, msg);

    if (gBleClient->connect(&dev)) {
      if (bindVgateBleCharacteristics(gBleClient)) {
        prefs.putString("ble_mac", dev.getAddress().toString().c_str());
        prefs.putUChar("ble_type", dev.getAddress().getType());
        prefs.putString("bt_name", dispName);
        String lbl = "BLE:" + dispName;
        setDiagBtName(lbl.c_str());
        scan->clearResults();
        return true;
      }
      gBleClient->disconnect();
    }
  }
  scan->clearResults();
  return false;
}
#else
bool connectToElm327() {
  const char* pin = gCfg.btPin.length() ? gCfg.btPin.c_str() : "1234";
  gConnectedSaved = false;

  // 1. If user explicitly set a Bluetooth target Name or MAC in Web Config, try it first!
  if (gCfg.btTarget.length() > 0) {
    uint8_t tgtMac[6] = {0};
    SerialBT.setPin(pin);
    if (parseMacString(gCfg.btTarget, tgtMac)) {
      setBtStatus(BT_CONNECTING, "CONNECT TARGET MAC");
      if (SerialBT.connect(tgtMac)) {
        prefs.putBytes("bt_mac", tgtMac, 6);
        prefs.putString("bt_name", gCfg.btTarget);
        setDiagBtName(gCfg.btTarget.c_str());
        return true;
      }
    } else {
      char msg[28];
      snprintf(msg, sizeof(msg), "CONN %.18s", gCfg.btTarget.c_str());
      setBtStatus(BT_CONNECTING, msg);
      if (SerialBT.connect(gCfg.btTarget)) {
        setDiagBtName(gCfg.btTarget.c_str());
        return true;
      }
    }
  }

  // 2. Try previously paired MAC
  uint8_t savedMac[6] = {0};
  if (prefs.getBytes("bt_mac", savedMac, 6) == 6) {
    setBtStatus(BT_CONNECTING, "CONNECT SAVED...");
    SerialBT.setPin(pin);
    if (SerialBT.connect(savedMac)) {
      gConnectedSaved = true;
      String savedName = prefs.getString("bt_name", "");
      if (savedName.length() > 0) {
        setDiagBtName(savedName.c_str());
      } else {
        char macTxt[24];
        snprintf(macTxt, sizeof(macTxt), "MAC %02X:%02X:%02X:%02X",
                 savedMac[2], savedMac[3], savedMac[4], savedMac[5]);
        setDiagBtName(macTxt);
      }
      return true;
    }
  }

  // 3. Auto-discover nearby Bluetooth Classic ELM327 adapters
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
        SerialBT.setPin(pin);
        if (SerialBT.connect(addr)) {
          prefs.putBytes("bt_mac", addr, 6);
          prefs.putString("bt_name", name);
          setDiagBtName(name.c_str());
          return true;
        }
        SerialBT.setPin("0000");
        if (SerialBT.connect(addr)) {
          prefs.putBytes("bt_mac", addr, 6);
          prefs.putString("bt_name", name);
          setDiagBtName(name.c_str());
          return true;
        }
      }
    }
  }

  const char* commonNames[] = {"Android-Vlink", "OBDII", "ELM327", "V-LINK"};
  for (const char* target : commonNames) {
    if (gDemoMode) return false;
    char msg[28];
    snprintf(msg, sizeof(msg), "TRY %s...", target);
    setBtStatus(BT_CONNECTING, msg);
    SerialBT.setPin(pin);
    if (SerialBT.connect(target)) {
      setDiagBtName(target);
      return true;
    }
  }
  return false;
}
#endif

// ============================================================================
// Core 0 Task: Page-Aware Smart Polling (fast refresh without choking ELM327)
// ============================================================================
void obdTask(void* pvParameters) {
  (void)pvParameters;
  uint32_t cycle = 0;
  uint32_t noEcuCount = 0;
  uint32_t lastBmuMs = 0;
  uint32_t lastHvTempMs = 0;
  uint32_t lastCellsMs = 0;
  uint32_t lastObcMs = 0;
  uint32_t lastMotMs = 0;
  uint32_t lastClusterMs = 0;

  if (!obdTransportBegin()) {
    setBtStatus(BT_ERROR, "BT INIT FAIL");
    vTaskDelete(nullptr);
    return;
  }

  for (;;) {
    if (gDemoMode) {
      if (obdTransportConnected()) obdTransportDisconnect();
      setBtStatus(BT_IDLE, "DEMO PHEV");
      vTaskDelay(pdMS_TO_TICKS(200));
      continue;
    }

    if (gForceReconnect) {
      gForceReconnect = false;
      if (obdTransportConnected()) obdTransportDisconnect();
      prefs.remove("bt_mac");
      prefs.remove("bt_name");
      prefs.remove("ble_mac");
      prefs.remove("ble_type");
      setDiagBtName("-");
      gBadInitCount = 0;
      vTaskDelay(pdMS_TO_TICKS(300));
    }

    if (!obdTransportConnected()) {
      if (connectToElm327()) {
        if (initElm327Outlander()) {
          noEcuCount = 0;
          lastBmuMs = millis();
          lastHvTempMs = millis();
          setBtStatus(BT_NO_ECU, "BT OK/WAIT ECU");
        } else {
          obdTransportDisconnect();
          setBtStatus(BT_ERROR, "ELM RETRY...");
        }
      } else {
        setBtStatus(BT_ERROR, "NO VGATE/ELM");
        vTaskDelay(pdMS_TO_TICKS(2500));
      }
      continue;
    }

    uint8_t b[4];
    bool ecuOk = false;
    uint8_t curView = gView;
    uint32_t now = millis();

    // --- Page-Specific Priority Polling ---
    if (curView == VIEW_DRIVE) {
      String r = sendElmCommand("010D", 500);
      if (extractIsoTpPayload(r, "410D", b, 1) >= 1) {
        portENTER_CRITICAL(&dataMux);
        gObd.speedKmh = b[0];
        gObd.hasSpeed = true;
        gObd.lastUpdateMs = millis();
        portEXIT_CRITICAL(&dataMux);
        ecuOk = true;
      }

      r = sendElmCommand("010C", 500);
      if (extractIsoTpPayload(r, "410C", b, 2) >= 2) {
        int rpmVal = ((int)b[0] * 256 + (int)b[1]) / 4;
        portENTER_CRITICAL(&dataMux);
        gObd.rpm = rpmVal;
        gObd.hasRpm = true;
        gObd.lastUpdateMs = millis();
        portEXIT_CRITICAL(&dataMux);
        ecuOk = true;
      } else if (cycle % 4 == 0) {
        saveDiagField(gObd.diagStd, sizeof(gObd.diagStd), r, "010C");
      }

      if (cycle % 4 == 0) {
        r = sendElmCommand("012F", 500);
        if (extractIsoTpPayload(r, "412F", b, 1) >= 1) {
          portENTER_CRITICAL(&dataMux);
          gObd.fuelPct = ((int)b[0] * 100) / 255;
          gObd.hasFuel = true;
          computeRangesLocked();
          portEXIT_CRITICAL(&dataMux);
          ecuOk = true;
        }
      }

      if (now - lastBmuMs >= (gObd.hasBmu ? 2000UL : 6000UL)) {
        lastBmuMs = now;
        if (pollOutlanderBmu2101()) ecuOk = true;
      }
      if (gObd.hasBmu && (now - lastHvTempMs >= 5000UL || !gObd.hasHvTemp)) {
        lastHvTempMs = now;
        if (pollOutlanderBmuTemps2103()) ecuOk = true;
      }
      if (!gObd.hasBmu && (cycle % 4 == 2)) {
        if (pollStandardSoc015B()) ecuOk = true;
      }
      if (now - lastMotMs >= 4000) {
        lastMotMs = now;
        if (pollOutlanderMotorTemps()) ecuOk = true;
      }
    } else if (curView == VIEW_BATT || curView == VIEW_DETAIL) {
      if (now - lastBmuMs >= (gObd.hasBmu ? 1000UL : 5000UL)) {
        lastBmuMs = now;
        if (pollOutlanderBmu2101()) ecuOk = true;
      }
      if (gObd.hasBmu && (now - lastHvTempMs >= 4000UL || !gObd.hasHvTemp)) {
        lastHvTempMs = now;
        if (pollOutlanderBmuTemps2103()) ecuOk = true;
      }
      if (!gObd.hasBmu && (cycle % 2 == 0)) {
        if (pollStandardSoc015B()) ecuOk = true;
      }
      if (curView == VIEW_DETAIL && (now - lastObcMs >= 8000)) {
        lastObcMs = now;
        if (pollOutlanderObc()) ecuOk = true;
      }
      if (cycle % 3 == 0) {
        String r = sendElmCommand("012F", 500);
        if (extractIsoTpPayload(r, "412F", b, 1) >= 1) {
          portENTER_CRITICAL(&dataMux);
          gObd.fuelPct = ((int)b[0] * 100) / 255;
          gObd.hasFuel = true;
          computeRangesLocked();
          portEXIT_CRITICAL(&dataMux);
          ecuOk = true;
        }
      }
    } else if (curView == VIEW_CELLS) {
      if (now - lastCellsMs >= 2200) {
        lastCellsMs = now;
        if (pollOutlanderCells2102()) ecuOk = true;
      }
      if (now - lastBmuMs >= 3500) {
        lastBmuMs = now;
        if (pollOutlanderBmu2101()) ecuOk = true;
      }
    } else if (curView == VIEW_CHASSIS) {
      bool doCluster = (now - lastClusterMs >= 12000) || !gObd.hasOdo;
      if (doCluster) lastClusterMs = now;
      if (pollOutlanderChassis(doCluster)) ecuOk = true;
    } else {
      // DIAG / SETTINGS: probe standard + 015B + BMU
      if (now - lastBmuMs >= 2500) {
        lastBmuMs = now;
        if (pollOutlanderBmu2101()) ecuOk = true;
      }
      if (cycle % 2 == 0) {
        if (pollStandardSoc015B()) ecuOk = true;
      }
      String r = sendElmCommand("010C", 500);
      saveDiagField(gObd.diagStd, sizeof(gObd.diagStd), r, "010C");
      if (extractIsoTpPayload(r, "410C", b, 2) >= 2) ecuOk = true;
    }

    if (ecuOk) {
      noEcuCount = 0;
      setBtStatus(BT_CONNECTED, "PHEV LIVE");
    } else {
      noEcuCount++;
      if (noEcuCount >= 4)  setBtStatus(BT_NO_ECU, "BT OK/NO ECU");
      if (noEcuCount >= 26) {
        obdTransportDisconnect();
        noEcuCount = 0;
      }
    }

    cycle++;
    vTaskDelay(pdMS_TO_TICKS(30));
  }
}

// ============================================================================
// Realistic Mitsubishi Outlander PHEV (Thailand) 5-Page Demo Simulator
// ============================================================================
ObdData generateDemoData() {
  static float t = 0.0f;
  t += 0.045f;

  ObdData d;
  d.btState = BT_IDLE;

  float phase = fmodf(t, 24.0f);
  if (phase < 9.0f) {
    d.speedKmh = constrain((int)(34.0f + 24.0f * sinf(phase * 0.7f)), 0, 62);
    d.rpm      = 0;
    d.gearChar = 'D';
    d.regenB   = 3;
    d.awcMode  = 0; // NORMAL
    d.brakeBar = 0;
  } else if (phase < 16.0f) {
    d.speedKmh = constrain((int)(46.0f + 16.0f * sinf(phase * 0.8f)), 18, 64);
    d.rpm      = constrain((int)(2250 + 750 * sinf(phase * 1.1f)), 1400, 3300);
    d.gearChar = 'B';
    d.regenB   = 5;
    d.awcMode  = 1; // SNOW
    d.brakeBar = constrain((int)(14 + 14 * sinf(phase * 1.3f)), 0, 32);
  } else {
    d.speedKmh = constrain((int)(102.0f + 26.0f * sinf(phase * 0.7f)), 70, 132);
    d.rpm      = constrain((int)(d.speedKmh * 27.5f), 1900, 3800);
    d.gearChar = 'D';
    d.regenB   = 2;
    d.awcMode  = 3; // SPORT
    d.brakeBar = 0;
  }

  d.fuelPct    = 72;
  d.hvSocDisp  = constrain(76.0f - 22.0f * (0.5f + 0.5f * sinf(t * 0.12f)), 26.0f, 94.0f);
  d.hvSocReal  = constrain(d.hvSocDisp - 1.5f, 24.0f, 94.0f);
  d.hvPackV    = 296.0f + (d.hvSocDisp * 0.34f);
  d.hvCapAh    = gCfg.nominalAh * 0.90f;
  d.hvRemAh    = d.hvCapAh * (d.hvSocDisp / 100.0f);
  d.hvSohPct   = (d.hvCapAh / gCfg.nominalAh) * 100.0f;

  float floorPct = constrain(gCfg.socFloor, 10.0f, 45.0f);
  float usableFrac = constrain((d.hvSocDisp - floorPct) / (100.0f - floorPct), 0.0f, 1.0f);
  float packKwh = (d.hvCapAh * 300.0f) / 1000.0f;
  d.hvUsableKwh  = usableFrac * packKwh * ((100.0f - floorPct) / 100.0f);
  d.evRangeKm    = (int)roundf(d.hvUsableKwh * gCfg.kmPerKwh);
  d.totalRangeKm = d.evRangeKm + (int)roundf((d.fuelPct / 100.0f) * gCfg.fuelTankL * gCfg.kmPerLiter);

  d.hvTempMaxC = constrain((int)(35 + 3 * sinf(t * 0.2f)), 30, 41);
  d.hvTempMinC = d.hvTempMaxC - 2;
  d.hasHvTemp  = true;
  d.batFanPct  = (d.hvTempMaxC >= 36) ? 45 : 25;
  d.fMotTempC  = 48 + (int)(7 * sinf(t * 0.25f));
  d.rMotTempC  = 45 + (int)(5 * sinf(t * 0.25f));

  d.resMaxMohm   = 4.2f;
  d.resMinMohm   = 3.6f;
  d.maxInKw      = 25.0f;
  d.maxOutKw     = 60.0f;
  d.chgCount200V = 418;
  d.chgCount100V = 12;

  uint16_t baseMv = (uint16_t)roundf((d.hvPackV / OUTLANDER_CELL_COUNT) * 1000.0f);
  uint16_t mx = 0, mn = 65000;
  uint32_t sum = 0;
  for (int i = 0; i < OUTLANDER_CELL_COUNT; i++) {
    int off = (i == 13) ? 8 : (i == 61) ? -9 : (int)roundf(sinf(i * 0.45f) * 3.0f + cosf(i * 1.1f) * 2.0f);
    uint16_t mv = baseMv + off;
    d.cellMv[i] = mv;
    sum += mv;
    if (mv > mx) { mx = mv; d.cellMaxId = i + 1; }
    if (mv < mn) { mn = mv; d.cellMinId = i + 1; }
  }
  d.cellMaxV   = mx / 1000.0f;
  d.cellMinV   = mn / 1000.0f;
  d.cellAvgV   = (sum / (float)OUTLANDER_CELL_COUNT) / 1000.0f;
  d.cellDiffMv = mx - mn;

  d.steerDeg    = 36.0f * sinf(t * 0.4f);
  d.latG        = 0.35f * sinf(t * 0.4f);
  d.longG       = 0.28f * cosf(t * 0.55f);
  d.wFL = d.speedKmh; d.wFR = d.speedKmh; d.wRL = d.speedKmh; d.wRR = d.speedKmh;
  d.brakeSwitch = (d.brakeBar > 2);
  d.pkbSwitch   = false;
  d.odoKm       = 48520;
  d.svcKm       = 6480;
  d.svcMonths   = 4;

  d.hasSpeed = d.hasRpm = d.hasFuel = d.hasBmu = d.hasCells = d.hasObc = true;
  d.hasMotorTemp = d.hasGear = d.hasBrakeP = d.hasChassis = d.hasWheelSpd = d.hasOdo = true;
  strcpy(d.btStatus, "DEMO PHEV");
  return d;
}

// ============================================================================
// Drive Mode Helper
// ============================================================================
void getDriveMode(const ObdData& d, const char*& label, uint16_t& color) {
  if (!d.hasSpeed && !d.hasRpm && !d.hasBmu && !d.hasChassis) {
    label = d.btStatus;
    color = (d.btState == BT_ERROR) ? COL_RED : (d.btState == BT_NO_ECU ? COL_AMBER : COL_BLUE);
    return;
  }
  if (d.hasRpm && d.rpm > 100) {
    if (d.speedKmh >= OUTLANDER_TH_PARALLEL_KMH) { label = "PARALLEL";   color = COL_PURPLE; }
    else                                         { label = "SERIES HYB"; color = COL_AMBER; }
  } else {
    label = (d.speedKmh > 0) ? "EV DRIVE" : "EV READY";
    color = COL_GREEN;
  }
}

// ============================================================================
// UI Primitive Helpers
// ============================================================================
void invalidateCache() {
  prevTopBarVal = prevHeroL = prevHeroR = prevCard1 = prevCard2 = prevCard3 = prevCard4 = prevCard5 = prevCard6 = -99999;
  prevHeaderSig = -99999;
  prevStatusTxt = "";
  prevCellsDrawMs = 0;
}

void drawProgressBar(int x, int y, int w, int h, int pct, uint16_t fillCol) {
  pct = constrain(pct, 0, 100);
  int fw = (w * pct) / 100;
  tft.fillRoundRect(x, y, w, h, 2, COL_BAR_BG);
  if (fw > 2) tft.fillRoundRect(x, y, fw, h, 2, fillCol);
}

void drawCardFrame(int x, int y, int w, int h, const char* title, const char* unit, uint16_t accent, uint8_t titleFont = 1) {
  tft.fillRoundRect(x, y, w, h, 7, COL_CARD);
  tft.drawRoundRect(x, y, w, h, 7, COL_CARD_BORDER);
  tft.fillRect(x + 8, y + 1, 24, 2, accent);

  tft.setTextDatum(TL_DATUM);
  tft.setTextColor(accent, COL_CARD);
  tft.drawString(title, x + 7, y + 4, titleFont);

  if (unit && unit[0]) {
    tft.setTextDatum(TR_DATUM);
    tft.setTextColor(COL_TEXT_DIM, COL_CARD);
    tft.drawString(unit, x + w - 7, y + 4, titleFont);
  }
}

void drawHeroValue(int x, int y, const char* text, uint16_t fgCol, uint8_t font = 6) {
  bigSprite.fillSprite(COL_CARD);
  bigSprite.setTextDatum(MC_DATUM);
  bigSprite.setTextColor(fgCol, COL_CARD);
  bigSprite.drawString(text, bigSprite.width() / 2, bigSprite.height() / 2 + 2, font);
  bigSprite.pushSprite(x, y);
}

void drawSmallValue(int x, int y, int w, const char* text, uint16_t fgCol, uint8_t font = 4) {
  int sw = min(w, (int)smallSprite.width());
  smallSprite.fillSprite(COL_CARD);
  smallSprite.setTextDatum(MC_DATUM);
  smallSprite.setTextColor(fgCol, COL_CARD);
  smallSprite.drawString(text, sw / 2, smallSprite.height() / 2 + 1, font);
  smallSprite.pushSprite(x, y, 0, 0, sw, smallSprite.height());
}

void drawHeaderBar(const ObdData& d) {
  const char* modeLabel = nullptr;
  uint16_t modeCol = COL_AMBER;
  if (d.btState == BT_CONNECTED || gDemoMode) getDriveMode(d, modeLabel, modeCol);
  else {
    modeLabel = d.btStatus;
    modeCol = (d.btState == BT_ERROR) ? COL_RED : (d.btState == BT_NO_ECU ? COL_AMBER : COL_BLUE);
  }

  int sig = ((int)gView << 12) | ((int)gDemoMode << 11) | ((int)d.btState << 8);
  String statusStr(modeLabel);
  if (sig == prevHeaderSig && statusStr == prevStatusTxt) return;
  prevHeaderSig = sig;
  prevStatusTxt = statusStr;

  tft.fillRect(0, 0, 176, 20, COL_HEADER);
  tft.fillCircle(9, 10, 4, modeCol);
  tft.setTextDatum(ML_DATUM);
  tft.setTextColor(modeCol, COL_HEADER);
  tft.drawString(modeLabel, 18, 11, 2);

  // Page Indicator Pill [P1/5..P5/5]
  int pNum = constrain((int)gView + 1, 1, 5);
  uint16_t pBg = (pNum == 5) ? COL_PURPLE : (pNum > 1 ? COL_GREEN : 0x1A68);
  uint16_t pFg = (pNum > 1 && pNum < 5) ? TFT_BLACK : COL_TEXT_MAIN;
  char pBuf[8];
  snprintf(pBuf, sizeof(pBuf), "P%d/5", pNum);
  tft.fillRoundRect(178, 2, 48, 17, 4, pBg);
  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(pFg, pBg);
  tft.drawString(pBuf, 202, 11, 1);

  uint16_t mBg = gDemoMode ? COL_CYAN : 0x2146;
  uint16_t mFg = gDemoMode ? TFT_BLACK : COL_TEXT_MAIN;
  tft.fillRoundRect(230, 2, 44, 17, 4, mBg);
  tft.setTextColor(mFg, mBg);
  tft.drawString(gDemoMode ? "DEMO" : "LIVE", 252, 11, 1);

  tft.fillRoundRect(278, 2, 37, 17, 4, 0x2987);
  tft.setTextColor(COL_TEXT_MAIN, 0x2987);
  tft.drawString("CFG", 296, 11, 1);
}

// ============================================================================
// Circular Speedometer Static Background + Dynamic Arc (Page 1 Left)
// ============================================================================
static const int SPD_CX = 82;
static const int SPD_CY = 124;
static const int SPD_RO = 58;
static const int SPD_RI = 48;
static const int SPD_START_DEG = 55;   // TFT_eSPI: 0=bottom, CW -> 55=bottom-left
static const int SPD_SWEEP_DEG = 250;  // 55..305 deg

void drawSpeedGaugeStatic() {
  tft.fillRoundRect(6, 47, 152, 139, 8, COL_CARD);
  tft.drawRoundRect(6, 47, 152, 139, 8, COL_CARD_BORDER);

  tft.setTextDatum(TC_DATUM);
  tft.setTextColor(COL_TEXT_DIM, COL_CARD);
  tft.drawString("SPEED", SPD_CX, 51, 1);

  // Full background track arc
  tft.drawSmoothArc(SPD_CX, SPD_CY, SPD_RO, SPD_RI, SPD_START_DEG, SPD_START_DEG + SPD_SWEEP_DEG, COL_BAR_BG, COL_CARD, true);

  // Ticks & scale labels (0, 60, 120, 180)
  for (int s = 0; s <= 180; s += 15) {
    bool major = (s % 30 == 0);
    float tftDeg = SPD_START_DEG + (SPD_SWEEP_DEG * s) / 180.0f;
    float rad = (tftDeg + 90.0f) * DEG_TO_RAD;
    int r1 = SPD_RI - (major ? 7 : 4);
    int r2 = SPD_RI - 1;
    uint16_t tCol = (s >= 135) ? COL_RED : (major ? 0xB5D6 : 0x4A69);
    tft.drawLine(SPD_CX + (int)roundf(cosf(rad) * r1), SPD_CY + (int)roundf(sinf(rad) * r1),
                 SPD_CX + (int)roundf(cosf(rad) * r2), SPD_CY + (int)roundf(sinf(rad) * r2), tCol);
    if (s % 60 == 0) {
      int rl = SPD_RI - 14;
      tft.setTextDatum(MC_DATUM);
      tft.setTextColor(COL_TEXT_DIM, COL_CARD);
      char nb[6];
      snprintf(nb, sizeof(nb), "%d", s);
      tft.drawString(nb, SPD_CX + (int)roundf(cosf(rad) * rl), SPD_CY + (int)roundf(sinf(rad) * rl), 1);
    }
  }

  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(COL_CYAN, COL_CARD);
  tft.drawString("km/h", SPD_CX, SPD_CY + 25, 1);
}

void updateCircularSpeedGauge(int speedKmh, bool valid) {
  int key = valid ? speedKmh : -1;
  if (key == prevHeroL) return;
  prevHeroL = key;

  int sp = valid ? constrain(speedKmh, 0, 180) : 0;
  int endDeg = SPD_START_DEG + (SPD_SWEEP_DEG * sp) / 180;
  int wSpd = (gCfg.warnSpeedKmh > 0) ? gCfg.warnSpeedKmh : 999;
  uint16_t arcCol = (sp >= wSpd) ? COL_RED : (sp >= wSpd - 20) ? COL_AMBER : COL_CYAN;

  // Redraw inactive remainder then active arc cleanly
  if (endDeg < SPD_START_DEG + SPD_SWEEP_DEG) {
    tft.drawSmoothArc(SPD_CX, SPD_CY, SPD_RO, SPD_RI, max(endDeg, SPD_START_DEG), SPD_START_DEG + SPD_SWEEP_DEG, COL_BAR_BG, COL_CARD, true);
  }
  if (sp > 0) {
    tft.drawSmoothArc(SPD_CX, SPD_CY, SPD_RO, SPD_RI, SPD_START_DEG, endDeg, arcCol, COL_CARD, true);
  }

  // White tip dot
  float rad = (endDeg + 90.0f) * DEG_TO_RAD;
  int rMid = (SPD_RO + SPD_RI) / 2;
  tft.fillCircle(SPD_CX + (int)roundf(cosf(rad) * rMid), SPD_CY + (int)roundf(sinf(rad) * rMid), 3, COL_TEXT_MAIN);

  // Center big numeric readout via smallSprite (no flicker!)
  char buf[8];
  uint16_t txtCol = COL_TEXT_MAIN;
  if (!valid) { strcpy(buf, "---"); txtCol = COL_TEXT_DIM; }
  else {
    snprintf(buf, sizeof(buf), "%d", sp);
    if (sp >= wSpd) txtCol = COL_RED;
    else if (sp >= wSpd - 20) txtCol = COL_AMBER;
  }
  tft.fillRect(SPD_CX - 33, SPD_CY - 20, 66, 36, COL_CARD);
  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(txtCol, COL_CARD);
  tft.drawString(buf, SPD_CX, SPD_CY - 2, 4);
}

// ============================================================================
// Static Layouts for All 5 Main Pages
// ============================================================================
void drawStaticDashboard() {
  tft.fillScreen(COL_BG);
  tft.fillRect(0, 0, 320, 21, COL_HEADER);
  tft.drawFastHLine(0, 21, 320, COL_CARD_BORDER);

  if (gView == VIEW_DRIVE) {
    // Top EV Battery Strip (y: 24..43)
    tft.fillRoundRect(6, 24, 308, 19, 5, COL_CARD);
    tft.drawRoundRect(6, 24, 308, 19, 5, COL_CARD_BORDER);

    // Left BIG Circular Speedometer (x: 6..158, y: 47..186)
    drawSpeedGaugeStatic();

    // Right Stack: EV RANGE + ICE RPM
    drawCardFrame(163,  47, 151, 67, "EV RANGE", "km",    COL_CYAN, 1);
    drawCardFrame(163, 118, 151, 68, "ICE RPM",  "r/min", COL_AMBER, 1);

    // Bottom 3 Cards: HV TEMP | MOT TEMP | FUEL
    drawCardFrame(6,   191, 100, 45, "HV TEMP",  "C", COL_AMBER, 1);
    drawCardFrame(110, 191, 100, 45, "MOT TEMP", "C", COL_BLUE,  1);
    drawCardFrame(214, 191, 100, 45, "FUEL",     "%", COL_GREEN, 1);
  } else if (gView == VIEW_BATT) {
    drawCardFrame(6,   42, 151, 92, "EV BATT",    "%",         COL_GREEN, 2);
    drawCardFrame(163, 42, 151, 92, "EV RANGE",   "km",        COL_CYAN,  2);

    drawCardFrame(6,   139, 151, 46, "HV PACK",    "300V",     COL_CYAN,  1);
    drawCardFrame(163, 139, 151, 46, "SOH (46Ah)", "REM Ah",   COL_GREEN, 1);
    drawCardFrame(6,   190, 151, 46, "HV TEMP",    "Max/Min C",COL_AMBER, 1);
    drawCardFrame(163, 190, 151, 46, "BAT FAN",    "DUTY %",   COL_BLUE,  1);
  } else if (gView == VIEW_DETAIL) {
    tft.setTextDatum(ML_DATUM);
    tft.setTextColor(COL_TEXT_DIM, COL_BG);
    tft.drawString("HV BATTERY DIAGNOSTICS (BMU 0x761 / OBC 0x765)", 8, 31, 1);

    drawCardFrame(6,   40, 151, 62, "CELL MAX",  "V",     COL_CYAN,   1);
    drawCardFrame(163, 40, 151, 62, "CELL MIN",  "V",     COL_AMBER,  1);
    drawCardFrame(6,  106, 151, 62, "CELL RES",  "mOhm",  COL_GREEN,  1);
    drawCardFrame(163,106, 151, 62, "MAX POWER", "kW",    COL_PURPLE, 1);
    drawCardFrame(6,  172, 151, 62, "CELL DIFF", "mV",    COL_CYAN,   1);
    drawCardFrame(163,172, 151, 62, "AC CHARGE", "COUNT", COL_BLUE,   1);
  } else if (gView == VIEW_CELLS) {
    tft.fillRoundRect(6, 24, 308, 20, 4, COL_CARD);
    tft.drawRoundRect(6, 24, 308, 20, 4, COL_CARD_BORDER);
    tft.fillRoundRect(6, 49, 308, 82, 5, COL_CARD);
    tft.drawRoundRect(6, 49, 308, 82, 5, COL_CARD_BORDER);
    tft.fillRoundRect(6, 136, 308, 82, 5, COL_CARD);
    tft.drawRoundRect(6, 136, 308, 82, 5, COL_CARD_BORDER);
  } else if (gView == VIEW_CHASSIS) {
    // ODO / SVC Strip
    tft.fillRoundRect(6, 24, 308, 20, 4, COL_CARD);
    tft.drawRoundRect(6, 24, 308, 20, 4, COL_CARD_BORDER);

    // 3 Middle Panels (100x124)
    drawCardFrame(6,   48, 100, 124, "GEAR/REG", "",     COL_GREEN, 1);
    drawCardFrame(110, 48, 100, 124, "G-FORCE",  "1.0G", COL_AMBER, 1);
    drawCardFrame(214, 48, 100, 124, "4W SPEED", "km/h", COL_CYAN,  1);

    // Static top-down car silhouette in Right Panel (x: 250..278, y: 74..146)
    tft.fillRoundRect(250, 74, 28, 72, 7, COL_SUB_CARD);
    tft.drawRoundRect(250, 74, 28, 72, 7, 0x424B);
    tft.fillRoundRect(254, 86, 20, 11, 2, 0x2987);
    tft.fillRoundRect(255, 126, 18, 9, 2, 0x2987);
    tft.fillRoundRect(242, 78, 6, 16, 2, COL_GREEN);
    tft.fillRoundRect(280, 78, 6, 16, 2, COL_GREEN);
    tft.fillRoundRect(242, 126, 6, 16, 2, COL_GREEN);
    tft.fillRoundRect(280, 126, 6, 16, 2, COL_GREEN);

    // 2 Bottom Cards (151x58): STEERING | BRAKE / PKB
    drawCardFrame(6,   177, 151, 58, "STEERING",    "deg", COL_CYAN, 1);
    drawCardFrame(163, 177, 151, 58, "BRAKE / PKB", "bar", COL_RED,  1);
  }

  invalidateCache();
}

// ============================================================================
// Page 1 Updater: DRIVE (Circular Speed + EV Range + RPM + HV/MOT/FUEL)
// ============================================================================
void updateDrivePage(const ObdData& d) {
  const bool hasEv = d.hasBmu || d.hasStdSoc;

  // Top EV Battery Strip
  int socInt = hasEv ? (int)roundf(d.hvSocDisp) : -1;
  int kwhDeci = hasEv ? (int)roundf(d.hvUsableKwh * 10.0f) : -1;
  int stripKey = socInt * 1000 + kwhDeci;
  if (stripKey != prevTopBarVal) {
    prevTopBarVal = stripKey;
    tft.fillRoundRect(7, 25, 306, 17, 4, COL_CARD);

    uint16_t bCol = !hasEv ? COL_TEXT_DIM : (socInt <= 20 ? COL_RED : (socInt <= 35 ? COL_AMBER : COL_GREEN));
    tft.drawRect(12, 29, 17, 9, bCol);
    tft.fillRect(29, 31, 2, 5, bCol);
    if (hasEv) {
      int fw = map(constrain(socInt, 0, 100), 0, 100, 0, 13);
      if (fw > 0) tft.fillRect(14, 31, fw, 5, bCol);
    }

    char bt[12];
    if (hasEv) snprintf(bt, sizeof(bt), "EV %d%%", socInt);
    else       strcpy(bt, "EV --%");
    tft.setTextDatum(ML_DATUM);
    tft.setTextColor(bCol, COL_CARD);
    tft.drawString(bt, 35, 34, 2);

    tft.fillRoundRect(92, 30, 136, 7, 3, COL_BAR_BG);
    if (hasEv) {
      int bw = map(constrain(socInt, 0, 100), 0, 100, 0, 136);
      if (bw > 3) tft.fillRoundRect(92, 30, bw, 7, 3, bCol);
    }

    char kw[14];
    if (hasEv) snprintf(kw, sizeof(kw), "%.1f kWh", d.hvUsableKwh);
    else       strcpy(kw, "--.- kWh");
    tft.setTextDatum(MR_DATUM);
    tft.setTextColor(hasEv ? COL_CYAN : COL_TEXT_DIM, COL_CARD);
    tft.drawString(kw, 308, 34, 2);
  }

  // Left BIG Circular Speedometer
  updateCircularSpeedGauge(d.speedKmh, d.hasSpeed);

  // Right Top: EV RANGE (replaces 12V BATT)
  int rngKey = hasEv ? (d.evRangeKm * 10000 + d.totalRangeKm * 10 + (d.hasFuel ? 1 : 0)) : -1;
  if (rngKey != prevHeroR) {
    prevHeroR = rngKey;
    char buf[14];
    uint16_t col = COL_CYAN;
    int pct = 0;
    if (!hasEv) { strcpy(buf, "-- km"); col = COL_TEXT_DIM; }
    else {
      snprintf(buf, sizeof(buf), "%d km", d.evRangeKm);
      pct = map(constrain(d.evRangeKm, 0, 55), 0, 55, 0, 100);
      if (d.evRangeKm <= 8) col = COL_RED;
      else if (d.evRangeKm <= 18) col = COL_AMBER;
    }
    drawSmallValue(171, 63, 135, buf, col, 4);
    tft.fillRect(171, 90, 135, 11, COL_CARD);
    tft.setTextDatum(MC_DATUM);
    tft.setTextColor(COL_TEXT_DIM, COL_CARD);
    if (hasEv) {
      char sub[24];
      if (d.hasFuel) snprintf(sub, sizeof(sub), "TOT %dkm | F %d%%", d.totalRangeKm, d.fuelPct);
      else           snprintf(sub, sizeof(sub), "USABLE %.1f kWh", d.hvUsableKwh);
      tft.drawString(sub, 238, 95, 1);
    }
    drawProgressBar(171, 106, 135, 4, pct, col);
  }

  // Right Middle: ICE RPM
  int rpmKey = d.hasRpm ? d.rpm : -1;
  if (rpmKey != prevCard1) {
    prevCard1 = rpmKey;
    char buf[12];
    uint16_t col = COL_TEXT_MAIN;
    int pct = 0;
    if (rpmKey < 0) { strcpy(buf, "----"); col = COL_TEXT_DIM; }
    else if (rpmKey == 0) { strcpy(buf, "EV"); col = COL_GREEN; pct = 100; }
    else {
      snprintf(buf, sizeof(buf), "%d", rpmKey);
      if (rpmKey >= gCfg.warnRpm) col = COL_RED;
      else if (rpmKey >= gCfg.warnRpm - 1000) col = COL_AMBER;
      pct = map(constrain(rpmKey, 0, OUTLANDER_TH_MAX_RPM), 0, OUTLANDER_TH_MAX_RPM, 0, 100);
    }
    drawSmallValue(171, 135, 135, buf, col, 4);
    tft.fillRect(171, 162, 135, 11, COL_CARD);
    tft.setTextDatum(MC_DATUM);
    tft.setTextColor(COL_TEXT_DIM, COL_CARD);
    tft.drawString(rpmKey == 0 ? "ENGINE OFF (EV)" : (rpmKey > 0 ? "2.4L MIVEC ON" : "WAITING ECU"), 238, 167, 1);
    drawProgressBar(171, 178, 135, 4, pct, rpmKey == 0 ? COL_GREEN : col);
  }

  // Bottom 3 Cards: HV TEMP | MOT TEMP | FUEL
  int hvT = d.hasHvTemp ? d.hvTempMaxC : -999;
  if (hvT != prevCard2) {
    prevCard2 = hvT;
    char buf[8];
    uint16_t col = COL_GREEN;
    int pct = 0;
    if (hvT == -999) { strcpy(buf, "--"); col = COL_TEXT_DIM; }
    else {
      snprintf(buf, sizeof(buf), "%d", hvT);
      if (hvT >= gCfg.warnHvTempC) col = COL_RED;
      else if (hvT >= gCfg.warnHvTempC - 5) col = COL_AMBER;
      pct = map(constrain(hvT, 15, 55), 15, 55, 0, 100);
    }
    drawSmallValue(12, 205, 88, buf, col, 4);
    drawProgressBar(12, 230, 88, 3, pct, col);
  }

  int motT = d.hasMotorTemp ? max(d.fMotTempC, d.rMotTempC) : -999;
  if (motT != prevCard3) {
    prevCard3 = motT;
    char buf[8];
    uint16_t col = COL_CYAN;
    int pct = 0;
    if (motT == -999) { strcpy(buf, "--"); col = COL_TEXT_DIM; }
    else {
      snprintf(buf, sizeof(buf), "%d", motT);
      if (motT >= gCfg.warnMotTempC) col = COL_RED;
      else if (motT >= gCfg.warnMotTempC - 15) col = COL_AMBER;
      pct = map(constrain(motT, 20, 100), 20, 100, 0, 100);
    }
    drawSmallValue(116, 205, 88, buf, col, 4);
    drawProgressBar(116, 230, 88, 3, pct, col);
  }

  int fuel = d.hasFuel ? d.fuelPct : -999;
  if (fuel != prevCard4) {
    prevCard4 = fuel;
    char buf[8];
    uint16_t col = COL_GREEN;
    int pct = 0;
    if (fuel == -999) { strcpy(buf, "--"); col = COL_TEXT_DIM; }
    else {
      snprintf(buf, sizeof(buf), "%d", fuel);
      if (fuel <= 15) col = COL_RED;
      else if (fuel <= 25) col = COL_AMBER;
      pct = constrain(fuel, 0, 100);
    }
    drawSmallValue(220, 205, 88, buf, col, 4);
    drawProgressBar(220, 230, 88, 3, pct, col);
  }
}

// ============================================================================
// Page 2 Updater: EV BATT & RANGE OVERVIEW
// ============================================================================
void updateBattPage(const ObdData& d) {
  const bool hasEv = d.hasBmu || d.hasStdSoc;

  int lit = hasEv ? map(constrain((int)roundf(d.hvSocDisp), 0, 100), 0, 100, 0, 32) : 0;
  if (lit != prevTopBarVal) {
    prevTopBarVal = lit;
    for (int i = 0; i < 32; i++) {
      uint16_t col = COL_BAR_BG;
      if (i < lit) col = (lit <= 6) ? COL_RED : (lit <= 11 ? COL_AMBER : (i < 22 ? COL_GREEN : COL_CYAN));
      tft.fillRoundRect(6 + i * 10, 25, 8, 12, 2, col);
    }
  }

  int socKey = hasEv ? ((int)roundf(d.hvSocDisp * 10) * 1000 + (int)roundf(d.hvSocReal * 10)) : -999;
  if (socKey != prevHeroL) {
    prevHeroL = socKey;
    char buf[10];
    uint16_t col = COL_GREEN;
    int pct = 0;
    if (!hasEv) { strcpy(buf, "--.-"); col = COL_TEXT_DIM; }
    else {
      snprintf(buf, sizeof(buf), "%.1f", d.hvSocDisp);
      pct = constrain((int)roundf(d.hvSocDisp), 0, 100);
      if (pct <= 20) col = COL_RED;
      else if (pct <= 35) col = COL_AMBER;
    }
    drawHeroValue(10, 62, buf, col, 6);
    tft.fillRect(14, 111, 135, 11, COL_CARD);
    tft.setTextDatum(MC_DATUM);
    tft.setTextColor(COL_TEXT_DIM, COL_CARD);
    if (hasEv) {
      char sub[26];
      if (d.hasBmu) snprintf(sub, sizeof(sub), "REAL %.1f%% | %.1fkWh", d.hvSocReal, d.hvUsableKwh);
      else          snprintf(sub, sizeof(sub), "OBD 015B | %.1fkWh", d.hvUsableKwh);
      tft.drawString(sub, 81, 116, 1);
    }
    drawProgressBar(14, 124, 135, 5, pct, col);
  }

  int rngKey = hasEv ? (d.evRangeKm * 1000 + d.totalRangeKm) : -999;
  if (rngKey != prevHeroR) {
    prevHeroR = rngKey;
    char buf[10];
    uint16_t col = COL_CYAN;
    int pct = 0;
    if (!hasEv) { strcpy(buf, "---"); col = COL_TEXT_DIM; }
    else {
      snprintf(buf, sizeof(buf), "%d", d.evRangeKm);
      pct = map(constrain(d.evRangeKm, 0, 55), 0, 55, 0, 100);
      if (d.evRangeKm <= 8) col = COL_RED;
      else if (d.evRangeKm <= 18) col = COL_AMBER;
    }
    drawHeroValue(167, 62, buf, col, 6);
    tft.fillRect(171, 111, 135, 11, COL_CARD);
    tft.setTextDatum(MC_DATUM);
    tft.setTextColor(COL_TEXT_DIM, COL_CARD);
    if (hasEv) {
      char sub[26];
      if (d.hasFuel) snprintf(sub, sizeof(sub), "TOT %dkm | FUEL %d%%", d.totalRangeKm, d.fuelPct);
      else           snprintf(sub, sizeof(sub), "OUTLANDER 13.8kWh");
      tft.drawString(sub, 238, 116, 1);
    }
    drawProgressBar(171, 124, 135, 5, pct, col);
  }

  int hvVKey = (d.hasBmu && d.hvPackV > 100.0f) ? (int)roundf(d.hvPackV * 10.0f) : -999;
  if (hvVKey != prevCard1) {
    prevCard1 = hvVKey;
    char buf[14];
    uint16_t col = COL_CYAN;
    int pct = 0;
    if (hvVKey == -999) { strcpy(buf, "--"); col = COL_TEXT_DIM; }
    else {
      snprintf(buf, sizeof(buf), "%.1fV", d.hvPackV);
      pct = map(constrain(hvVKey, 2600, 3360), 2600, 3360, 0, 100);
      if (hvVKey < 2750) col = COL_RED;
      else if (hvVKey < 2900) col = COL_AMBER;
    }
    drawSmallValue(14, 153, 135, buf, col, 4);
    drawProgressBar(14, 179, 135, 3, pct, col);
  }

  int sohKey = (d.hasBmu && d.hvCapAh > 5.0f) ? ((int)roundf(d.hvSohPct) * 1000 + (int)roundf(d.hvRemAh * 10)) : -999;
  if (sohKey != prevCard2) {
    prevCard2 = sohKey;
    char buf[20];
    uint16_t col = COL_GREEN;
    int pct = 0;
    if (sohKey == -999) { strcpy(buf, "--"); col = COL_TEXT_DIM; }
    else {
      snprintf(buf, sizeof(buf), "%.0f%% %.1f/%.0fA", d.hvSohPct, d.hvCapAh, d.hvRemAh);
      pct = constrain((int)roundf(d.hvSohPct), 0, 100);
      if (pct < 70) col = COL_RED;
      else if (pct < 80) col = COL_AMBER;
    }
    drawSmallValue(171, 153, 135, buf, col, 2);
    drawProgressBar(171, 179, 135, 3, pct, col);
  }

  int tKey = d.hasHvTemp ? (d.hvTempMaxC * 100 + d.hvTempMinC) : -999;
  if (tKey != prevCard3) {
    prevCard3 = tKey;
    char buf[14];
    uint16_t col = COL_GREEN;
    int pct = 0;
    if (tKey == -999) { strcpy(buf, "--"); col = COL_TEXT_DIM; }
    else {
      snprintf(buf, sizeof(buf), "%d / %d", d.hvTempMaxC, d.hvTempMinC);
      pct = map(constrain(d.hvTempMaxC, 15, 55), 15, 55, 0, 100);
      if (d.hvTempMaxC >= gCfg.warnHvTempC) col = COL_RED;
      else if (d.hvTempMaxC >= gCfg.warnHvTempC - 5) col = COL_AMBER;
    }
    drawSmallValue(14, 204, 135, buf, col, 4);
    drawProgressBar(14, 230, 135, 3, pct, col);
  }

  int fanKey = d.hasBmu ? d.batFanPct : -999;
  if (fanKey != prevCard4) {
    prevCard4 = fanKey;
    char buf[12];
    uint16_t col = COL_BLUE;
    int pct = 0;
    if (fanKey == -999) { strcpy(buf, "--"); col = COL_TEXT_DIM; }
    else {
      snprintf(buf, sizeof(buf), "%d %%", d.batFanPct);
      pct = constrain(d.batFanPct, 0, 100);
      if (pct >= 80) col = COL_AMBER;
    }
    drawSmallValue(171, 204, 135, buf, col, 4);
    drawProgressBar(171, 230, 135, 3, pct, col);
  }
}

// ============================================================================
// Page 3 Updater: HV BATTERY DETAILS (Cell Max/Min/Avg, Res, Power, AC Count)
// ============================================================================
void drawDetailCardBody(int x, int y, const char* unitTag, const char* valTxt, uint16_t valCol, const char* subTxt, int pct) {
  // Update top-right tag (e.g. #14)
  tft.fillRect(x + 95, y + 3, 50, 10, COL_CARD);
  tft.setTextDatum(TR_DATUM);
  tft.setTextColor(COL_TEXT_DIM, COL_CARD);
  tft.drawString(unitTag, x + 144, y + 4, 1);

  drawSmallValue(x + 8, y + 17, 135, valTxt, valCol, 4);

  tft.fillRect(x + 8, y + 43, 135, 10, COL_CARD);
  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(COL_TEXT_DIM, COL_CARD);
  tft.drawString(subTxt, x + 75, y + 48, 1);

  if (pct >= 0) drawProgressBar(x + 8, y + 55, 135, 3, pct, valCol);
}

void updateDetailPage(const ObdData& d) {
  int k1 = d.hasBmu ? ((int)roundf(d.cellMaxV * 1000) * 100 + d.cellMaxId) : -1;
  if (k1 != prevCard1) {
    prevCard1 = k1;
    char tag[10], val[14], sub[20];
    if (!d.hasBmu) { strcpy(tag, "V"); strcpy(val, "--"); strcpy(sub, "AVG --"); }
    else {
      snprintf(tag, sizeof(tag), "#%d", d.cellMaxId);
      snprintf(val, sizeof(val), "%.3fV", d.cellMaxV);
      snprintf(sub, sizeof(sub), "AVG %.3fV", d.cellAvgV);
    }
    int pct = d.hasBmu ? map(constrain((int)roundf(d.cellMaxV * 1000), 3300, 4200), 3300, 4200, 0, 100) : 0;
    drawDetailCardBody(6, 40, tag, val, d.hasBmu ? COL_CYAN : COL_TEXT_DIM, sub, pct);
  }

  int k2 = d.hasBmu ? ((int)roundf(d.cellMinV * 1000) * 100 + d.cellMinId) : -1;
  if (k2 != prevCard2) {
    prevCard2 = k2;
    char tag[10], val[14], sub[20];
    if (!d.hasBmu) { strcpy(tag, "V"); strcpy(val, "--"); strcpy(sub, "DIFF -- mV"); }
    else {
      snprintf(tag, sizeof(tag), "#%d", d.cellMinId);
      snprintf(val, sizeof(val), "%.3fV", d.cellMinV);
      snprintf(sub, sizeof(sub), "DIFF %d mV", d.cellDiffMv);
    }
    int pct = d.hasBmu ? map(constrain((int)roundf(d.cellMinV * 1000), 3300, 4200), 3300, 4200, 0, 100) : 0;
    drawDetailCardBody(163, 40, tag, val, d.hasBmu ? COL_AMBER : COL_TEXT_DIM, sub, pct);
  }

  int k3 = d.hasBmu ? ((int)roundf(d.resMaxMohm * 10) * 100 + (int)roundf(d.resMinMohm * 10)) : -1;
  if (k3 != prevCard3) {
    prevCard3 = k3;
    char val[16];
    uint16_t col = COL_GREEN;
    if (!d.hasBmu) { strcpy(val, "--"); col = COL_TEXT_DIM; }
    else {
      snprintf(val, sizeof(val), "%.1f/%.1f", d.resMaxMohm, d.resMinMohm);
      if (d.resMaxMohm >= 8.0f) col = COL_RED;
      else if (d.resMaxMohm >= 6.0f) col = COL_AMBER;
    }
    drawDetailCardBody(6, 106, "mOhm", val, col, "MAX / MIN INTERNAL", d.hasBmu ? map(constrain((int)(d.resMaxMohm * 10), 0, 100), 0, 100, 0, 100) : 0);
  }

  int k4 = d.hasBmu ? ((int)roundf(d.maxInKw) * 100 + (int)roundf(d.maxOutKw)) : -1;
  if (k4 != prevCard4) {
    prevCard4 = k4;
    char val[16];
    if (!d.hasBmu) strcpy(val, "--");
    else           snprintf(val, sizeof(val), "%.0f/%.0f", d.maxInKw, d.maxOutKw);
    drawDetailCardBody(163, 106, "kW", val, d.hasBmu ? COL_TEXT_MAIN : COL_TEXT_DIM, "CHG IN / DISCH OUT",
                       d.hasBmu ? map(constrain((int)d.maxOutKw, 0, 70), 0, 70, 0, 100) : 0);
  }

  int k5 = d.hasBmu ? (d.cellDiffMv * 100 + d.batFanPct) : -1;
  if (k5 != prevCard5) {
    prevCard5 = k5;
    char val[14], sub[22];
    uint16_t col = COL_GREEN;
    if (!d.hasBmu) { strcpy(val, "--"); strcpy(sub, "FAN --%"); col = COL_TEXT_DIM; }
    else {
      snprintf(val, sizeof(val), "%d mV", d.cellDiffMv);
      snprintf(sub, sizeof(sub), "FAN %d%% | %d/%dC", d.batFanPct, d.hvTempMaxC, d.hvTempMinC);
      if (d.cellDiffMv >= 40) col = COL_RED;
      else if (d.cellDiffMv >= 25) col = COL_AMBER;
    }
    drawDetailCardBody(6, 172, "mV", val, col, sub, d.hasBmu ? map(constrain(d.cellDiffMv, 0, 60), 0, 60, 0, 100) : 0);
  }

  int k6 = d.hasObc ? ((int)d.chgCount200V * 1000 + d.chgCount100V) : -1;
  if (k6 != prevCard6) {
    prevCard6 = k6;
    char val[14], sub[24];
    if (!d.hasObc) { strcpy(val, "--"); strcpy(sub, "OBC 0x765 WAIT"); }
    else {
      snprintf(val, sizeof(val), "%ux", d.chgCount200V);
      snprintf(sub, sizeof(sub), "220V:%u | 100V:%u", d.chgCount200V, d.chgCount100V);
    }
    drawDetailCardBody(163, 172, "COUNT", val, d.hasObc ? COL_BLUE : COL_TEXT_DIM, sub, -1);
  }
}

// ============================================================================
// Page 4 Updater: 80-CELL VOLTAGE BAR CHART (C01-40 / C41-80)
// ============================================================================
void updateCellsPage(const ObdData& d) {
  if (prevCellsDrawMs != 0 && (millis() - prevCellsDrawMs < 900)) return;
  prevCellsDrawMs = millis();

  // Top summary banner
  tft.fillRoundRect(7, 25, 306, 18, 3, COL_CARD);
  if (!d.hasCells) {
    tft.setTextDatum(MC_DATUM);
    tft.setTextColor(COL_TEXT_DIM, COL_CARD);
    tft.drawString("READING 80 CELLS (BMU 0x761 2102)...", 160, 34, 1);
    return;
  }

  char bL[20], bM[18], bR[20];
  snprintf(bL, sizeof(bL), "MAX %.3f(#%d)", d.cellMaxV, d.cellMaxId);
  snprintf(bM, sizeof(bM), "AVG %.3fV", d.cellAvgV);
  snprintf(bR, sizeof(bR), "MIN %.3f(#%d)", d.cellMinV, d.cellMinId);

  tft.setTextDatum(ML_DATUM); tft.setTextColor(COL_CYAN, COL_CARD);  tft.drawString(bL, 10, 34, 1);
  tft.setTextDatum(MC_DATUM); tft.setTextColor(COL_TEXT_MAIN, COL_CARD); tft.drawString(bM, 165, 34, 1);
  tft.setTextDatum(MR_DATUM); tft.setTextColor(d.cellDiffMv >= 40 ? COL_RED : COL_AMBER, COL_CARD); tft.drawString(bR, 310, 34, 1);

  float vMinScale = floorf((d.cellMinV - 0.012f) * 100.0f) / 100.0f;
  float vMaxScale = ceilf((d.cellMaxV + 0.012f) * 100.0f) / 100.0f;
  float span = max(0.03f, vMaxScale - vMinScale);

  auto drawRow = [&](int startIdx, int yTop, const char* label) {
    tft.fillRect(8, yTop + 2, 304, 78, COL_CARD);

    tft.setTextDatum(TL_DATUM);
    tft.setTextColor(COL_CYAN, COL_CARD);
    tft.drawString(label, 10, yTop + 4, 1);

    char sHi[8], sLo[8];
    snprintf(sHi, sizeof(sHi), "%.2f", vMaxScale);
    snprintf(sLo, sizeof(sLo), "%.2f", vMinScale);
    tft.setTextColor(COL_TEXT_DIM, COL_CARD);
    tft.drawString(sHi, 10, yTop + 16, 1);
    tft.drawString(sLo, 10, yTop + 68, 1);

    const int plotX = 38;
    const int plotY = yTop + 12;
    const int plotH = 62;

    // Average reference dashed line
    int avgY = plotY + plotH - (int)roundf(((d.cellAvgV - vMinScale) / span) * plotH);
    avgY = constrain(avgY, plotY, plotY + plotH);
    for (int lx = plotX; lx < 308; lx += 6) {
      tft.drawFastHLine(lx, avgY, 3, 0x5AEB);
    }

    for (int i = 0; i < 40; i++) {
      int ci = startIdx + i;
      float v = d.cellMv[ci] / 1000.0f;
      if (v < 1.5f) continue;
      float ratio = constrain((v - vMinScale) / span, 0.05f, 1.0f);
      int bh = max(3, (int)roundf(ratio * plotH));
      int bx = plotX + (i * 270) / 40;
      int by = plotY + plotH - bh;

      uint16_t col = COL_GREEN;
      if (ci + 1 == d.cellMaxId) col = COL_CYAN;
      else if (ci + 1 == d.cellMinId) col = COL_AMBER;
      else if (d.cellMaxV - v > 0.030f) col = COL_RED;

      tft.fillRect(bx, by, 5, bh, col);
    }
  };

  drawRow(0,  49,  "C01-40");
  drawRow(40, 136, "C41-80");

  // Footer
  tft.fillRect(0, 222, 320, 18, COL_BG);
  char ft[42];
  snprintf(ft, sizeof(ft), "DIFF: %d mV | PACK: %.1fV", d.cellDiffMv, d.hvPackV);
  tft.setTextDatum(ML_DATUM);
  tft.setTextColor(d.cellDiffMv >= 40 ? COL_RED : (d.cellDiffMv >= 25 ? COL_AMBER : COL_GREEN), COL_BG);
  tft.drawString(ft, 8, 231, 1);

  tft.setTextDatum(MR_DATUM);
  tft.setTextColor(COL_TEXT_DIM, COL_BG);
  tft.drawString("BMU 0x761 2102", 312, 231, 1);
}

// ============================================================================
// Page 5 Updater: S-AWC & CHASSIS (Gear/Regen, 2D G-Force, 4W Speed, Steer, Brake)
// ============================================================================
void updateChassisPage(const ObdData& d) {
  // 1. ODO & SVC Strip
  int odoKey = d.hasOdo ? ((int)(d.odoKm % 100000) * 100 + d.svcMonths) : -1;
  if (odoKey != prevTopBarVal) {
    prevTopBarVal = odoKey;
    tft.fillRoundRect(7, 25, 306, 18, 3, COL_CARD);
    char oBuf[24], sBuf[24];
    if (d.hasOdo) snprintf(oBuf, sizeof(oBuf), "ODO %lu km", (unsigned long)d.odoKm);
    else          strcpy(oBuf, "ODO -- km");
    if (d.svcKm > 0 || d.svcMonths > 0) snprintf(sBuf, sizeof(sBuf), "SVC %lukm / %um", (unsigned long)d.svcKm, d.svcMonths);
    else                                strcpy(sBuf, "S-AWC 0x7B6 / 0x7E2");

    tft.setTextDatum(ML_DATUM); tft.setTextColor(COL_TEXT_MAIN, COL_CARD); tft.drawString(oBuf, 12, 34, 1);
    tft.setTextDatum(MR_DATUM); tft.setTextColor(COL_CYAN, COL_CARD);      tft.drawString(sBuf, 308, 34, 1);
  }

  // 2. Left Panel: GEAR + REGEN B0-B5 + S-AWC 4WD Mode
  int gearKey = (d.hasGear ? (d.gearChar * 10 + d.regenB) : -1) * 10 + (d.hasChassis ? d.awcMode : 9);
  if (gearKey != prevCard1) {
    prevCard1 = gearKey;
    tft.fillRect(10, 64, 92, 102, COL_CARD);

    char gTxt[10];
    if (d.hasGear) snprintf(gTxt, sizeof(gTxt), "%c-B%u", d.gearChar, d.regenB);
    else           strcpy(gTxt, "--");
    tft.setTextDatum(MC_DATUM);
    tft.setTextColor(d.gearChar == 'R' ? COL_RED : (d.hasGear ? COL_CYAN : COL_TEXT_DIM), COL_CARD);
    tft.drawString(gTxt, 56, 84, 4);

    // 6-bar visual Regen meter (B0..B5)
    for (int b = 0; b <= 5; b++) {
      int bx = 13 + b * 14;
      bool active = d.hasGear && (b <= d.regenB) && (d.regenB > 0);
      uint16_t col = active ? (b >= 4 ? COL_CYAN : COL_GREEN) : COL_BAR_BG;
      tft.fillRoundRect(bx, 108, 11, 14, 2, col);
      char nb[3]; snprintf(nb, sizeof(nb), "%d", b);
      tft.setTextColor(active ? TFT_BLACK : COL_TEXT_DIM, col);
      tft.drawString(nb, bx + 5, 115, 1);
    }

    // S-AWC 4WD badge
    uint16_t aCol = d.hasChassis ? awcModeColor(d.awcMode) : COL_TEXT_DIM;
    tft.fillRoundRect(13, 132, 86, 32, 5, COL_SUB_CARD);
    tft.drawRoundRect(13, 132, 86, 32, 5, aCol);
    tft.setTextColor(COL_TEXT_DIM, COL_SUB_CARD);
    tft.drawString("S-AWC 4WD", 56, 141, 1);
    tft.setTextColor(aCol, COL_SUB_CARD);
    tft.drawString(d.hasChassis ? awcModeName(d.awcMode) : "--", 56, 155, 2);
  }

  // 3. Center Panel: Flicker-Free 2D G-Force Radar via radarSprite (84x84)
  int gKey = d.hasChassis ? ((int)roundf(d.latG * 100) * 1000 + (int)roundf(d.longG * 100)) : -99999;
  if (gKey != prevCard2) {
    prevCard2 = gKey;
    radarSprite.fillSprite(COL_CARD);
    const int cx = 42, cy = 42, r = 36;
    radarSprite.drawCircle(cx, cy, r, 0x31E9);
    radarSprite.drawCircle(cx, cy, r / 2, 0x2967);
    radarSprite.drawFastHLine(cx - r, cy, r * 2, 0x2967);
    radarSprite.drawFastVLine(cx, cy - r, r * 2, 0x2967);

    if (d.hasChassis) {
      int dx = (int)roundf(constrain(d.latG,  -1.0f, 1.0f) * (r - 4));
      int dy = -(int)roundf(constrain(d.longG, -1.0f, 1.0f) * (r - 4));
      float mag = sqrtf(d.latG * d.latG + d.longG * d.longG);
      uint16_t gCol = (mag >= 0.65f) ? COL_RED : (mag >= 0.35f ? COL_AMBER : COL_CYAN);
      radarSprite.drawLine(cx, cy, cx + dx, cy + dy, gCol);
      radarSprite.fillCircle(cx + dx, cy + dy, 4, gCol);
      radarSprite.drawCircle(cx + dx, cy + dy, 4, COL_TEXT_MAIN);
    }
    radarSprite.pushSprite(118, 66);

    tft.fillRect(114, 154, 92, 13, COL_CARD);
    tft.setTextDatum(MC_DATUM);
    tft.setTextColor(d.hasChassis ? COL_TEXT_MAIN : COL_TEXT_DIM, COL_CARD);
    char gBuf[20];
    if (d.hasChassis) snprintf(gBuf, sizeof(gBuf), "X%+.2f Y%+.2f", d.latG, d.longG);
    else              strcpy(gBuf, "NO G-DATA");
    tft.drawString(gBuf, 160, 160, 1);
  }

  // 4. Right Panel: 4-Wheel Speeds (FL / FR / RL / RR)
  int wKey = d.hasWheelSpd ? (d.wFL * 1000000 + d.wFR * 10000 + d.wRL * 100 + d.wRR) : -1;
  if (wKey != prevCard3) {
    prevCard3 = wKey;
    auto drawWheelVal = [&](int x, int y, const char* lbl, int v, uint8_t datum) {
      tft.fillRect(datum == TR_DATUM ? x - 24 : x, y, 25, 22, COL_CARD);
      tft.setTextDatum(datum);
      tft.setTextColor(COL_TEXT_DIM, COL_CARD);
      tft.drawString(lbl, x, y, 1);
      char nb[6];
      if (d.hasWheelSpd) snprintf(nb, sizeof(nb), "%d", v);
      else               strcpy(nb, "--");
      tft.setTextColor(d.hasWheelSpd ? COL_TEXT_MAIN : COL_TEXT_DIM, COL_CARD);
      tft.drawString(nb, x, y + 9, 2);
    };
    drawWheelVal(240, 76,  "FL", d.wFL, TR_DATUM);
    drawWheelVal(288, 76,  "FR", d.wFR, TL_DATUM);
    drawWheelVal(240, 124, "RL", d.wRL, TR_DATUM);
    drawWheelVal(288, 124, "RR", d.wRR, TL_DATUM);

    tft.fillRect(220, 154, 88, 13, COL_CARD);
    tft.setTextDatum(MC_DATUM);
    tft.setTextColor(d.hasWheelSpd ? COL_GREEN : COL_TEXT_DIM, COL_CARD);
    tft.drawString(d.hasWheelSpd ? "4WD SYNC OK" : "WAIT 0x7B6", 264, 160, 1);
  }

  // 5. Bottom Left: STEERING ANGLE + Center-Zero Bar
  int stKey = d.hasChassis ? (int)roundf(d.steerDeg * 10.0f) : -99999;
  if (stKey != prevCard4) {
    prevCard4 = stKey;
    char buf[16];
    if (!d.hasChassis) strcpy(buf, "--.-");
    else {
      char dir = (d.steerDeg < -1.0f) ? 'L' : (d.steerDeg > 1.0f ? 'R' : 'C');
      snprintf(buf, sizeof(buf), "%c %.1f", dir, fabsf(d.steerDeg));
    }
    drawSmallValue(14, 194, 135, buf, d.hasChassis ? COL_TEXT_MAIN : COL_TEXT_DIM, 4);

    tft.fillRoundRect(14, 223, 135, 6, 3, COL_BAR_BG);
    tft.fillRect(81, 221, 2, 10, 0x5AEB);
    if (d.hasChassis) {
      float frac = constrain(d.steerDeg / 180.0f, -1.0f, 1.0f);
      int px = (int)roundf(frac * 64.0f);
      if (px > 0)      tft.fillRoundRect(82, 223, px, 6, 2, COL_CYAN);
      else if (px < 0) tft.fillRoundRect(81 + px, 223, -px, 6, 2, COL_CYAN);
    }
  }

  // 6. Bottom Right: BRAKE PRESSURE (bar) + BRK & PKB Pills
  int brkKey = (d.hasBrakeP ? d.brakeBar : -1) * 10 + (d.brakeSwitch ? 2 : 0) + (d.pkbSwitch ? 1 : 0);
  if (brkKey != prevCard5) {
    prevCard5 = brkKey;
    bool brkOn = d.brakeSwitch || (d.hasBrakeP && d.brakeBar > 2);
    char bTxt[10];
    if (d.hasBrakeP) snprintf(bTxt, sizeof(bTxt), "%d", d.brakeBar);
    else             strcpy(bTxt, "--");

    tft.fillRect(170, 193, 62, 26, COL_CARD);
    tft.setTextDatum(ML_DATUM);
    tft.setTextColor(brkOn ? COL_RED : (d.hasBrakeP ? COL_TEXT_MAIN : COL_TEXT_DIM), COL_CARD);
    tft.drawString(bTxt, 173, 206, 4);

    // BRK Pill
    tft.fillRoundRect(236, 196, 34, 18, 4, brkOn ? COL_RED : COL_BAR_BG);
    tft.setTextDatum(MC_DATUM);
    tft.setTextColor(brkOn ? COL_TEXT_MAIN : COL_TEXT_DIM, brkOn ? COL_RED : COL_BAR_BG);
    tft.drawString("BRK", 253, 205, 1);

    // PKB Pill
    tft.fillRoundRect(274, 196, 34, 18, 4, d.pkbSwitch ? COL_AMBER : COL_BAR_BG);
    tft.setTextColor(d.pkbSwitch ? TFT_BLACK : COL_TEXT_DIM, d.pkbSwitch ? COL_AMBER : COL_BAR_BG);
    tft.drawString("PKB", 291, 205, 1);

    int pct = d.hasBrakeP ? map(constrain(d.brakeBar, 0, 60), 0, 60, 0, 100) : 0;
    drawProgressBar(171, 223, 135, 6, pct, brkOn ? COL_RED : COL_GREEN);
  }
}

void updateDashboard(const ObdData& d) {
  drawHeaderBar(d);
  if      (gView == VIEW_DRIVE)   updateDrivePage(d);
  else if (gView == VIEW_BATT)    updateBattPage(d);
  else if (gView == VIEW_DETAIL)  updateDetailPage(d);
  else if (gView == VIEW_CELLS)   updateCellsPage(d);
  else if (gView == VIEW_CHASSIS) updateChassisPage(d);

  bool overheat = (d.hasHvTemp && d.hvTempMaxC >= gCfg.warnHvTempC) ||
                  (d.hasMotorTemp && max(d.fMotTempC, d.rMotTempC) >= gCfg.warnMotTempC);
  bool highRpm  = d.hasRpm && d.rpm >= gCfg.warnRpm;
  bool overSpd  = (gCfg.warnSpeedKmh > 0) && d.hasSpeed && d.speedKmh >= gCfg.warnSpeedKmh;
  if (gCfg.ledAlertEnable && (overheat || highRpm || overSpd)) {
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
  tft.drawString("OUTLANDER PHEV - CFG v" FW_VERSION, 160, 13, 2);

  auto drawBtn = [](int x, int y, int w, int h, const char* label, uint16_t bg, uint16_t border = COL_CARD_BORDER) {
    tft.fillRoundRect(x, y, w, h, 7, bg);
    tft.drawRoundRect(x, y, w, h, 7, border);
    tft.setTextDatum(MC_DATUM);
    tft.setTextColor(COL_TEXT_MAIN, bg);
    tft.drawString(label, x + w / 2, y + h / 2, 2);
  };

  // Row 1: Display rotation & color invert (side by side)
  drawBtn(12,  32, 144, 34, gRotation == 1 ? "ROT: NORMAL" : "ROT: FLIP180", COL_CARD);
  drawBtn(164, 32, 144, 34, gInvertColor   ? "INVERT: ON"  : "INVERT: OFF",  COL_CARD);

  // Row 2: Web Browser Config & Wi-Fi OTA Portal
  drawBtn(12,  72, 296, 34, "WEB CONFIG / WIFI OTA", 0x0326, COL_CYAN);

  // Row 3: Rescan ELM327
  drawBtn(12, 112, 296, 34, "RESCAN / RECONNECT ELM327", 0x1A68);

  // Row 4: OBD Raw Diagnostics
  drawBtn(12, 152, 296, 34, "OBD RAW DIAGNOSTICS", 0x4208);

  // Row 5: Back
  drawBtn(12, 194, 296, 36, "BACK TO DASHBOARD", 0x04A3);
}

void drawDiagScreen(const ObdData& d) {
  tft.fillScreen(COL_BG);
  tft.fillRect(0, 0, 320, 24, COL_HEADER);
  tft.setTextDatum(ML_DATUM);
  tft.setTextColor(COL_CYAN, COL_HEADER);
  tft.drawString("OBD RAW DIAG v" FW_VERSION " (Tap Back)", 8, 12, 2);

  int y = 28;
  auto row = [&](const char* k, const char* v, uint16_t vc) {
    tft.setTextDatum(TL_DATUM);
    tft.setTextColor(COL_AMBER, COL_BG);
    tft.drawString(k, 8, y, 2);
    tft.setTextColor(vc, COL_BG);
    tft.drawString(v, 78, y, 2);
    y += 21;
  };

  row("STATUS:", d.btStatus, d.btState == BT_CONNECTED ? COL_GREEN : COL_RED);
  row("BT:",     d.diagBtName, COL_CYAN);
  row("ELM:",    d.diagElmVer, COL_TEXT_MAIN);
  row("PROTO:",  d.diagProto, COL_CYAN);
  row("12V:",    d.diagAtrv, COL_GREEN);
  row("STD:",    d.diagStd, COL_TEXT_MAIN);

  char bmuHdr[20];
  snprintf(bmuHdr, sizeof(bmuHdr), "BMU(%d):", d.diagBmuBytes);
  row(bmuHdr, d.diagBmu, d.diagBmuBytes >= 2 ? COL_GREEN : COL_RED);

  char cBuf[40];
  snprintf(cBuf, sizeof(cBuf), "5B:%.12s | 80C:%d", d.diag5B, d.diagCellCount);
  row("EXT:", cBuf, d.hasStdSoc ? COL_GREEN : COL_TEXT_DIM);

  const char* mStr = (gCustomEcuMode == 0) ? "M0" : (gCustomEcuMode == 1 ? "M1" : "M2");
  char linkBuf[44];
#ifdef USE_BLE_OBD
  snprintf(linkBuf, sizeof(linkBuf), "%s RX:%lu W%d >:%s %s",
           gBleSvcTag,
           (unsigned long)gBleRxBytes,
           gBleWriteResp ? 1 : 0,
           gElmSawPrompt ? "Y" : "N",
           mStr);
#else
  snprintf(linkBuf, sizeof(linkBuf), "EOL:%s | >:%s | %s",
           (gElmEol[1] == '\n') ? "CRLF" : "CR",
           gElmSawPrompt ? "Y" : "N",
           mStr);
#endif
  row("LINK:", linkBuf, gElmSawPrompt ? COL_GREEN : COL_RED);

  tft.setTextDatum(BC_DATUM);
  tft.setTextColor(COL_TEXT_DIM, COL_BG);
  tft.drawString("Tap screen to return | CFG->RESCAN to re-pair", 160, 237, 1);
}

// ============================================================================
// Input Handling (5-Page Cycle)
// ============================================================================
void applyDisplayConfig() {
  tft.setRotation(gRotation);
  tft.invertDisplay(gInvertColor);
  ts.setRotation(gRotation);
  applyBacklightPct(gCfg.brightness);
}

void nextMainPage() {
  gLastMainPage = (gLastMainPage + 1) % 5; // Cycles P1 -> P2 -> P3 -> P4 -> P5 -> P1
  gView = gLastMainPage;
  gCfg.startPage = gLastMainPage;
  prefs.putUChar("page", gLastMainPage);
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
    if (ty >= 30 && ty <= 68) {
      if (tx < 160) {
        gRotation = (gRotation == 1) ? 3 : 1;
        gCfg.rotation = gRotation;
        prefs.putUChar("rot", gRotation);
      } else {
        gInvertColor = !gInvertColor;
        gCfg.invertColor = gInvertColor;
        prefs.putBool("inv", gInvertColor);
      }
      applyDisplayConfig();
      drawSettingsScreen();
    } else if (ty >= 70 && ty <= 108) {
      // Reboot into isolated Web Config & Wi-Fi OTA mode (frees 100% RAM from Bluetooth stack)
      tft.fillScreen(COL_BG);
      tft.setTextDatum(MC_DATUM);
      tft.setTextColor(COL_CYAN, COL_BG);
      tft.drawString("Entering Web Config & OTA...", 160, 120, 2);
      prefs.putBool("ota_req", true);
      delay(200);
      ESP.restart();
    } else if (ty >= 110 && ty <= 148) {
      gDemoMode = false;
      gCfg.demoMode = false;
      prefs.putBool("demo", false);
      gForceReconnect = true;
      gView = gLastMainPage;
      drawStaticDashboard();
    } else if (ty >= 150 && ty <= 188) {
      gView = VIEW_DIAG;
      drawDiagScreen(readObdSnapshot());
    } else if (ty >= 192) {
      gView = gLastMainPage;
      drawStaticDashboard();
    }
    return;
  }

  if (ty <= 40 && tx >= 174 && tx < 228) {
    nextMainPage();
  } else if (ty <= 40 && tx >= 228 && tx < 276) {
    gDemoMode = !gDemoMode;
    gCfg.demoMode = gDemoMode;
    prefs.putBool("demo", gDemoMode);
    invalidateCache();
  } else if (ty <= 40 && tx >= 276) {
    gView = VIEW_SETTINGS;
    drawSettingsScreen();
  } else if (ty > 44) {
    nextMainPage();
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
    gCfg.invertColor = gInvertColor;
    prefs.putBool("inv", gInvertColor);
    applyDisplayConfig();
    if (gView == VIEW_SETTINGS) drawSettingsScreen();
    else if (gView == VIEW_DIAG) drawDiagScreen(readObdSnapshot());
    else drawStaticDashboard();
  } else if (!pressed && wasPressed) {
    wasPressed = false;
    if (!longHandled && (millis() - pressStartMs > 50)) {
      gDemoMode = !gDemoMode;
      gCfg.demoMode = gDemoMode;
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
  Serial.println("\n=== Mitsubishi Outlander PHEV (TH GG3W) CYD Gauge v" FW_VERSION " ===");

  pinMode(BOOT_BTN_PIN, INPUT_PULLUP);
  pinMode(RGB_R_PIN, OUTPUT);
  pinMode(RGB_G_PIN, OUTPUT);
  pinMode(RGB_B_PIN, OUTPUT);
  setRgbLed(false, false, false);

  prefs.begin("cyd_ophev", false);
  loadAppConfig(prefs, gCfg);
  gRotation     = gCfg.rotation;
  gInvertColor  = gCfg.invertColor;
  gDemoMode     = gCfg.demoMode;
  gLastMainPage = gCfg.startPage;
  if (gLastMainPage > VIEW_CHASSIS) gLastMainPage = VIEW_DRIVE;
  gView = gLastMainPage;

  tft.init();
  initBacklightPwm(gCfg.brightness);
  applyDisplayConfig();

  touchSPI.begin(XPT2046_CLK, XPT2046_MISO, XPT2046_MOSI, XPT2046_CS);
  ts.begin(touchSPI);
  ts.setRotation(gRotation);

  // Reboot-isolated Web Config & Wi-Fi OTA mode (runs BEFORE Bluetooth/sprites to guarantee full TLS RAM)
  if (prefs.getBool("ota_req", false) || digitalRead(BOOT_BTN_PIN) == LOW) {
    OtaManager::runOtaBootMode(tft, ts, prefs, gCfg, BOOT_BTN_PIN);
  }

  bigSprite.setColorDepth(16);
  bigSprite.createSprite(142, 46);
  smallSprite.setColorDepth(16);
  smallSprite.createSprite(135, 24);
  radarSprite.setColorDepth(16);
  radarSprite.createSprite(84, 84);

  tft.fillScreen(COL_BG);
  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(COL_RED, COL_BG);
  tft.drawString("MITSUBISHI", 160, 72, 4);
  tft.setTextColor(COL_CYAN, COL_BG);
  tft.drawString("OUTLANDER PHEV", 160, 106, 4);
  tft.setTextColor(COL_TEXT_DIM, COL_BG);
#ifdef USE_BLE_OBD
  tft.drawString("Thailand GG3W 2.4L (v" FW_VERSION " BLE)", 160, 138, 2);
#else
  tft.drawString("Thailand GG3W 2.4L (v" FW_VERSION " BT)", 160, 138, 2);
#endif
  tft.setTextColor(COL_GREEN, COL_BG);
  tft.drawString("DRIVE | BATT | DETAIL | 80C | S-AWC", 160, 168, 1);
  delay(1500);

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
  } else if (gView <= VIEW_CHASSIS) {
    if (millis() - lastFrameMs >= 80) {
      lastFrameMs = millis();
      ObdData snap = gDemoMode ? generateDemoData() : readObdSnapshot();
      updateDashboard(snap);
    }
  }
  delay(10);
}
