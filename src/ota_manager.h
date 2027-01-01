#pragma once

#include <Arduino.h>
#include <TFT_eSPI.h>
#include <XPT2046_Touchscreen.h>
#include <Preferences.h>
#include <WiFi.h>
#include <WebServer.h>
#include <HTTPClient.h>
#include <WiFiClientSecure.h>
#include <Update.h>
#include "app_config.h"

#ifndef FW_VERSION
#define FW_VERSION "4.2.0"
#endif

#ifndef OTA_REPO_RAW_BASE
#define OTA_REPO_RAW_BASE "https://raw.githubusercontent.com/nisitmatrixsoft/cyd-obd2-dashboard/main/firmware"
#endif

#ifndef OTA_BIN_NAME
#define OTA_BIN_NAME "obd2_cyd_ili9341_ota.bin"
#endif

#ifndef BOARD_VARIANT
#define BOARD_VARIANT "CYD-ILI9341"
#endif

namespace OtaManager {

static const uint16_t C_BG     = 0x0841;
static const uint16_t C_HDR    = 0x10A3;
static const uint16_t C_CARD   = 0x10C4;
static const uint16_t C_BORDER = 0x2987;
static const uint16_t C_WHITE  = 0xFFFF;
static const uint16_t C_DIM    = 0x8C71;
static const uint16_t C_CYAN   = 0x07FF;
static const uint16_t C_GREEN  = 0x07E8;
static const uint16_t C_AMBER  = 0xFD20;
static const uint16_t C_RED    = 0xF862;
static const uint16_t C_BAR_BG = 0x2125;

static TFT_eSPI*            gTft = nullptr;
static XPT2046_Touchscreen* gTs  = nullptr;
static Preferences*         gMainPrefs = nullptr;
static AppConfig*           gCfg = nullptr;
static WebServer            gServer(80);
static String               gWifiSsid;
static String               gWifiPass;
static String               gGhToken;
static String               gLastMsg = "Ready";
static String               gActiveTab = "cfg";
static bool                 gTriggerGithubCheck = false;
static bool                 gUploadOk = false;
static String               gUploadErr = "";
static size_t               gUploadTotal = 0;

// Extract simple JSON string value: "key": "value"
static String extractJsonString(const String& json, const char* key) {
  String needle = String("\"") + key + "\"";
  int k = json.indexOf(needle);
  if (k < 0) return "";
  int colon = json.indexOf(':', k + needle.length());
  if (colon < 0) return "";
  int q1 = json.indexOf('"', colon + 1);
  if (q1 < 0) return "";
  int q2 = json.indexOf('"', q1 + 1);
  if (q2 < 0) return "";
  return json.substring(q1 + 1, q2);
}

static void applyDisplayLive() {
  if (!gTft || !gTs || !gCfg) return;
  gTft->setRotation(gCfg->rotation);
  gTft->invertDisplay(gCfg->invertColor);
  gTs->setRotation(gCfg->rotation);
  applyBacklightPct(gCfg->brightness);
}

static void drawProgress(int pct, const char* line1, const char* line2 = "") {
  if (!gTft) return;
  pct = constrain(pct, 0, 100);
  gTft->fillRect(10, 74, 300, 62, C_CARD);
  gTft->setTextDatum(MC_DATUM);
  gTft->setTextColor(C_CYAN, C_CARD);
  gTft->drawString(line1, 160, 88, 2);

  if (line2 && line2[0]) {
    gTft->setTextColor(C_DIM, C_CARD);
    gTft->drawString(line2, 160, 106, 1);
  }

  gTft->fillRoundRect(20, 117, 280, 12, 4, C_BAR_BG);
  int fw = (280 * pct) / 100;
  if (fw > 0) gTft->fillRoundRect(20, 117, fw, 12, 4, C_GREEN);

  char pbuf[8];
  snprintf(pbuf, sizeof(pbuf), "%d%%", pct);
  gTft->setTextColor(C_WHITE, C_CARD);
  gTft->drawString(pbuf, 160, 123, 1);
}

static void drawOtaPortalScreen(const String& statusMsg, uint16_t statusCol = C_AMBER) {
  if (!gTft) return;
  gTft->fillScreen(C_BG);
  gTft->fillRect(0, 0, 320, 26, C_HDR);
  gTft->setTextDatum(MC_DATUM);
  gTft->setTextColor(C_CYAN, C_HDR);
  gTft->drawString("WEB CONFIG & WIFI OTA  v" FW_VERSION, 160, 13, 2);

  // Info Card
  gTft->fillRoundRect(8, 32, 304, 150, 7, C_CARD);
  gTft->drawRoundRect(8, 32, 304, 150, 7, C_BORDER);

  gTft->setTextDatum(TL_DATUM);
  gTft->setTextColor(C_DIM, C_CARD);
  gTft->drawString("Status:", 16, 40, 2);
  gTft->setTextColor(statusCol, C_CARD);
  gTft->drawString(statusMsg.substring(0, 28), 72, 40, 2);

  gTft->drawFastHLine(16, 63, 288, C_BORDER);

  // AP Info
  gTft->setTextColor(C_AMBER, C_CARD);
  gTft->drawString("1) Phone Wi-Fi: OUTLANDER-OTA", 16, 70, 2);
  gTft->setTextColor(C_WHITE, C_CARD);
  gTft->drawString("   Pass: 12345678", 16, 90, 2);
  gTft->setTextColor(C_CYAN, C_CARD);
  gTft->drawString("2) Browser: http://192.168.4.1", 16, 112, 2);

  gTft->drawFastHLine(16, 135, 288, C_BORDER);

  // STA Info
  gTft->setTextColor(C_DIM, C_CARD);
  if (WiFi.status() == WL_CONNECTED) {
    String ipLine = "LAN: http://" + WiFi.localIP().toString();
    gTft->setTextColor(C_GREEN, C_CARD);
    gTft->drawString(ipLine, 16, 143, 2);
  } else if (gWifiSsid.length() > 0) {
    gTft->drawString("Wi-Fi: " + gWifiSsid.substring(0, 22), 16, 143, 2);
  } else {
    gTft->drawString("Config Display / Car / ELM / OTA", 16, 143, 2);
  }

  gTft->setTextColor(C_DIM, C_CARD);
  if (gCfg) {
    char cfgSum[44];
    snprintf(cfgSum, sizeof(cfgSum), "BL:%d%% | %.1fAh | %.1fkm/kWh | %s",
             gCfg->brightness, gCfg->nominalAh, gCfg->kmPerKwh, gCfg->demoMode ? "DEMO" : "LIVE");
    gTft->drawString(cfgSum, 16, 165, 1);
  }

  // Bottom touch buttons
  gTft->fillRoundRect(8, 190, 148, 42, 7, 0x1A68);
  gTft->drawRoundRect(8, 190, 148, 42, 7, C_CYAN);
  gTft->setTextDatum(MC_DATUM);
  gTft->setTextColor(C_WHITE, 0x1A68);
  gTft->drawString("CHECK GITHUB", 82, 211, 2);

  gTft->fillRoundRect(164, 190, 148, 42, 7, 0x04A3);
  gTft->drawRoundRect(164, 190, 148, 42, 7, C_GREEN);
  gTft->setTextColor(C_WHITE, 0x04A3);
  gTft->drawString("EXIT TO OBD2", 238, 211, 2);
}

static bool connectSavedWifi(uint32_t timeoutMs = 10000) {
  if (gWifiSsid.length() == 0) return false;
  if (WiFi.status() == WL_CONNECTED) return true;

  drawOtaPortalScreen("Connecting Wi-Fi...", C_CYAN);
  drawProgress(5, "Connecting Wi-Fi...", gWifiSsid.c_str());

  WiFi.begin(gWifiSsid.c_str(), gWifiPass.c_str());
  uint32_t t0 = millis();
  while (WiFi.status() != WL_CONNECTED && (millis() - t0) < timeoutMs) {
    gServer.handleClient();
    delay(100);
  }
  return WiFi.status() == WL_CONNECTED;
}

static bool performGithubAutoUpdate(bool forceFlash = false) {
  if (gWifiSsid.length() == 0) {
    gLastMsg = "Set Wi-Fi in Web Portal first";
    drawOtaPortalScreen(gLastMsg, C_AMBER);
    return false;
  }

  if (!connectSavedWifi(11000)) {
    gLastMsg = "Wi-Fi failed (use 2.4GHz)";
    drawOtaPortalScreen(gLastMsg, C_RED);
    return false;
  }

  drawOtaPortalScreen("Checking GitHub...", C_CYAN);
  drawProgress(10, "Checking GitHub...", "version.json");

  WiFiClientSecure client;
  client.setInsecure(); // Skip root CA pinning to save Flash & avoid CA expiry

  HTTPClient http;
  String verUrl = String(OTA_REPO_RAW_BASE) + "/version.json";
  http.setFollowRedirects(HTTPC_STRICT_FOLLOW_REDIRECTS);
  http.setTimeout(12000);
  if (!http.begin(client, verUrl)) {
    gLastMsg = "HTTPS begin failed";
    drawOtaPortalScreen(gLastMsg, C_RED);
    return false;
  }
  if (gGhToken.length() > 0) {
    http.addHeader("Authorization", "Bearer " + gGhToken);
  }
  http.addHeader("Cache-Control", "no-cache");

  int code = http.GET();
  if (code != 200) {
    http.end();
    if (code == 404 || code == 401 || code == 403) {
      gLastMsg = String("HTTP ") + code + " (Need Token/Public)";
    } else {
      gLastMsg = String("GitHub HTTP Error: ") + code;
    }
    drawOtaPortalScreen(gLastMsg, C_AMBER);
    return false;
  }

  String body = http.getString();
  http.end();

  String remoteVer = extractJsonString(body, "version");
  if (remoteVer.length() == 0) {
    gLastMsg = "Invalid version.json";
    drawOtaPortalScreen(gLastMsg, C_RED);
    return false;
  }

  if (!forceFlash && remoteVer == FW_VERSION) {
    gLastMsg = "Up to date (v" + remoteVer + ")";
    drawOtaPortalScreen(gLastMsg, C_GREEN);
    return false;
  }

  // Newer version found -> Stream OTA binary directly to alternate flash slot
  String binUrl = String(OTA_REPO_RAW_BASE) + "/" + OTA_BIN_NAME;
  String hdrMsg = "Updating -> v" + remoteVer;
  drawProgress(15, hdrMsg.c_str(), OTA_BIN_NAME);

  HTTPClient httpBin;
  httpBin.setFollowRedirects(HTTPC_STRICT_FOLLOW_REDIRECTS);
  httpBin.setTimeout(25000);
  if (!httpBin.begin(client, binUrl)) {
    gLastMsg = "Firmware URL failed";
    drawOtaPortalScreen(gLastMsg, C_RED);
    return false;
  }
  if (gGhToken.length() > 0) {
    httpBin.addHeader("Authorization", "Bearer " + gGhToken);
  }

  int binCode = httpBin.GET();
  if (binCode != 200) {
    httpBin.end();
    gLastMsg = String("Bin HTTP Error: ") + binCode;
    drawOtaPortalScreen(gLastMsg, C_RED);
    return false;
  }

  int contentLen = httpBin.getSize();
  if (contentLen <= 100000) {
    httpBin.end();
    gLastMsg = "Invalid bin size";
    drawOtaPortalScreen(gLastMsg, C_RED);
    return false;
  }

  if (!Update.begin((size_t)contentLen, U_FLASH)) {
    httpBin.end();
    gLastMsg = "Update.begin failed";
    drawOtaPortalScreen(gLastMsg, C_RED);
    return false;
  }

  WiFiClient* stream = httpBin.getStreamPtr();
  uint8_t buff[2048];
  size_t written = 0;
  int lastPct = -1;
  uint32_t lastDataMs = millis();

  while (httpBin.connected() && written < (size_t)contentLen) {
    size_t avail = stream->available();
    if (avail > 0) {
      int r = stream->readBytes(buff, min(avail, sizeof(buff)));
      if (r > 0) {
        if (written == 0 && buff[0] != 0xE9) {
          Update.abort();
          httpBin.end();
          gLastMsg = "Bad app magic byte!";
          drawOtaPortalScreen(gLastMsg, C_RED);
          return false;
        }
        if (Update.write(buff, r) != (size_t)r) {
          Update.abort();
          httpBin.end();
          gLastMsg = "Flash write error";
          drawOtaPortalScreen(gLastMsg, C_RED);
          return false;
        }
        written += r;
        lastDataMs = millis();
        int pct = (int)((written * 100ULL) / (size_t)contentLen);
        if (pct != lastPct && (pct % 2 == 0 || pct == 100)) {
          lastPct = pct;
          char szBuf[28];
          snprintf(szBuf, sizeof(szBuf), "%u / %u KB", (unsigned)(written / 1024), (unsigned)(contentLen / 1024));
          drawProgress(pct, hdrMsg.c_str(), szBuf);
        }
      }
    } else {
      if (millis() - lastDataMs > 15000) {
        Update.abort();
        httpBin.end();
        gLastMsg = "Download timeout";
        drawOtaPortalScreen(gLastMsg, C_RED);
        return false;
      }
      delay(5);
    }
  }
  httpBin.end();

  if (written == (size_t)contentLen && Update.end(true)) {
    String doneSub = "Rebooting to v" + remoteVer;
    drawProgress(100, "UPDATE SUCCESS!", doneSub.c_str());
    delay(1500);
    ESP.restart();
    return true;
  } else {
    Update.abort();
    gLastMsg = "OTA verify failed";
    drawOtaPortalScreen(gLastMsg, C_RED);
    return false;
  }
}

static String htmlEscape(const String& s) {
  String out;
  out.reserve(s.length());
  for (size_t i = 0; i < s.length(); i++) {
    char c = s[i];
    if (c == '&') out += "&amp;";
    else if (c == '<') out += "&lt;";
    else if (c == '>') out += "&gt;";
    else if (c == '"') out += "&quot;";
    else if (c == '\'') out += "&#39;";
    else out += c;
  }
  return out;
}

static String formatSavedMac() {
  if (!gMainPrefs) return "None";
  uint8_t mac[6] = {0};
  if (gMainPrefs->getBytes("bt_mac", mac, 6) != 6) return "None (Auto Scan)";
  char buf[20];
  snprintf(buf, sizeof(buf), "%02X:%02X:%02X:%02X:%02X:%02X",
           mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
  return String(buf);
}

static String optSel(bool cond) {
  return cond ? " selected" : "";
}

static String chkSel(bool cond) {
  return cond ? " checked" : "";
}

static String buildPortalHtml() {
  AppConfig c = gCfg ? *gCfg : AppConfig();
  String lanIp = (WiFi.status() == WL_CONNECTED) ? WiFi.localIP().toString() : "Not connected";
  bool isOtaTab = (gActiveTab == "ota");

  String h;
  h.reserve(9200);
  h += F(
    "<!DOCTYPE html><html><head><meta charset='UTF-8'>"
    "<meta name='viewport' content='width=device-width,initial-scale=1'>"
    "<title>Outlander PHEV Web Setup</title><style>"
    "*{box-sizing:border-box}"
    "body{font-family:system-ui,-apple-system,sans-serif;background:#0b111a;color:#e6edf3;margin:0;padding:12px}"
    ".wrap{max-width:480px;margin:0 auto}"
    ".hdr{background:#121b28;border:1px solid #26354a;border-radius:12px;padding:12px 14px;margin-bottom:10px}"
    "h2{margin:0 0 4px;color:#00e5ff;font-size:18px}h3{margin:0 0 8px;font-size:14px;color:#58f287;border-bottom:1px solid #1f2e42;padding-bottom:5px}"
    ".meta{font-size:12px;color:#93a4b8;line-height:1.5}"
    ".status{padding:7px 10px;border-radius:8px;background:#090f17;border:1px solid #2c3e55;font-size:12px;color:#ffd54f;margin-top:8px}"
    ".tabs{display:flex;gap:8px;margin-bottom:10px}"
    ".tab{flex:1;padding:10px;border-radius:10px;border:1px solid #26354a;background:#121b28;color:#93a4b8;font-weight:700;font-size:14px;cursor:pointer}"
    ".tab.act{background:#00e5ff;color:#000;border-color:#00e5ff}"
    ".pane{display:none}.pane.act{display:block}"
    ".card{background:#121b28;border:1px solid #26354a;border-radius:12px;padding:12px 14px;margin-bottom:10px}"
    ".grid2{display:grid;grid-template-columns:1fr 1fr;gap:8px}"
    "label{display:block;font-size:12px;color:#9db0c7;margin:7px 0 3px}"
    "input[type=text],input[type=password],input[type=number],input[type=file],select{"
    "width:100%;padding:9px 10px;border-radius:8px;border:1px solid #30425a;background:#090f17;color:#fff;font-size:14px}"
    "input[type=range]{width:100%;accent-color:#00e5ff}"
    ".chk{display:flex;align-items:center;gap:8px;margin-top:9px;font-size:13px;color:#e6edf3}"
    ".chk input{width:18px;height:18px;accent-color:#00e5ff}"
    "button{width:100%;margin-top:9px;padding:11px;border:0;border-radius:8px;font-weight:700;font-size:14px;cursor:pointer}"
    ".b1{background:#00c853;color:#000}.b2{background:#00b0ff;color:#000}.b3{background:#ff9100;color:#000}"
    ".b4{background:#d50000;color:#fff}.b5{background:#26354a;color:#e6edf3}"
    ".rowbtn{display:flex;gap:8px}.rowbtn button{flex:1}"
    ".hint{font-size:11px;color:#7d91a8;margin-top:3px}"
    "</style></head><body><div class='wrap'>"
    "<div class='hdr'><h2>Outlander PHEV CYD Setup</h2><div class='meta'>"
    "Firmware: <b>v" FW_VERSION "</b> (" BOARD_VARIANT ")<br>"
  );
  h += "LAN IP: <b>" + lanIp + "</b> &bull; Saved ELM MAC: <code>" + formatSavedMac() + "</code></div>";
  h += "<div class='status'>Status: " + htmlEscape(gLastMsg) + "</div></div>";

  // Tab bar
  h += String("<div class='tabs'>")
     + "<button type='button' id='tb_cfg' class='tab" + (isOtaTab ? "" : " act") + "' onclick=\"sw('cfg')\">Settings</button>"
     + "<button type='button' id='tb_ota' class='tab" + (isOtaTab ? " act" : "") + "' onclick=\"sw('ota')\">Wi-Fi OTA</button>"
     + "</div>";

  // ============================
  // TAB 1: SETTINGS
  // ============================
  h += String("<div id='p_cfg' class='pane") + (isOtaTab ? "" : " act") + "'>";
  h += F("<form method='POST' action='/save_cfg'>");

  // Card 1: Display & Startup
  h += F("<div class='card'><h3>1. Display &amp; Startup</h3>");
  h += "<label>Backlight Brightness: <b id='blv'>" + String(c.brightness) + "%</b></label>";
  h += "<input type='range' name='bright' min='10' max='100' step='5' value='" + String(c.brightness)
     + "' oninput=\"document.getElementById('blv').innerText=this.value+'%'\">";

  h += F("<div class='grid2'><div><label>Rotation</label><select name='rot'>");
  h += "<option value='1'" + optSel(c.rotation == 1) + ">Normal (USB Right)</option>";
  h += "<option value='3'" + optSel(c.rotation == 3) + ">Flip 180 (USB Left)</option></select></div>";

  h += F("<div><label>Startup Mode</label><select name='demo'>");
  h += "<option value='0'" + optSel(!c.demoMode) + ">LIVE (ELM327)</option>";
  h += "<option value='1'" + optSel(c.demoMode) + ">DEMO (Simulation)</option></select></div></div>";

  h += F("<label>Default Startup Page</label><select name='page'>");
  h += "<option value='0'" + optSel(c.startPage == 0) + ">P1: DRIVE (Speedometer, EV Range, RPM)</option>";
  h += "<option value='1'" + optSel(c.startPage == 1) + ">P2: EV BATT (SOC, kWh, SOH, Pack V)</option>";
  h += "<option value='2'" + optSel(c.startPage == 2) + ">P3: BAT DETAIL (Cells, Res, kW, AC Count)</option>";
  h += "<option value='3'" + optSel(c.startPage == 3) + ">P4: 80 CELLS (Voltage Bar Chart)</option>";
  h += "<option value='4'" + optSel(c.startPage == 4) + ">P5: S-AWC &amp; CHASSIS (Gear, B0-B5, G-Force)</option></select>";

  h += "<label class='chk'><input type='checkbox' name='inv' value='1'" + chkSel(c.invertColor)
     + "> Invert Display Colors</label></div>";

  // Card 2: ELM327 Bluetooth & CAN
  h += F("<div class='card'><h3>2. ELM327 Bluetooth &amp; CAN</h3>");
  h += "<label>ELM327 Target Name or MAC (blank = Auto Scan)</label>";
  h += "<input type='text' name='bt_tgt' value='" + htmlEscape(c.btTarget)
     + "' placeholder='e.g. OBDII, V-LINK or AA:BB:CC:DD:EE:FF'>";
  h += F("<div class='grid2'><div><label>Bluetooth PIN</label><input type='text' name='bt_pin' maxlength='8' value='");
  h += htmlEscape(c.btPin) + F("'></div><div><label>CAN Flow Control</label><select name='fc_mode'>");
  h += "<option value='0'" + optSel(c.fcMode == 0) + ">Auto Fallback</option>";
  h += "<option value='1'" + optSel(c.fcMode == 1) + ">Manual (ATFCSM1)</option>";
  h += "<option value='2'" + optSel(c.fcMode == 2) + ">ELM Auto (ATFCSM0)</option></select></div></div></div>";

  // Card 3: Outlander PHEV Calibration
  h += F("<div class='card'><h3>3. Outlander PHEV Calibration</h3><div class='grid2'>");
  h += "<div><label>Nominal Battery (Ah)</label><input type='number' step='0.5' min='20' max='80' name='nom_ah' value='"
     + String(c.nominalAh, 1) + "'></div>";
  h += "<div><label>EV SOC Floor (%)</label><input type='number' step='0.5' min='10' max='45' name='soc_flr' value='"
     + String(c.socFloor, 1) + "'></div>";
  h += "<div><label>EV Efficiency (km/kWh)</label><input type='number' step='0.1' min='2' max='10' name='km_kwh' value='"
     + String(c.kmPerKwh, 1) + "'></div>";
  h += "<div><label>Fuel Tank (Liters)</label><input type='number' step='1' min='20' max='80' name='tank_l' value='"
     + String(c.fuelTankL, 1) + "'></div>";
  h += "<div><label>Fuel Econ (km/L)</label><input type='number' step='0.1' min='5' max='25' name='km_ltr' value='"
     + String(c.kmPerLiter, 1) + "'></div></div>"
     + "<div class='hint'>TH GG3W defaults: 46.0 Ah (13.8kWh), 26%, 5.2 km/kWh, 45L, 13.5 km/L</div></div>";

  // Card 4: Alerts & LED
  h += F("<div class='card'><h3>4. Warnings &amp; Alert LED</h3><div class='grid2'>");
  h += "<div><label>HV Temp Warn (&deg;C)</label><input type='number' min='30' max='60' name='w_hvt' value='"
     + String(c.warnHvTempC) + "'></div>";
  h += "<div><label>Motor Temp Warn (&deg;C)</label><input type='number' min='50' max='120' name='w_mott' value='"
     + String(c.warnMotTempC) + "'></div>";
  h += "<div><label>High RPM Warn</label><input type='number' step='100' min='2500' max='6500' name='w_rpm' value='"
     + String(c.warnRpm) + "'></div>";
  h += "<div><label>Speed Warn (km/h, 0=Off)</label><input type='number' step='5' min='0' max='200' name='w_spd' value='"
     + String(c.warnSpeedKmh) + "'></div></div>";
  h += "<label class='chk'><input type='checkbox' name='led_en' value='1'" + chkSel(c.ledAlertEnable)
     + "> Flash Rear Red LED on Warning</label></div>";

  // Save buttons
  h += F("<div class='card'><div class='rowbtn'>"
         "<button class='b2' type='submit' name='reboot' value='0'>Save (Live Preview)</button>"
         "<button class='b1' type='submit' name='reboot' value='1'>Save &amp; Reboot OBD2</button>"
         "</div></form>");
  h += F("<div class='rowbtn'>"
         "<form method='POST' action='/clear_bt' style='flex:1'><button class='b5' type='submit'>Clear Saved ELM MAC</button></form>"
         "<form method='POST' action='/reset_cfg' style='flex:1' onsubmit=\"return confirm('Reset car & display settings to defaults?')\">"
         "<button class='b3' type='submit'>Reset Defaults</button></form></div></div>");
  h += F("</div>"); // end p_cfg

  // ============================
  // TAB 2: WI-FI OTA
  // ============================
  h += String("<div id='p_ota' class='pane") + (isOtaTab ? " act" : "") + "'>";
  h += F("<div class='card'><h3>1. Wi-Fi &amp; GitHub Auto-Update</h3>"
         "<form method='POST' action='/save'>"
         "<label>Wi-Fi Name (2.4 GHz / Hotspot)</label><input type='text' name='ssid' value='");
  h += htmlEscape(gWifiSsid);
  h += F("' placeholder='Wi-Fi SSID'>"
         "<label>Wi-Fi Password</label><input type='password' name='pass' value='");
  h += htmlEscape(gWifiPass);
  h += F("' placeholder='Wi-Fi Password'>"
         "<label>GitHub Read-Only Token (only needed if repo is Private)</label>"
         "<input type='password' name='token' value='");
  h += htmlEscape(gGhToken);
  h += F("' placeholder='github_pat_... (leave blank if Public)'>"
         "<button class='b1' type='submit'>Save &amp; Check GitHub Update</button></form>"
         "<form method='POST' action='/check'><button class='b2' type='submit'>Check GitHub Update Now</button></form></div>");

  h += F("<div class='card'><h3>2. Manual Wi-Fi Upload (.bin)</h3>"
         "<div class='meta'>Select <b>" OTA_BIN_NAME "</b> (do NOT upload *_merged.bin)</div>"
         "<form method='POST' action='/upload' enctype='multipart/form-data'>"
         "<input type='file' name='firmware' accept='.bin' required>"
         "<button class='b3' type='submit'>Upload Firmware via Wi-Fi</button></form></div>");
  h += F("</div>"); // end p_ota

  // Global Exit button
  h += F("<div class='card'><form method='POST' action='/reboot'>"
         "<button class='b4' type='submit'>Exit Setup &amp; Reboot to OBD2</button></form></div>");

  h += F("</div><script>"
         "function sw(t){"
         "document.getElementById('p_cfg').className='pane'+(t=='cfg'?' act':'');"
         "document.getElementById('p_ota').className='pane'+(t=='ota'?' act':'');"
         "document.getElementById('tb_cfg').className='tab'+(t=='cfg'?' act':'');"
         "document.getElementById('tb_ota').className='tab'+(t=='ota'?' act':'');"
         "}"
         "</script></body></html>");
  return h;
}

static void runOtaBootMode(TFT_eSPI& tft, XPT2046_Touchscreen& ts, Preferences& mainPrefs, AppConfig& cfg, uint8_t bootBtnPin) {
  gTft       = &tft;
  gTs        = &ts;
  gMainPrefs = &mainPrefs;
  gCfg       = &cfg;

  // Clear one-shot OTA request flag so next reboot returns to normal OBD2 mode
  mainPrefs.putBool("ota_req", false);

  // Wait until BOOT button is released if user held BOOT on power-on
  uint32_t releaseWaitStart = millis();
  while (digitalRead(bootBtnPin) == LOW && millis() - releaseWaitStart < 3000) {
    delay(20);
  }

  Preferences otaPrefs;
  otaPrefs.begin("cyd_ota", false);
  gWifiSsid = otaPrefs.getString("ssid", "");
  gWifiPass = otaPrefs.getString("pass", "");
  gGhToken  = otaPrefs.getString("token", "");

  WiFi.mode(WIFI_AP_STA);
  WiFi.softAP("OUTLANDER-OTA", "12345678");

  // Start non-blocking background STA connection if saved, so AP 192.168.4.1 responds instantly!
  bool pendingAutoCheck = false;
  if (gWifiSsid.length() > 0) {
    WiFi.begin(gWifiSsid.c_str(), gWifiPass.c_str());
    pendingAutoCheck = true;
    gLastMsg = "Portal Ready (Joining Wi-Fi...)";
  } else {
    gLastMsg = "Portal Ready: Open 192.168.4.1";
  }
  drawOtaPortalScreen(gLastMsg, C_CYAN);

  // --- Web Routes ---
  gServer.on("/", HTTP_GET, []() {
    gServer.send(200, "text/html", buildPortalHtml());
  });

  // Save Gauge & Car Settings
  gServer.on("/save_cfg", HTTP_POST, []() {
    if (gCfg && gMainPrefs) {
      if (gServer.hasArg("bright"))  gCfg->brightness    = (uint8_t)gServer.arg("bright").toInt();
      if (gServer.hasArg("rot"))     gCfg->rotation      = (uint8_t)gServer.arg("rot").toInt();
      if (gServer.hasArg("demo"))    gCfg->demoMode      = (gServer.arg("demo").toInt() != 0);
      if (gServer.hasArg("page"))    gCfg->startPage     = (uint8_t)gServer.arg("page").toInt();
      gCfg->invertColor    = gServer.hasArg("inv");
      gCfg->ledAlertEnable = gServer.hasArg("led_en");

      if (gServer.hasArg("bt_tgt"))  gCfg->btTarget      = gServer.arg("bt_tgt");
      if (gServer.hasArg("bt_pin"))  gCfg->btPin         = gServer.arg("bt_pin");
      if (gServer.hasArg("fc_mode")) gCfg->fcMode        = (uint8_t)gServer.arg("fc_mode").toInt();

      if (gServer.hasArg("nom_ah"))  gCfg->nominalAh     = gServer.arg("nom_ah").toFloat();
      if (gServer.hasArg("soc_flr")) gCfg->socFloor      = gServer.arg("soc_flr").toFloat();
      if (gServer.hasArg("km_kwh"))  gCfg->kmPerKwh      = gServer.arg("km_kwh").toFloat();
      if (gServer.hasArg("tank_l"))  gCfg->fuelTankL     = gServer.arg("tank_l").toFloat();
      if (gServer.hasArg("km_ltr"))  gCfg->kmPerLiter    = gServer.arg("km_ltr").toFloat();

      if (gServer.hasArg("w_hvt"))   gCfg->warnHvTempC   = (int16_t)gServer.arg("w_hvt").toInt();
      if (gServer.hasArg("w_mott"))  gCfg->warnMotTempC  = (int16_t)gServer.arg("w_mott").toInt();
      if (gServer.hasArg("w_rpm"))   gCfg->warnRpm       = (int16_t)gServer.arg("w_rpm").toInt();
      if (gServer.hasArg("w_spd"))   gCfg->warnSpeedKmh  = (int16_t)gServer.arg("w_spd").toInt();

      clampAppConfig(*gCfg);
      saveAppConfig(*gMainPrefs, *gCfg);
      applyDisplayLive();
      gActiveTab = "cfg";
      gLastMsg = "Settings Saved!";
      drawOtaPortalScreen(gLastMsg, C_GREEN);

      if (gServer.hasArg("reboot") && gServer.arg("reboot") == "1") {
        gServer.send(200, "text/html",
          "<html><body style='background:#0b111a;color:#00fc42;font-family:sans-serif;text-align:center;padding:40px'>"
          "<h2>Settings Saved!</h2><p>Rebooting to Outlander PHEV Dashboard...</p></body></html>");
        delay(700);
        ESP.restart();
        return;
      }
    }
    gServer.sendHeader("Location", "/");
    gServer.send(303);
  });

  // Clear saved ELM327 / Vgate BLE MAC
  gServer.on("/clear_bt", HTTP_POST, []() {
    if (gMainPrefs) {
      gMainPrefs->remove("bt_mac");
      gMainPrefs->remove("bt_name");
      gMainPrefs->remove("ble_mac");
      gMainPrefs->remove("ble_type");
    }
    gActiveTab = "cfg";
    gLastMsg = "Saved ELM327/BLE MAC cleared";
    drawOtaPortalScreen(gLastMsg, C_AMBER);
    gServer.sendHeader("Location", "/");
    gServer.send(303);
  });

  // Reset car & display defaults (keeps Wi-Fi credentials)
  gServer.on("/reset_cfg", HTTP_POST, []() {
    if (gCfg && gMainPrefs) {
      resetAppConfigDefaults(*gCfg);
      saveAppConfig(*gMainPrefs, *gCfg);
      applyDisplayLive();
      gActiveTab = "cfg";
      gLastMsg = "Reset to TH GG3W Defaults";
      drawOtaPortalScreen(gLastMsg, C_AMBER);
    }
    gServer.sendHeader("Location", "/");
    gServer.send(303);
  });

  // Save Wi-Fi & Token + Check GitHub OTA
  gServer.on("/save", HTTP_POST, [&otaPrefs]() {
    gWifiSsid = gServer.arg("ssid"); gWifiSsid.trim();
    gWifiPass = gServer.arg("pass");
    gGhToken  = gServer.arg("token"); gGhToken.trim();
    otaPrefs.putString("ssid", gWifiSsid);
    otaPrefs.putString("pass", gWifiPass);
    otaPrefs.putString("token", gGhToken);
    gActiveTab = "ota";
    gLastMsg = "Wi-Fi Saved! Checking GitHub...";
    gTriggerGithubCheck = true;
    gServer.sendHeader("Location", "/");
    gServer.send(303);
  });

  gServer.on("/check", HTTP_POST, []() {
    gActiveTab = "ota";
    gTriggerGithubCheck = true;
    gServer.sendHeader("Location", "/");
    gServer.send(303);
  });

  gServer.on("/reboot", HTTP_POST, []() {
    gServer.send(200, "text/html",
      "<html><body style='background:#0b111a;color:#00fc42;font-family:sans-serif;text-align:center;padding:40px'>"
      "<h2>Rebooting to OBD2 Dashboard...</h2></body></html>");
    delay(600);
    ESP.restart();
  });

  static uint32_t lastUploadDrawMs = 0;

  gServer.on(
    "/upload", HTTP_POST,
    []() {
      gActiveTab = "ota";
      if (gUploadOk) {
        gServer.send(200, "text/html",
          "<html><body style='background:#0b111a;color:#00fc42;font-family:sans-serif;text-align:center;padding:40px'>"
          "<h2>Upload Success!</h2><p>Rebooting Outlander PHEV Gauge...</p></body></html>");
        drawProgress(100, "WEB OTA SUCCESS!", "Rebooting...");
        delay(1200);
        ESP.restart();
      } else {
        gLastMsg = gUploadErr.length() ? gUploadErr : "Upload failed";
        drawOtaPortalScreen(gLastMsg, C_RED);
        gServer.send(400, "text/html",
          "<html><body style='background:#0b111a;color:#ff5252;font-family:sans-serif;text-align:center;padding:30px'>"
          "<h2>Upload Failed</h2><p>" + htmlEscape(gLastMsg) + "</p><a style='color:#00e5ff' href='/'>Back</a></body></html>");
      }
    },
    []() {
      HTTPUpload& up = gServer.upload();
      if (up.status == UPLOAD_FILE_START) {
        gUploadOk = false;
        gUploadErr = "";
        gUploadTotal = 0;
        lastUploadDrawMs = 0;
        drawOtaPortalScreen("Receiving Web OTA...", C_CYAN);
        drawProgress(5, "Web OTA Upload...", up.filename.c_str());
        if (!Update.begin(UPDATE_SIZE_UNKNOWN, U_FLASH)) {
          gUploadErr = "Update.begin failed";
        }
      } else if (up.status == UPLOAD_FILE_WRITE) {
        if (gUploadTotal == 0 && up.currentSize > 0 && up.buf[0] != 0xE9) {
          gUploadErr = "Wrong file! Upload *_ota.bin (not *_merged.bin)";
          Update.abort();
          return;
        }
        if (gUploadErr.length() == 0) {
          if (Update.write(up.buf, up.currentSize) != up.currentSize) {
            gUploadErr = "Flash write error";
            Update.abort();
          } else {
            gUploadTotal += up.currentSize;
            uint32_t now = millis();
            if (now - lastUploadDrawMs >= 250) {
              lastUploadDrawMs = now;
              int pct = constrain((int)((gUploadTotal * 100ULL) / 1650000ULL), 5, 98);
              char sz[24];
              snprintf(sz, sizeof(sz), "%u KB uploaded", (unsigned)(gUploadTotal / 1024));
              drawProgress(pct, "Web OTA Flashing...", sz);
            }
          }
        }
      } else if (up.status == UPLOAD_FILE_END) {
        if (gUploadErr.length() == 0 && Update.end(true)) {
          gUploadOk = true;
        } else if (gUploadErr.length() == 0) {
          gUploadErr = "OTA verify failed";
        }
      } else if (up.status == UPLOAD_FILE_ABORTED) {
        Update.abort();
        gUploadErr = "Upload aborted";
      }
    }
  );

  gServer.begin();

  // Event loop inside Web Config & OTA mode
  uint32_t lastTouchMs = 0;
  for (;;) {
    gServer.handleClient();

    // Auto-check GitHub once background STA connects (non-blocking for AP users!)
    if (pendingAutoCheck && WiFi.status() == WL_CONNECTED) {
      pendingAutoCheck = false;
      performGithubAutoUpdate(false);
    }

    if (gTriggerGithubCheck) {
      gTriggerGithubCheck = false;
      pendingAutoCheck = false;
      performGithubAutoUpdate(false);
    }

    // Physical BOOT button exits back to OBD2
    if (digitalRead(bootBtnPin) == LOW) {
      delay(80);
      if (digitalRead(bootBtnPin) == LOW) {
        ESP.restart();
      }
    }

    // Touchscreen buttons: [CHECK GITHUB] (left) | [EXIT TO OBD2] (right)
    if (ts.tirqTouched() && ts.touched() && (millis() - lastTouchMs > 350)) {
      TS_Point p = ts.getPoint();
      if (p.z >= 200) {
        lastTouchMs = millis();
        int tx = constrain(map(p.x, 200, 3750, 0, 320), 0, 319);
        int ty = constrain(map(p.y, 240, 3800, 0, 240), 0, 239);
        if (ty >= 186) {
          if (tx < 160) {
            performGithubAutoUpdate(false);
          } else {
            ESP.restart();
          }
        }
      }
    }
    delay(5);
  }
}

} // namespace OtaManager
