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

#ifndef FW_VERSION
#define FW_VERSION "4.1.0"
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
static WebServer            gServer(80);
static String               gWifiSsid;
static String               gWifiPass;
static String               gGhToken;
static String               gLastMsg = "Ready";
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

  gTft->fillRoundRect(20, 118, 280, 12, 4, C_BAR_BG);
  int fw = (280 * pct) / 100;
  if (fw > 3) gTft->fillRoundRect(20, 118, fw, 12, 4, C_GREEN);

  char pTxt[8];
  snprintf(pTxt, sizeof(pTxt), "%d%%", pct);
  gTft->setTextColor(C_WHITE, C_CARD);
  gTft->drawString(pTxt, 160, 146, 2);
}

static void drawOtaPortalScreen(const String& statusLine, uint16_t statusCol) {
  if (!gTft) return;
  gTft->fillScreen(C_BG);
  gTft->fillRect(0, 0, 320, 26, C_HDR);
  gTft->setTextDatum(ML_DATUM);
  gTft->setTextColor(C_CYAN, C_HDR);
  gTft->drawString("WIFI OTA UPDATE  v" FW_VERSION, 10, 13, 2);

  // Info Card (y: 34..180)
  gTft->fillRoundRect(8, 34, 304, 146, 7, C_CARD);
  gTft->drawRoundRect(8, 34, 304, 146, 7, C_BORDER);

  gTft->setTextDatum(TL_DATUM);
  gTft->setTextColor(statusCol, C_CARD);
  gTft->drawString(statusLine.substring(0, 34), 16, 42, 2);

  gTft->setTextColor(C_AMBER, C_CARD);
  gTft->drawString("AP Wi-Fi: OUTLANDER-OTA", 16, 68, 2);
  gTft->setTextColor(C_DIM, C_CARD);
  gTft->drawString("Pass: 12345678  |  http://192.168.4.1", 16, 88, 1);

  if (WiFi.status() == WL_CONNECTED) {
    String lan = String("LAN: http://") + WiFi.localIP().toString();
    gTft->setTextColor(C_GREEN, C_CARD);
    gTft->drawString(lan, 16, 106, 2);
  } else if (gWifiSsid.length() > 0) {
    gTft->setTextColor(C_RED, C_CARD);
    gTft->drawString("Wi-Fi not connected: " + gWifiSsid.substring(0, 16), 16, 106, 1);
  } else {
    gTft->setTextColor(C_DIM, C_CARD);
    gTft->drawString("Connect phone to OUTLANDER-OTA to setup", 16, 106, 1);
  }

  gTft->setTextColor(C_DIM, C_CARD);
  gTft->drawString("Variant: " BOARD_VARIANT, 16, 132, 1);
  gTft->drawString(gGhToken.length() > 0 ? "GitHub Token: SAVED (Private OK)" : "GitHub Token: NONE (Public/Web Upload)", 16, 148, 1);
  gTft->drawString("Open Chrome on Android to setup or upload .bin", 16, 164, 1);

  // Bottom 2 Touch Buttons (y: 190..232)
  gTft->fillRoundRect(8, 190, 148, 42, 7, 0x1A68);
  gTft->drawRoundRect(8, 190, 148, 42, 7, C_BORDER);
  gTft->setTextDatum(MC_DATUM);
  gTft->setTextColor(C_WHITE, 0x1A68);
  gTft->drawString("CHECK GITHUB", 82, 211, 2);

  gTft->fillRoundRect(164, 190, 148, 42, 7, 0x8800);
  gTft->drawRoundRect(164, 190, 148, 42, 7, C_BORDER);
  gTft->setTextColor(C_WHITE, 0x8800);
  gTft->drawString("EXIT TO OBD2", 238, 211, 2);
}

static bool connectSavedWifi(uint32_t timeoutMs = 11000) {
  if (gWifiSsid.length() == 0) return false;
  if (WiFi.status() == WL_CONNECTED) return true;

  drawOtaPortalScreen("Connecting Wi-Fi...", C_AMBER);
  WiFi.begin(gWifiSsid.c_str(), gWifiPass.c_str());

  uint32_t start = millis();
  while (WiFi.status() != WL_CONNECTED && (millis() - start < timeoutMs)) {
    int pct = map((int)(millis() - start), 0, (int)timeoutMs, 5, 95);
    drawProgress(pct, "Connecting Wi-Fi...", gWifiSsid.c_str());
    delay(250);
  }
  return WiFi.status() == WL_CONNECTED;
}

static bool performGithubAutoUpdate(bool forceFlash = false) {
  if (WiFi.status() != WL_CONNECTED) {
    if (!connectSavedWifi(10000)) {
      gLastMsg = "Wi-Fi connect failed";
      drawOtaPortalScreen(gLastMsg, C_RED);
      return false;
    }
  }

  drawOtaPortalScreen("Checking GitHub...", C_CYAN);
  drawProgress(10, "Checking GitHub...", "version.json");

  WiFiClientSecure client;
  client.setInsecure();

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

  // Newer version found -> Stream OTA binary directly to alternate flash slot!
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
    else out += c;
  }
  return out;
}

static String buildPortalHtml() {
  String lanIp = (WiFi.status() == WL_CONNECTED) ? WiFi.localIP().toString() : "Not connected";
  String html = F(
    "<!DOCTYPE html><html><head><meta charset='UTF-8'>"
    "<meta name='viewport' content='width=device-width,initial-scale=1'>"
    "<title>Outlander PHEV OTA</title><style>"
    "body{font-family:system-ui,sans-serif;background:#0b111a;color:#e6edf3;margin:0;padding:16px;}"
    ".wrap{max-width:440px;margin:0 auto;}"
    ".card{background:#121b28;border:1px solid #26354a;border-radius:12px;padding:14px;margin-bottom:14px;}"
    "h2{margin:0 0 6px;color:#00e5ff;font-size:18px;}h3{margin:0 0 10px;font-size:15px;color:#58f287;}"
    ".meta{font-size:12px;color:#93a4b8;line-height:1.6;}"
    "label{display:block;font-size:12px;color:#93a4b8;margin:8px 0 4px;}"
    "input[type=text],input[type=password],input[type=file]{width:100%;box-sizing:border-box;padding:10px;"
    "border-radius:8px;border:1px solid #30425a;background:#0a0f17;color:#fff;font-size:14px;}"
    "button{width:100%;margin-top:10px;padding:11px;border:0;border-radius:8px;font-weight:700;font-size:14px;cursor:pointer;}"
    ".b1{background:#00c853;color:#000;}.b2{background:#00b0ff;color:#000;}.b3{background:#ff9100;color:#000;}.b4{background:#d50000;color:#fff;}"
    ".status{padding:8px 10px;border-radius:8px;background:#0a0f17;border:1px solid #2c3e55;font-size:13px;color:#ffd54f;margin-top:8px;}"
    "</style></head><body><div class='wrap'>"
    "<div class='card'><h2>Outlander PHEV CYD OTA</h2><div class='meta'>"
    "Firmware: <b>v" FW_VERSION "</b> (" BOARD_VARIANT ")<br>"
  );
  html += "Wi-Fi LAN IP: <b>" + lanIp + "</b><br>Target OTA file: <code>" OTA_BIN_NAME "</code></div>";
  html += "<div class='status'>Status: " + htmlEscape(gLastMsg) + "</div></div>";

  // Card 1: Wi-Fi + GitHub Auto-Update
  html += F("<div class='card'><h3>1. Wi-Fi &amp; GitHub Auto-Update</h3>"
            "<form method='POST' action='/save'>"
            "<label>Wi-Fi Name (2.4 GHz / Hotspot)</label><input type='text' name='ssid' value='");
  html += htmlEscape(gWifiSsid);
  html += F("' placeholder='Wi-Fi SSID'>"
            "<label>Wi-Fi Password</label><input type='password' name='pass' value='");
  html += htmlEscape(gWifiPass);
  html += F("' placeholder='Wi-Fi Password'>"
            "<label>GitHub Read-Only Token (only needed if repo is Private)</label>"
            "<input type='password' name='token' value='");
  html += htmlEscape(gGhToken);
  html += F("' placeholder='github_pat_... (leave blank if Public)'>"
            "<button class='b1' type='submit'>Save &amp; Check GitHub Update</button></form>"
            "<form method='POST' action='/check'><button class='b2' type='submit'>Check GitHub Update Now</button></form></div>");

  // Card 2: Manual Web OTA Upload
  html += F("<div class='card'><h3>2. Manual Wi-Fi Upload (.bin)</h3>"
            "<div class='meta'>Select <b>" OTA_BIN_NAME "</b> (do NOT upload *_merged.bin)</div>"
            "<form method='POST' action='/upload' enctype='multipart/form-data'>"
            "<input type='file' name='firmware' accept='.bin' required>"
            "<button class='b3' type='submit'>Upload Firmware via Wi-Fi</button></form></div>");

  // Card 3: Exit back to OBD2
  html += F("<div class='card'><form method='POST' action='/reboot'>"
            "<button class='b4' type='submit'>Exit OTA &amp; Reboot to OBD2</button></form></div>"
            "</div></body></html>");
  return html;
}

static void runOtaBootMode(TFT_eSPI& tft, XPT2046_Touchscreen& ts, Preferences& mainPrefs, uint8_t bootBtnPin) {
  gTft = &tft;
  gTs  = &ts;

  // Clear one-shot OTA request flag so next reboot always returns to normal OBD2 mode!
  mainPrefs.putBool("ota_req", false);

  // If user held BOOT on power-on to enter OTA, wait until released before monitoring exit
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

  // Phase A: If Wi-Fi is already saved, immediately auto-check GitHub!
  if (gWifiSsid.length() > 0) {
    performGithubAutoUpdate(false);
  } else {
    gLastMsg = "AP Ready: Setup Wi-Fi or Upload .bin";
    drawOtaPortalScreen(gLastMsg, C_CYAN);
  }

  // Phase B: Mobile Web Setup & Manual Upload Portal
  gServer.on("/", HTTP_GET, []() {
    gServer.send(200, "text/html", buildPortalHtml());
  });

  gServer.on("/save", HTTP_POST, [&otaPrefs]() {
    gWifiSsid = gServer.arg("ssid"); gWifiSsid.trim();
    gWifiPass = gServer.arg("pass");
    gGhToken  = gServer.arg("token"); gGhToken.trim();
    otaPrefs.putString("ssid", gWifiSsid);
    otaPrefs.putString("pass", gWifiPass);
    otaPrefs.putString("token", gGhToken);
    gLastMsg = "Saved! Checking GitHub...";
    gTriggerGithubCheck = true;
    gServer.sendHeader("Location", "/");
    gServer.send(303);
  });

  gServer.on("/check", HTTP_POST, []() {
    gTriggerGithubCheck = true;
    gServer.sendHeader("Location", "/");
    gServer.send(303);
  });

  gServer.on("/reboot", HTTP_POST, []() {
    gServer.send(200, "text/html", "<html><body style='background:#0b111a;color:#0f0;font-family:sans-serif;text-align:center;padding:40px'><h2>Rebooting to OBD2 Dashboard...</h2></body></html>");
    delay(600);
    ESP.restart();
  });

  static uint32_t lastUploadDrawMs = 0;

  gServer.on(
    "/upload", HTTP_POST,
    []() {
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

  // Event loop inside OTA mode
  uint32_t lastTouchMs = 0;
  for (;;) {
    gServer.handleClient();

    if (gTriggerGithubCheck) {
      gTriggerGithubCheck = false;
      performGithubAutoUpdate(false);
    }

    // Physical BOOT button exits OTA back to OBD2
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
