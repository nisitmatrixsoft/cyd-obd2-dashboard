#pragma once

#include <Arduino.h>
#include <Preferences.h>

#define TFT_BL_PIN_CFG  21
#define TFT_BL_LEDC_CH  0

struct AppConfig {
  // Display & Startup
  uint8_t rotation       = 1;      // 1 = Normal, 3 = Flip 180
  bool    invertColor    = false;
  uint8_t brightness     = 100;    // 10..100 (%)
  uint8_t startPage      = 0;      // 0..4 (P1..P5)
  bool    demoMode       = true;   // true = DEMO, false = LIVE ELM327

  // ELM327 Bluetooth & CAN
  String  btTarget       = "";     // Optional BT Name or AA:BB:CC:DD:EE:FF (blank = auto scan)
  String  btPin          = "1234"; // Default Bluetooth PIN
  uint8_t fcMode         = 0;      // 0 = Auto Fallback, 1 = Force Manual (ATFCSM1), 2 = Force Auto (ATFCSM0)

  // Mitsubishi Outlander PHEV Calibration (Thailand GG3W 2.4L 13.8kWh / 45L defaults)
  float   nominalAh      = 46.0f;  // 20..80 Ah
  float   socFloor       = 26.0f;  // 10..40 %
  float   kmPerKwh       = 7.2f;   // 2.0..12.0 km/kWh
  float   fuelTankL      = 45.0f;  // 20..80 L
  float   kmPerLiter     = 11.8f;  // 5.0..25.0 km/L

  // Alerts & Rear RGB LED
  int16_t warnHvTempC    = 43;     // 30..60 C
  int16_t warnMotTempC   = 82;     // 50..120 C
  int16_t warnRpm        = 5000;   // 2500..6500 RPM
  int16_t warnSpeedKmh   = 135;    // 0 = OFF, else 60..200 km/h
  bool    ledAlertEnable = true;
};

inline void resetAppConfigDefaults(AppConfig& c) {
  c = AppConfig();
}

inline void clampAppConfig(AppConfig& c) {
  c.rotation       = (c.rotation == 3) ? 3 : 1;
  c.brightness     = (uint8_t)constrain((int)c.brightness, 10, 100);
  if (c.startPage > 4) c.startPage = 0;
  c.btTarget.trim();
  c.btPin.trim();
  if (c.btPin.length() == 0) c.btPin = "1234";
  if (c.fcMode > 2) c.fcMode = 0;
  c.nominalAh      = constrain(c.nominalAh, 20.0f, 80.0f);
  c.socFloor       = constrain(c.socFloor, 10.0f, 45.0f);
  c.kmPerKwh       = constrain(c.kmPerKwh, 2.0f, 12.0f);
  c.fuelTankL      = constrain(c.fuelTankL, 20.0f, 80.0f);
  c.kmPerLiter     = constrain(c.kmPerLiter, 5.0f, 25.0f);
  c.warnHvTempC    = (int16_t)constrain((int)c.warnHvTempC, 30, 60);
  c.warnMotTempC   = (int16_t)constrain((int)c.warnMotTempC, 50, 120);
  c.warnRpm        = (int16_t)constrain((int)c.warnRpm, 2500, 6500);
  if (c.warnSpeedKmh != 0) c.warnSpeedKmh = (int16_t)constrain((int)c.warnSpeedKmh, 50, 200);
}

inline void loadAppConfig(Preferences& prefs, AppConfig& c) {
  c.rotation       = prefs.getUChar("rot", 1);
  c.invertColor    = prefs.getBool("inv", false);
  c.brightness     = prefs.getUChar("bright", 100);
  c.startPage      = prefs.getUChar("page", 0);
  c.demoMode       = prefs.getBool("demo", true);

  c.btTarget       = prefs.getString("bt_tgt", "");
  c.btPin          = prefs.getString("bt_pin", "1234");
  c.fcMode         = prefs.getUChar("fc_mode", 0);

  c.nominalAh      = prefs.getFloat("nom_ah", 46.0f);
  c.socFloor       = prefs.getFloat("soc_flr", 26.0f);
  c.kmPerKwh       = prefs.getFloat("km_kwh", 7.2f);
  c.fuelTankL      = prefs.getFloat("tank_l", 45.0f);
  c.kmPerLiter     = prefs.getFloat("km_ltr", 11.8f);

  c.warnHvTempC    = prefs.getShort("w_hvt", 43);
  c.warnMotTempC   = prefs.getShort("w_mott", 82);
  c.warnRpm        = prefs.getShort("w_rpm", 5000);
  c.warnSpeedKmh   = prefs.getShort("w_spd", 135);
  c.ledAlertEnable = prefs.getBool("led_en", true);

  clampAppConfig(c);
}

inline void saveAppConfig(Preferences& prefs, const AppConfig& raw) {
  AppConfig c = raw;
  clampAppConfig(c);

  prefs.putUChar("rot",     c.rotation);
  prefs.putBool("inv",      c.invertColor);
  prefs.putUChar("bright",  c.brightness);
  prefs.putUChar("page",    c.startPage);
  prefs.putBool("demo",     c.demoMode);

  prefs.putString("bt_tgt", c.btTarget);
  prefs.putString("bt_pin", c.btPin);
  prefs.putUChar("fc_mode", c.fcMode);

  prefs.putFloat("nom_ah",  c.nominalAh);
  prefs.putFloat("soc_flr", c.socFloor);
  prefs.putFloat("km_kwh",  c.kmPerKwh);
  prefs.putFloat("tank_l",  c.fuelTankL);
  prefs.putFloat("km_ltr",  c.kmPerLiter);

  prefs.putShort("w_hvt",   c.warnHvTempC);
  prefs.putShort("w_mott",  c.warnMotTempC);
  prefs.putShort("w_rpm",   c.warnRpm);
  prefs.putShort("w_spd",   c.warnSpeedKmh);
  prefs.putBool("led_en",   c.ledAlertEnable);
}

inline void initBacklightPwm(uint8_t brightnessPct) {
  ledcSetup(TFT_BL_LEDC_CH, 5000, 8);
  ledcAttachPin(TFT_BL_PIN_CFG, TFT_BL_LEDC_CH);
  uint8_t duty = (uint8_t)map(constrain((int)brightnessPct, 10, 100), 0, 100, 0, 255);
  ledcWrite(TFT_BL_LEDC_CH, duty);
}

inline void applyBacklightPct(uint8_t brightnessPct) {
  uint8_t duty = (uint8_t)map(constrain((int)brightnessPct, 10, 100), 0, 100, 0, 255);
  ledcWrite(TFT_BL_LEDC_CH, duty);
}
