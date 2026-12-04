#ifndef API_SYNC_H
#define API_SYNC_H

// ============================================================
// CLOUD API CLIENT
// Uploads single readings to the Vercel health API:
//   POST cloudApiUrl, JSON body e.g. {"heart_rate":72,"recorded_at":"..."},
//   header "Authorization: Bearer <device token>".
// The device token comes from NVS ("dev_config"/"token"), falling back to
// DEFAULT_DEVICE_TOKEN_VALUE from secrets.h. If a response contains
// "new_token", it replaces the stored token (device assigned to a user).
// One TLS session is kept alive across uploads; call cloudSessionClose() when
// a batch ends or Wi-Fi goes down. All calls have timeouts (see below).
// ============================================================

#include <Arduino.h>
#include <WiFi.h>
#include <HTTPClient.h>
#include <WiFiClientSecure.h> 
#include <ArduinoJson.h> 
#include <Preferences.h> 

#if __has_include("secrets.h")
#include "secrets.h"
#endif
#ifndef DEFAULT_DEVICE_TOKEN_VALUE
#error "Missing secrets.h: copy secrets.example.h to secrets.h and set DEFAULT_DEVICE_TOKEN_VALUE."
#endif

void show_toast(const char* msg);

const char* cloudApiUrl = "https://patient-health-monitoring-pi.vercel.app/api/entry";
const char* DEFAULT_DEVICE_TOKEN = DEFAULT_DEVICE_TOKEN_VALUE;
String DEVICE_TOKEN = "";

#define CLOUD_CONNECT_TIMEOUT_MS 5000
#define CLOUD_RESPONSE_TIMEOUT_MS 8000

// Never print the full token to the serial log.
static void printMaskedToken(const char* label) {
  Serial.print(label);
  if (DEVICE_TOKEN.length() > 8) {
    Serial.print(DEVICE_TOKEN.substring(0, 4));
    Serial.print("...");
    Serial.println(DEVICE_TOKEN.substring(DEVICE_TOKEN.length() - 4));
  } else {
    Serial.println(DEVICE_TOKEN.length() ? "(short)" : "(empty)");
  }
}

void initDeviceCredentials() {
  Preferences prefs;
  prefs.begin("dev_config", true);
  DEVICE_TOKEN = prefs.getString("token", DEFAULT_DEVICE_TOKEN);
  prefs.end();
  printMaskedToken("DEBUG: [NVS] Loaded Device Token: ");
}

void saveDeviceTokenToNVS(const char* newToken) {
  Preferences prefs;
  prefs.begin("dev_config", false);
  prefs.putString("token", newToken);
  prefs.end();
  DEVICE_TOKEN = String(newToken);
  Serial.println("DEBUG: [NVS] Saved new token to flash NVS successfully!");
}

// One TLS session reused across uploads (HTTP keep-alive). A fresh handshake
// per reading costs 1-2 s at 80 MHz; a queue sync can be hundreds of readings.
// Both objects must outlive each request: ~HTTPClient() closes the socket.
static WiFiClientSecure s_cloudClient;
static HTTPClient s_cloudHttp;
static bool s_cloudInit = false;

// Close the kept-alive connection (call when a sync batch ends or Wi-Fi drops).
void cloudSessionClose() {
  s_cloudClient.stop();
}

bool sendReadingToCloud(StaticJsonDocument<128>& jsonDoc) {
  if (WiFi.status() != WL_CONNECTED) {
    return false;
  }

  if (DEVICE_TOKEN.length() == 0) {
    initDeviceCredentials();
  }

  if (!s_cloudInit) {
    s_cloudClient.setInsecure(); // TODO: certificate validation (see README/analysis)
    s_cloudClient.setHandshakeTimeout(10); // seconds; default 120 s would trip the loop watchdog
    s_cloudHttp.setReuse(true);
    s_cloudHttp.setConnectTimeout(CLOUD_CONNECT_TIMEOUT_MS);
    s_cloudHttp.setTimeout(CLOUD_RESPONSE_TIMEOUT_MS);
    s_cloudInit = true;
  }

  if (!s_cloudHttp.begin(s_cloudClient, cloudApiUrl)) {
    return false;
  }
  s_cloudHttp.addHeader("Content-Type", "application/json");
  s_cloudHttp.addHeader("Authorization", "Bearer " + DEVICE_TOKEN);

  String requestBody;
  serializeJson(jsonDoc, requestBody);
  int httpCode = s_cloudHttp.POST(requestBody);
  
  bool success = false;
  if (httpCode > 0) {
    String responseStr = s_cloudHttp.getString();
    
    if (responseStr.indexOf("\"new_token\"") >= 0) {
      StaticJsonDocument<256> respDoc;
      if (!deserializeJson(respDoc, responseStr) && respDoc.containsKey("new_token")) {
        saveDeviceTokenToNVS(respDoc["new_token"]);
        show_toast("User Assigned!"); 
      }
    }

    if (httpCode == 200 || httpCode == 201) {
      success = true;
    }
  } else {
    cloudSessionClose(); // transport error: force a clean reconnect next time
  }
  
  s_cloudHttp.end(); // keeps the socket open when the server allows keep-alive
  return success;
}

#endif // API_SYNC_H
