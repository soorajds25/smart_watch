#ifndef WIFI_PORTAL_H
#define WIFI_PORTAL_H

// ============================================================
// WI-FI SETUP HOTSPOT (captive portal)
// startWiFiProvisioningPortal() opens a WPA2 access point "Smartwatch-Setup"
// with a random 8-digit password (shown on Screen 10), a DNS server that
// redirects every name to 192.168.4.1, and a web form for the home Wi-Fi.
// Saving stores SSID/password in NVS ("dev_config") and sets
// pending_portal_stop; loop() then closes the hotspot and connects.
// The hotspot closes itself after PORTAL_TIMEOUT_MS. serviceWiFiPortal() must
// be called from loop() while it is open.
// ============================================================

#include <WiFi.h>
#include <WebServer.h>
#include <DNSServer.h>
#include <Preferences.h>
#include <esp_random.h>

#define PORTAL_AP_SSID      "Smartwatch-Setup"
#define PORTAL_TIMEOUT_MS   300000UL   // hotspot shuts itself off after 5 min

String g_wifi_ssid = "";
String g_wifi_pass = "";
bool is_provisioning = false;
bool pending_portal_stop = false;
unsigned long portal_started_ms = 0;
char portal_password[9] = "";          // random 8 digits, shown on the watch

WebServer server(80);
DNSServer dnsServer;

const char* portal_html = 
  "<!DOCTYPE html><html><head><meta name='viewport' content='width=device-width, initial-scale=1'>"
  "<style>body{font-family:Arial;padding:20px;text-align:center;background:#1e1e1e;color:#fff;}"
  "input{width:100%;padding:12px;margin:10px 0;box-sizing:border-box;border-radius:6px;border:none;font-size:16px;}"
  "button{background:#10C400;color:white;padding:15px;width:100%;border:none;border-radius:6px;font-size:18px;font-weight:bold;margin-top:15px;}</style></head>"
  "<body><h2>Watch Wi-Fi Setup</h2>"
  "<form action='/save' method='POST'>"
  "<input type='text' name='ssid' placeholder='Home Wi-Fi Name' maxlength='32' required><br>"
  "<input type='password' name='pass' placeholder='Password (Optional)' maxlength='63'><br>"
  "<button type='submit'>Save & Connect</button>"
  "</form></body></html>";

void loadWiFiCredentials() {
  Preferences prefs;
  prefs.begin("dev_config", true);
  g_wifi_ssid = prefs.getString("wifi_ssid", "");
  g_wifi_pass = prefs.getString("wifi_pass", "");
  prefs.end();
  Serial.printf("DEBUG: [NVS] Loaded Wi-Fi SSID: %s\n", g_wifi_ssid.c_str());
}

void saveWiFiCredentials(String ssid, String pass) {
  Preferences prefs;
  prefs.begin("dev_config", false);
  prefs.putString("wifi_ssid", ssid);
  prefs.putString("wifi_pass", pass);
  prefs.end();
  g_wifi_ssid = ssid;
  g_wifi_pass = pass;
  Serial.printf("DEBUG: [NVS] Saved New Wi-Fi SSID: %s\n", ssid.c_str());
}

static void portalSendError(const char* msg) {
  String body = "<html><body style='font-family:Arial;text-align:center;background:#1e1e1e;color:#ff6060;padding:50px;'><h2>";
  body += msg;
  body += "</h2><p><a style='color:#10C400' href='/'>Try again</a></p></body></html>";
  server.send(400, "text/html", body);
}

void handleRoot() {
  server.send(200, "text/html", portal_html);
}

void handleSave() {
  String ssid = server.arg("ssid");
  String pass = server.arg("pass");
  ssid.trim();

  if (ssid.length() == 0 || ssid.length() > 32) { portalSendError("Wi-Fi name must be 1-32 characters"); return; }
  if (pass.length() != 0 && (pass.length() < 8 || pass.length() > 63)) { portalSendError("Password must be empty or 8-63 characters"); return; }

  saveWiFiCredentials(ssid, pass);
  server.send(200, "text/html", "<html><body style='font-family:Arial;text-align:center;background:#1e1e1e;color:#10C400;padding:50px;'><h2>Wi-Fi Saved!</h2><p>You can close this window. The watch is reconnecting...</p></body></html>");
  pending_portal_stop = true; 
}

void startWiFiProvisioningPortal() {
  if (is_provisioning) return;

  static bool handlers_registered = false;   // WebServer::on() appends; register once
  if (!handlers_registered) {
    server.on("/", HTTP_GET, handleRoot);
    server.on("/save", HTTP_POST, handleSave);
    server.onNotFound(handleRoot); 
    handlers_registered = true;
  }

  snprintf(portal_password, sizeof(portal_password), "%08lu", (unsigned long)(esp_random() % 100000000UL));

  WiFi.mode(WIFI_AP);
  WiFi.softAP(PORTAL_AP_SSID, portal_password); 
  dnsServer.start(53, "*", WiFi.softAPIP()); 
  server.begin();
  
  is_provisioning = true;
  pending_portal_stop = false;
  portal_started_ms = millis();
  Serial.println("DEBUG: [PORTAL] Wi-Fi Hotspot Started (" PORTAL_AP_SSID ")");
}

void stopWiFiProvisioningPortal() {
  server.stop();
  dnsServer.stop();
  WiFi.softAPdisconnect(true);
  WiFi.mode(WIFI_OFF);
  is_provisioning = false;
  pending_portal_stop = false;
  Serial.println("DEBUG: [PORTAL] Wi-Fi Hotspot Stopped");
}

void serviceWiFiPortal() {
  if (is_provisioning) {
    dnsServer.processNextRequest();
    server.handleClient();
  }
}

bool portalTimedOut() {
  return is_provisioning && (millis() - portal_started_ms > PORTAL_TIMEOUT_MS);
}

#endif // WIFI_PORTAL_H
