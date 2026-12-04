// ============================================================
// SMART WATCH FIRMWARE - main sketch
//
// ESP32-S3 health watch: heart rate + SpO2 (MAX30102), temperature/humidity
// (AHT10), blood pressure (external monitor over UART), PCF85263A RTC,
// 240x240 GC9A01 touch display (LVGL + SquareLine UI), cloud upload and OTA.
// See README.md for the architecture diagram and a full description.
//
// Structure of this file (top to bottom):
//   CONFIGURATION & GLOBAL STATE   state machine enums, timing constants
//   STORED VALUES & QUEUE          persistent record queue (RTC_NOINIT memory)
//   WATCHDOG                       60 s loop watchdog helpers
//   LVGL SERVICE & HELPERS         display flush, touch read, toasts, timestamps
//   EVENT CALLBACKS                UI button/switch handlers (never block here)
//   OTA CORE LOGIC                 version check + firmware download
//   CLOUD SYNC LOGIC               per-field upload of the queue
//   BATTERY & CLOCK LOGIC          battery %, home-screen refresh
//   POWER MANAGEMENT               ACTIVE -> IDLE (light sleep) -> DEEP SLEEP
//   DEBUG SERIAL COMMANDS          r / b / n / h in the Serial Monitor
//   MAIN SETUP / MAIN LOOP
//
// Golden rule: loop() must never block for long. Every sensor, network and UI
// task is a small state machine polled from loop(); anything that must block
// (an HTTPS request) feeds the watchdog and keeps the UI alive in between.
// ============================================================

// ============================================================
// INCLUDES
// ============================================================
#include <TFT_eSPI.h>
#include <lvgl.h>
#include <Wire.h>
#include <CST816S.h>
#include <WiFi.h>
#include <HTTPClient.h>
#include <Update.h>
#include <ArduinoJson.h>
#include "ui.h" 

#include "esp_sleep.h"
#include "driver/gpio.h"
#include "driver/rtc_io.h"
#include "esp_ota_ops.h" 
#include "esp_task_wdt.h"

#include "config.h" 
#include "debug.h"
#include "ota.h"
#include "wifi_portal.h"  // <--- NEW: Captive Portal Module
#include "api_sync.h"
#include "rtc.h"
#include "temperature.h"
#include "SpO2.h"
#include "heart_rate.h"   
#include "battery.h"
#include "BP.h"

// ============================================================
// CONFIGURATION & GLOBAL STATE
// ============================================================
TFT_eSPI tft = TFT_eSPI();
CST816S touch(I2C_SDA_PIN, I2C_SCL_PIN, TOUCH_RST_PIN, TOUCH_INT_PIN);

enum SensorState { IDLE, MEASURING, COMPLETE, SENSOR_ERROR };
SensorState hr_state = IDLE, temp_state = IDLE, bp_state = IDLE;

#ifndef HR_MANUAL_TIMEOUT_MS
#define HR_MANUAL_TIMEOUT_MS 30000   
#endif
#ifndef HR_AUTO_TIMEOUT_MS
#define HR_AUTO_TIMEOUT_MS 20000   
#endif
#ifndef HR_AUTO_NOFINGER_MS
#define HR_AUTO_NOFINGER_MS 3000    
#endif
#ifndef HR_MANUAL_HINT_MS
#define HR_MANUAL_HINT_MS 3000    
#endif

unsigned long hr_meas_start = 0, hr_last_finger_ms = 0, hr_done_ms = 0;
bool hr_auto = false, hr_hint_shown = false;
int hr_live_shown = 0, spo2_live_shown = 0;

#ifndef SPO2_LABEL_FMT
#define SPO2_LABEL_FMT "%d%%"
#endif
#ifndef SPO2_GRACE_MS
#define SPO2_GRACE_MS 8000    
#endif

unsigned long temp_meas_start = 0, last_temp_poll = 0;
float last_temp_val = 0.0;
int temp_stable_count = 0;

unsigned long bp_last_activity = 0, bp_meas_start = 0;
bool bp_link_seen = false;   // monitor has sent data during this measurement      
#ifndef BP_TIMEOUT_MS
#define BP_TIMEOUT_MS 70000           
#endif

bool continuous_measuring = false;

#ifndef MEASURE_ALL_GAP_MS
#define MEASURE_ALL_GAP_MS 1500       
#endif
enum MeasureAllStage { MA_IDLE, MA_HR, MA_GAP, MA_TEMP, MA_DONE_WAIT };
MeasureAllStage ma_stage = MA_IDLE;
unsigned long ma_stage_ms = 0;
bool ma_hr_present = false, ma_hr_ok = false, ma_temp_ok = false;              

void update_clock_ui();               

enum PowerState { PWR_ACTIVE, PWR_IDLE };
PowerState power_state = PWR_ACTIVE;

bool is_charging = false, is_screen_on = true, display_asleep = false;
unsigned long last_activity_time = 0, idle_start_time = 0;
uint32_t last_lv_tick = 0;
int current_brightness = DEFAULT_BRIGHTNESS; 

int last_button_val = HIGH, button_state = HIGH;
unsigned long last_debounce = 0;

// Debounce: a press must read LOW steadily for this long to count.
#define BUTTON_DEBOUNCE_MS       50
// Shorter debounce for the press that woke the CPU from light sleep, so a quick
// tap isn't lost (the 50 ms window would expire after the finger is gone).
// Still long enough to reject brief glitches/noise on the line.
#define BUTTON_WAKE_DEBOUNCE_MS  15
bool woke_by_button = false;      // last light-sleep wake came from the button
bool loop_stall_skip = true;      // debug: skip one stall measurement (after sleep/boot)

lv_obj_t* current_screen = NULL;
unsigned long left_hr_screen_time = 0, left_temp_screen_time = 0;

bool is_wifi_on = false, wifi_connecting = false;
unsigned long wifi_start_time = 0;

enum SyncState {
    SYNC_IDLE,
    SYNC_START,
    SYNC_WAIT_WIFI,
    SYNC_EXECUTE
};

SyncState sync_state = SYNC_IDLE;
unsigned long sync_timer = 0;
uint32_t rtc_sync_baseline = 0;

bool trigger_ota_process = false;
unsigned long last_1sec_timer = 0, last_battery_timer = 0;
unsigned long last_auto_measure = 0, last_auto_sync = 0;

// ============================================================
// STORED VALUES & QUEUE
// ============================================================
RTC_DATA_ATTR int stored_hr = 0, stored_hum = 0, stored_spo2 = 0;
RTC_DATA_ATTR float stored_temp = 0.0;
RTC_DATA_ATTR int stored_bp_sys = 0, stored_bp_dia = 0, stored_bp_hr = 0;
float smoothed_batt_v = 0.0;
int stored_battery = 0;

// One queued measurement. Unused fields are 0. Each field is uploaded as its own
// reading; sent_mask records which ones the server has accepted, so a retry
// never re-sends a reading that already went through.
struct HealthRecord {
  uint32_t unix_time;   // RTC time of the measurement; 0 = RTC was not set yet
  uint32_t mono_s;      // mono_now_s() at measurement (used to date it later)
  float    temp;
  int16_t  hr, spo2, hum;
  int16_t  bp_sys, bp_dia, bp_hr;
  uint8_t  sent_mask;   // REC_* bits already uploaded
  uint8_t  mono_gen;    // monotonic-clock generation mono_s belongs to
};

enum : uint8_t {
  REC_HR = 1, REC_TEMP = 2, REC_HUM = 4, REC_SPO2 = 8,
  REC_BP_SYS = 16, REC_BP_DIA = 32, REC_BP_HR = 64
};

const int MAX_RECORDS = 120;

// RTC_NOINIT memory survives deep sleep AND software resets (OTA, reboot
// button), unlike RTC_DATA_ATTR which is re-initialised on every non-deep-sleep
// boot. The magic value detects garbage after power-on or a layout change.
#define QUEUE_MAGIC (0x51A70000UL ^ (uint32_t)sizeof(HealthRecord) ^ ((uint32_t)MAX_RECORDS << 8))
struct PersistentQueue {
  uint32_t magic;
  int32_t  count;
  uint32_t mono_at_sleep;   // mono_now_s() when entering deep sleep
  uint32_t sys_at_sleep;    // time(nullptr) when entering deep sleep (0 = n/a)
  uint8_t  mono_gen;
  HealthRecord rec[MAX_RECORDS];
};
RTC_NOINIT_ATTR PersistentQueue pq;

// Monotonic seconds that keep counting across light AND deep sleep (deep sleep
// duration comes from the ESP32 system clock, which runs on the RTC timer and is
// not touched by NTP while asleep). Restarts - with a new generation - after any
// other reset, so measurements taken before the RTC was set can still be dated.
uint32_t mono_base_s = 0;
uint32_t mono_now_s() { return mono_base_s + (uint32_t)(esp_timer_get_time() / 1000000ULL); }

lv_obj_t* toast_label = NULL;
lv_timer_t* toast_timer = NULL;

bool pending_version_check = false;
bool reboot_pending = false;
unsigned long reboot_requested_ms = 0;

// ============================================================
// WATCHDOG
// The loop task is watched: if loop() stops returning for LOOP_WDT_TIMEOUT_S
// (a hung driver, a stuck network call) the chip resets instead of staying
// frozen until the battery dies. The worst legitimate block is one HTTPS request
// (DNS ~4 s + connect 5 s + TLS handshake 10 s + response 8 s ~= 27 s), so long
// operations feed it between steps. The timer is paused during light sleep.
// ============================================================
#define LOOP_WDT_TIMEOUT_S 60
inline void wdt_feed() { esp_task_wdt_reset(); }

// ============================================================
// LVGL SERVICE & HELPERS
// ============================================================
void lvgl_service() {
  uint32_t now = millis();
  lv_tick_inc(now - last_lv_tick);
  last_lv_tick = now;
  lv_timer_handler();
}

// unix time -> "YYYY-MM-DDTHH:MM:SS+05:30" (TZ is set to IST in init_RTC)
bool format_iso_timestamp(uint32_t unix_time, char* buffer, size_t bufferSize) {
  if (buffer == nullptr || bufferSize == 0) return false;
  buffer[0] = '\0';
  if (unix_time == 0) return false;
  time_t t = (time_t)unix_time;
  struct tm local = {};
  if (localtime_r(&t, &local) == nullptr) return false;
  return strftime(buffer, bufferSize, "%Y-%m-%dT%H:%M:%S+05:30", &local) > 0;
}

void init_persistent_queue(esp_sleep_wakeup_cause_t wake_cause) {
  bool valid = pq.magic == QUEUE_MAGIC && pq.count >= 0 && pq.count <= MAX_RECORDS;
  if (!valid) {
    memset(&pq, 0, sizeof(pq));
    pq.magic = QUEUE_MAGIC;
    return;
  }
  if (wake_cause != ESP_SLEEP_WAKEUP_UNDEFINED && pq.sys_at_sleep != 0) {
    // Woke from deep sleep: continue the monotonic clock across the sleep.
    uint32_t now_sys = (uint32_t)time(nullptr);
    uint32_t slept = (now_sys >= pq.sys_at_sleep) ? now_sys - pq.sys_at_sleep : 0;
    mono_base_s = pq.mono_at_sleep + slept;
  } else {
    pq.mono_gen++;   // clock restarted: undated records from before can't be dated
  }
  pq.sys_at_sleep = 0;
}

// Give undated records a timestamp once the RTC is valid; drop the ones that
// can no longer be dated (taken before a reset, while the RTC was unset).
void backfill_record_timestamps() {
  RTC_Data now = readRTC();
  uint32_t mono = mono_now_s();
  int w = 0;
  for (int i = 0; i < pq.count; i++) {
    HealthRecord& r = pq.rec[i];
    if (r.unix_time == 0) {
      if (r.mono_gen != pq.mono_gen) {
        Serial.println("DEBUG: [QUEUE] Dropped undatable record");
        continue;
      }
      if (now.unixTime != 0 && mono >= r.mono_s) r.unix_time = now.unixTime - (mono - r.mono_s);
    }
    if (w != i) pq.rec[w] = r;
    w++;
  }
  pq.count = w;
}

// Append a record (oldest is dropped when full). Caller fills the fields.
HealthRecord& new_record() {
  if (pq.count >= MAX_RECORDS) {
    memmove(&pq.rec[0], &pq.rec[1], sizeof(HealthRecord) * (MAX_RECORDS - 1));
    pq.count = MAX_RECORDS - 1;
  }
  HealthRecord& r = pq.rec[pq.count++];
  memset(&r, 0, sizeof(r));
  r.unix_time = readRTC().unixTime;   // 0 if the RTC isn't set; dated later
  r.mono_s = mono_now_s();
  r.mono_gen = pq.mono_gen;
  return r;
}

void queue_record(int hr, float temp, int hum, int spo2) {
  HealthRecord& r = new_record();
  r.hr = hr; r.temp = temp; r.hum = hum; r.spo2 = spo2;
}

void queue_bp_record(int sys, int dia, int bp_hr) {
  HealthRecord& r = new_record();
  r.bp_sys = sys; r.bp_dia = dia; r.bp_hr = bp_hr;
}

void apply_brightness() {
  analogWrite(TFT_BL_PIN, map(constrain(current_brightness, 0, 100), 0, 100, 25, 255));
}

void my_disp_flush(lv_disp_drv_t *disp_drv, const lv_area_t *area, lv_color_t *color_p) {
  uint32_t w = (area->x2 - area->x1 + 1);
  uint32_t h = (area->y2 - area->y1 + 1);
  tft.startWrite();
  tft.setAddrWindow(area->x1, area->y1, w, h);
  tft.pushColors((uint16_t *)&color_p->full, w * h, true);
  tft.endWrite();
  lv_disp_flush_ready(disp_drv);
}

void my_touchpad_read(lv_indev_drv_t * indev_driver, lv_indev_data_t * data) {
  if (!is_screen_on) { data->state = LV_INDEV_STATE_RELEASED; return; }
  if (touch.available()) {
    data->state = LV_INDEV_STATE_PRESSED; 
    data->point.x = 239 - touch.data.y;
    data->point.y = touch.data.x;
    last_activity_time = millis(); 
  } else {
    data->state = LV_INDEV_STATE_RELEASED; 
  }
}

// One toast at a time, with one timer: a stale timer from an earlier toast must
// not delete the newer one early.
void hide_toast() {
  if (toast_timer != NULL) { lv_timer_del(toast_timer); toast_timer = NULL; }
  if (toast_label != NULL) { lv_obj_del(toast_label); toast_label = NULL; }
}

void show_toast(const char* msg) {
  if (power_state == PWR_IDLE) return;
  hide_toast();
  toast_label = lv_label_create(lv_layer_top());
  lv_obj_set_style_bg_color(toast_label, lv_color_black(), 0);
  lv_obj_set_style_bg_opa(toast_label, 200, 0);
  lv_obj_set_style_text_color(toast_label, lv_color_white(), 0);
  lv_obj_set_style_pad_all(toast_label, 10, 0);
  lv_obj_set_style_radius(toast_label, 10, 0);
  lv_label_set_text(toast_label, msg);
  lv_obj_align(toast_label, LV_ALIGN_TOP_MID, 0, 20);
  
  toast_timer = lv_timer_create([](lv_timer_t* timer){
    toast_timer = NULL;
    if (toast_label) { lv_obj_del(toast_label); toast_label = NULL; }
    lv_timer_del(timer);
  }, 3000, NULL);
}

void set_button_state(lv_obj_t* btn_obj, lv_obj_t* label_obj, bool is_measuring, uint32_t idle_color, uint32_t active_color) {
  if (is_measuring) {
    lv_label_set_text(label_obj, "Measuring...");
    lv_obj_set_style_bg_color(btn_obj, lv_color_hex(active_color), 0);
  } else {
    lv_label_set_text(label_obj, "Start\nMeasuring");
    lv_obj_set_style_bg_color(btn_obj, lv_color_hex(idle_color), 0);
  }
}

void update_status_icons() {
  if (lv_scr_act() != ui_Screen1) return;
  if (hr_state == MEASURING) lv_obj_clear_flag(ui_heartRateIndicator, LV_OBJ_FLAG_HIDDEN); else lv_obj_add_flag(ui_heartRateIndicator, LV_OBJ_FLAG_HIDDEN);
  if (temp_state == MEASURING) lv_obj_clear_flag(ui_tempAndHumidityIndicator, LV_OBJ_FLAG_HIDDEN); else lv_obj_add_flag(ui_tempAndHumidityIndicator, LV_OBJ_FLAG_HIDDEN);
  if (sync_state != SYNC_IDLE) lv_obj_clear_flag(ui_wifiIndicator, LV_OBJ_FLAG_HIDDEN); else lv_obj_add_flag(ui_wifiIndicator, LV_OBJ_FLAG_HIDDEN);
  if (bp_state == MEASURING) lv_obj_clear_flag(ui_BPMonitorIndicator, LV_OBJ_FLAG_HIDDEN); else lv_obj_add_flag(ui_BPMonitorIndicator, LV_OBJ_FLAG_HIDDEN);
}

// ============================================================
// EVENT CALLBACKS 
// ============================================================
bool is_hr_screen(lv_obj_t* scr) { return scr == ui_Screen2 || scr == ui_Screen3; }
void set_hr_buttons(bool measuring) {
  set_button_state(ui_buttonHeart, ui_StartMeasure2, measuring, 0xFA4040, 0x880000);
  set_button_state(ui_buttonSpO2,  ui_StartMeasure3, measuring, 0x199010, 0x0B4A08);
}

void begin_hr_measurement(bool auto_mode) {
  if (hr_state == MEASURING) return;
  if (!heart_sensor_ok()) init_HEART();
  if (!heart_sensor_ok()) { if (!auto_mode) show_toast("HR sensor not found"); return; }
  
  hr_state = MEASURING; hr_auto = auto_mode; hr_meas_start = millis();
  hr_last_finger_ms = millis(); hr_hint_shown = false; hr_live_shown = 0; spo2_live_shown = 0; hr_done_ms = 0;
  start_HEART();
  if (!auto_mode) { set_hr_buttons(true); lv_label_set_text(ui_heartRateLive, "--"); lv_label_set_text(ui_SpO2Live, "--"); }
}

void finish_hr_measurement(bool hr_ok, bool spo2_ok, const char* fail_toast) {
  stop_HEART(); hr_state = IDLE; set_hr_buttons(false);
  if (ma_stage == MA_HR) ma_hr_ok = (hr_ok || spo2_ok);

  if (hr_ok) { stored_hr = heart_result(); lv_label_set_text_fmt(ui_heartRateLive, "%d", stored_hr); } else { lv_label_set_text(ui_heartRateLive, "--"); }
  if (spo2_ok) { stored_spo2 = spo2_result(); lv_label_set_text_fmt(ui_SpO2Live, SPO2_LABEL_FMT, stored_spo2); } else { lv_label_set_text(ui_SpO2Live, "--"); }

  if (hr_ok || spo2_ok) {
    queue_record(hr_ok ? stored_hr : 0, 0.0f, 0, spo2_ok ? stored_spo2 : 0);
    if (!hr_auto) {
      if (hr_ok && !spo2_ok) show_toast("SpO2 not measured"); else if (!hr_ok && spo2_ok) show_toast("HR not measured");
    }
  } else if (fail_toast && !hr_auto) show_toast(fail_toast);
}

void start_hr_measurement(lv_event_t * e) { begin_hr_measurement(false); if (hr_state == MEASURING && !hr_auto) set_hr_buttons(true); }

void begin_temp_measurement() {
  if (temp_state != MEASURING) {
    if (!aht10_present()) init_AHT10();            // retry a sensor that failed earlier (bounded)
    if (!aht10_present()) { show_toast("Temp sensor not found"); return; }
    temp_state = MEASURING; temp_meas_start = millis(); last_temp_poll = 0; temp_stable_count = 0; last_temp_val = 0.0;
    set_button_state(ui_buttonTemp, ui_StartMeasure5, true, 0xB25100, 0x602000);
    lv_label_set_text(ui_tempLive, "--"); lv_label_set_text(ui_humLive, "--");
  }
}
void start_temp_measurement(lv_event_t * e) { begin_temp_measurement(); }

void start_bp_measurement(lv_event_t * e) {
  if (bp_state != MEASURING) {
    bp_state = MEASURING; bp_last_activity = millis(); bp_meas_start = millis(); bp_link_seen = false;         
    init_BP(); 
    set_button_state(ui_buttonBP, ui_StartMeasure4, true, 0x007E79, 0x004040);
    lv_label_set_text(ui_sysLive, "--"); lv_label_set_text(ui_diaLive, "--"); lv_label_set_text(ui_heartRateLiveBP, "-- BPM");
  }
}

void continuous_toggle_event(lv_event_t * e) {
  lv_obj_t * sw = lv_event_get_target(e);
  continuous_measuring = lv_obj_has_state(sw, LV_STATE_CHECKED);
  last_activity_time = millis();
  if (continuous_measuring) { last_auto_measure = millis() - (AUTO_MEASURE_INTERVAL_MINUTES * 60000UL); show_toast("Continuous ON"); } 
  else { show_toast("Continuous OFF"); }
}

void set_measure_all_button(bool busy) {
  if (busy) { lv_label_set_text(ui_measureAllText, "MEASURING..."); lv_obj_set_style_bg_color(ui_measureAllButton, lv_color_hex(0x0A6A00), 0); } 
  else { lv_label_set_text(ui_measureAllText, "MEASURE ALL"); lv_obj_set_style_bg_color(ui_measureAllButton, lv_color_hex(0x10C400), 0); }
}

void start_measure_all_event(lv_event_t * e) {
  if (ma_stage != MA_IDLE) { show_toast("Already measuring"); return; }
  if (hr_state == MEASURING || temp_state == MEASURING) { show_toast("Measurement in progress"); return; }

  ma_hr_ok = false; ma_temp_ok = false; set_measure_all_button(true);
  if (!heart_sensor_ok()) init_HEART();
  ma_hr_present = heart_sensor_ok();

  if (ma_hr_present) {
    begin_hr_measurement(false);                 
    if (hr_state == MEASURING) { ma_stage = MA_HR; show_toast("Measuring HR/SpO2..."); return; }
    ma_hr_present = false;                       
  }
  show_toast("HR sensor not found - skipping");
  ma_stage = MA_GAP; ma_stage_ms = millis();
}

void finish_measure_all() {
  ma_stage = MA_IDLE; set_measure_all_button(false); update_clock_ui(); update_status_icons(); last_activity_time = millis();
  const char* msg;
  if (ma_hr_ok && ma_temp_ok) msg = "Measure All complete";
  else if (!ma_hr_present && ma_temp_ok) msg = "Done: HR sensor skipped";
  else if (!ma_hr_ok && !ma_temp_ok) msg = "Measure All failed";
  else msg = "Done: some readings failed";
  show_toast(msg);
}

// Start connecting to the saved network (non-blocking; loop() watches the result)
void wifi_connect_start() {
  is_wifi_on = true;
  lv_obj_add_state(ui_wifiSwitch, LV_STATE_CHECKED);
  WiFi.mode(WIFI_STA);
  WiFi.begin(g_wifi_ssid.c_str(), g_wifi_pass.c_str());
  wifi_connecting = true;
  wifi_start_time = millis();
}

void wifi_toggle(lv_event_t * e) {
  lv_obj_t * sw = lv_event_get_target(e);
  bool want_on = lv_obj_has_state(sw, LV_STATE_CHECKED);
  if (is_provisioning) {
    show_toast("Finish Wi-Fi setup first");
    if (want_on) lv_obj_clear_state(sw, LV_STATE_CHECKED); else lv_obj_add_state(sw, LV_STATE_CHECKED);
    return;
  }
  if (want_on) {
    if (g_wifi_ssid == "") {
      show_toast("No Wi-Fi Setup!");
      is_wifi_on = false;
      lv_obj_clear_state(ui_wifiSwitch, LV_STATE_CHECKED);
      return;
    }
    show_toast("Wi-Fi Connecting...");
    wifi_connect_start();
  } else {
    is_wifi_on = false;
    show_toast("Wi-Fi OFF");
    cloudSessionClose();
    WiFi.disconnect(true, true);
    WiFi.mode(WIFI_OFF);
    wifi_connecting = false;
  }
}

// Restart from loop() after 1 s so the toast actually gets drawn first
void reboot_button_cb(lv_event_t * e) {
  show_toast("Rebooting Watch...");
  reboot_pending = true;
  reboot_requested_ms = millis();
}

// SCREEN 10 SETUP BINDINGS
void start_provisioning_cb(lv_event_t * e) {
  if (is_provisioning) { show_toast("Hotspot already active"); return; }
  if (sync_state != SYNC_IDLE || trigger_ota_process) { show_toast("Busy - try again shortly"); return; }

  // The hotspot replaces station mode
  if (is_wifi_on) {
    cloudSessionClose();
    is_wifi_on = false; wifi_connecting = false;
    lv_obj_clear_state(ui_wifiSwitch, LV_STATE_CHECKED);
  }
  startWiFiProvisioningPortal();

  if (ui_wifihotspotinstructions) {
    char buf[160];
    snprintf(buf, sizeof(buf),
             "1. Connect phone to\n'" PORTAL_AP_SSID "'\nPassword: %s\n\n2. Open browser to\n192.168.4.1\n\n3. Enter Home Wi-Fi",
             portal_password);
    lv_textarea_set_text(ui_wifihotspotinstructions, buf);
  }
  show_toast("Hotspot Active");
}
void cancel_provisioning_cb(lv_event_t * e) {
  if (!is_provisioning) return;
  stopWiFiProvisioningPortal();
  show_toast("Hotspot Cancelled");
}

void brightness_slider_event_cb(lv_event_t * e) {
  lv_obj_t * slider = lv_event_get_target(e);
  current_brightness = (int)lv_slider_get_value(slider);
  apply_brightness();
}

// Never block inside an LVGL callback: the version check runs from loop().
void screen8_loaded_cb(lv_event_t * e) {
  lv_label_set_text(ui_currentVersionNumber, currentFirmwareVersion);
  if (is_wifi_on && WiFi.status() == WL_CONNECTED) {
    lv_label_set_text(ui_latestVersionNumber, "Checking...");
    pending_version_check = true;
  } else { lv_label_set_text(ui_latestVersionNumber, "No WiFi"); }
}
void screen8_unloaded_cb(lv_event_t * e) { _ui_opacity_set(ui_Popup1, 0); _ui_opacity_set(ui_Popup2, 0); }
void ota_confirm_event_cb(lv_event_t * e) { trigger_ota_process = true; }

// ============================================================
// OTA CORE LOGIC
// ============================================================
// TLS client for GitHub requests with a bounded handshake (the default is 120 s,
// longer than the watchdog). TODO: certificate validation.
static void prepare_tls_client(WiFiClientSecure& client) { client.setInsecure(); client.setHandshakeTimeout(10); }

String fetchLatestVersion() {
  WiFiClientSecure client; prepare_tls_client(client);
  HTTPClient http; http.setConnectTimeout(5000); http.setTimeout(8000); http.begin(client, versionUrl);
  if (http.GET() == HTTP_CODE_OK) { String latest = http.getString(); latest.trim(); http.end(); return latest; }
  http.end(); return "";
}
bool startOTAUpdate(WiFiClient* client, int contentLength) {
  if (!Update.begin(contentLength)) return false;
  size_t written = 0; int progress = 0, lastProgress = 0; unsigned long lastDataTime = millis();
  while (written < contentLength) {
    if (client->available()) {
      uint8_t buffer[128]; size_t len = client->read(buffer, sizeof(buffer));
      if (len > 0) {
        Update.write(buffer, len); written += len; progress = (written * 100) / contentLength;
        if (progress != lastProgress) {
          lv_slider_set_value(ui_upgradeProgressBarPopUp, progress, LV_ANIM_OFF);
          char buf[32]; sprintf(buf, "UPGRADING: %d%%", progress); lv_label_set_text(ui_UpgradingTextPopUp, buf);
          lvgl_service(); lastProgress = progress;
        }
      }
      lastDataTime = millis();
    }
    if (millis() - lastDataTime > 15000) { Update.abort(); return false; }
    yield(); wdt_feed();
  }
  return (written == contentLength) ? Update.end() : false;
}
void downloadAndApplyFirmware(String targetVersion) {
  WiFiClientSecure client; prepare_tls_client(client);
  HTTPClient http; http.setFollowRedirects(HTTPC_STRICT_FOLLOW_REDIRECTS); http.setConnectTimeout(5000); http.setTimeout(15000);
  String dynamicUrl = firmwareBaseUrl + targetVersion + firmwareFilename;
  http.begin(client, dynamicUrl);
  wdt_feed();
  int httpCode = http.GET();
  if (httpCode == HTTP_CODE_OK) {
    int contentLength = http.getSize();
    if (contentLength > 0) {
      WiFiClient* stream = http.getStreamPtr();
      if (startOTAUpdate(stream, contentLength)) {
        lv_label_set_text(ui_UpgradingTextPopUp, "SUCCESS! RESTARTING..."); lvgl_service(); delay(2000); ESP.restart();
      } else { lv_label_set_text(ui_UpgradingTextPopUp, "UPDATE FAILED!"); }
    } else { lv_label_set_text(ui_UpgradingTextPopUp, "INVALID SIZE!"); }
  } else { lv_label_set_text(ui_UpgradingTextPopUp, "DOWNLOAD FAILED!"); }
  lvgl_service(); http.end();
  lv_timer_create([](lv_timer_t* t){ _ui_opacity_set(ui_Popup1, 0); lv_timer_del(t); }, 3000, NULL);
}

// ============================================================
// CLOUD SYNC LOGIC
// ============================================================
#define SYNC_MAX_CONSECUTIVE_FAILS 3   // stop early when the network/server is down

static bool upload_reading(const char* key, float value, bool as_int, const char* ts,
                           const char* extra_key = nullptr, const char* extra_val = nullptr) {
  StaticJsonDocument<128> doc;
  if (as_int) doc[key] = (int)value; else doc[key] = value;
  if (extra_key) doc[extra_key] = extra_val;
  doc["recorded_at"] = ts;
  return sendReadingToCloud(doc);
}

static uint8_t record_fields(const HealthRecord& r) {
  uint8_t f = 0;
  if (r.hr > 0) f |= REC_HR;
  if (r.temp > 0.0f) f |= REC_TEMP;
  if (r.hum > 0) f |= REC_HUM;
  if (r.spo2 > 0) f |= REC_SPO2;
  if (r.bp_sys > 0 && r.bp_dia > 0) f |= REC_BP_SYS | REC_BP_DIA;
  if (r.bp_hr > 0) f |= REC_BP_HR;
  return f;
}

static bool upload_field(const HealthRecord& r, uint8_t field, const char* ts) {
  switch (field) {
    case REC_HR:     return upload_reading("heart_rate", r.hr, true, ts);
    case REC_TEMP:   return upload_reading("temp", r.temp, false, ts);
    case REC_HUM:    return upload_reading("humidity", r.hum, true, ts);
    case REC_SPO2:   return upload_reading("spo2", r.spo2, true, ts);
    case REC_BP_SYS: return upload_reading("bp_value", r.bp_sys, true, ts, "bp_type", "systolic");
    case REC_BP_DIA: return upload_reading("bp_value", r.bp_dia, true, ts, "bp_type", "diastolic");
    case REC_BP_HR:  return upload_reading("heart_rate", r.bp_hr, true, ts, "source", "bp_monitor");
    default:         return true;
  }
}

// Uploads the queue. `pump` (may be null) runs between uploads: it keeps the UI
// responsive and feeds the watchdog; returning false aborts the sync.
// Returns true only if nothing is left pending.
bool performHistoricalCloudSync(bool (*pump)()) {
  bool aborted = false;
  backfill_record_timestamps();
  bool complete = true;
  int consecutive_fails = 0;

  for (int i = 0; i < pq.count && consecutive_fails < SYNC_MAX_CONSECUTIVE_FAILS && !aborted; i++) {
    HealthRecord& r = pq.rec[i];
    char ts[32];
    if (!format_iso_timestamp(r.unix_time, ts, sizeof(ts))) { complete = false; continue; } // not dated yet

    uint8_t todo = record_fields(r) & ~r.sent_mask;
    for (uint8_t bit = 1; bit != 0 && todo != 0; bit <<= 1) {
      if (!(todo & bit)) continue;
      if (consecutive_fails >= SYNC_MAX_CONSECUTIVE_FAILS) break;
      if (upload_field(r, bit, ts)) { r.sent_mask |= bit; consecutive_fails = 0; }
      else { complete = false; consecutive_fails++; }
      todo &= ~bit;
      if (pump && !pump()) { aborted = true; break; }
    }
  }
  if (consecutive_fails >= SYNC_MAX_CONSECUTIVE_FAILS || aborted) complete = false;

  // Remove fully uploaded records
  int w = 0;
  for (int i = 0; i < pq.count; i++) {
    uint8_t f = record_fields(pq.rec[i]);
    if ((pq.rec[i].sent_mask & f) == f) continue;
    if (w != i) pq.rec[w] = pq.rec[i];
    w++;
  }
  pq.count = w;
  cloudSessionClose();
  return complete;
}

bool sync_pump() { wdt_feed(); if (power_state == PWR_ACTIVE) lvgl_service(); return true; }

// ============================================================
// BATTERY & CLOCK LOGIC
// ============================================================
void update_battery() {
  float total_v = 0;
  for(int i = 0; i < 10; i++) { uint32_t adc_mv = analogReadMilliVolts(BATTERY_ADC_PIN); total_v += (adc_mv / 1000.0); }
  float raw_batt_v = (total_v / 10.0) * VOLTAGE_DIVIDER_RATIO;
  if (raw_batt_v >= 4.22) is_charging = true; else is_charging = false;
  if (smoothed_batt_v == 0.0) smoothed_batt_v = raw_batt_v; 
  smoothed_batt_v = (smoothed_batt_v * 0.8) + (raw_batt_v * 0.2);
  stored_battery = calculateBatteryPercentage(smoothed_batt_v);
}

// True when the battery is too low for Wi-Fi transmit peaks (sync / OTA).
// Charging: always allowed. A reading near 0 V means no battery is connected
// (bench, USB power only) - also allowed, so development isn't blocked.
bool battery_too_low_for_wifi(int min_percent) {
  if (is_charging) return false;
  if (smoothed_batt_v < 2.5f) return false;   // no battery on the divider
  return stored_battery < min_percent;
}

void update_clock_ui() {
  RTC_Data current = readRTC();

  if (lv_scr_act() == ui_Screen1) {
    if (current.unixTime == 0) { lv_label_set_text(ui_time, "--:--"); lv_label_set_text(ui_date, "--"); }  // RTC not set yet
    else { lv_label_set_text_fmt(ui_time, "%02d:%02d", current.hour, current.minute); lv_label_set_text_fmt(ui_date, "%02d", current.day); }
    if (stored_hr > 0) { lv_label_set_text_fmt(ui_lastHeartRate, "%d", stored_hr); lv_arc_set_value(ui_heartRateArc, stored_hr); }
    if (stored_spo2 > 0) { lv_label_set_text_fmt(ui_lastSpO2Value, SPO2_LABEL_FMT, stored_spo2); lv_arc_set_value(ui_spO2Arc, stored_spo2); }
    if (stored_temp != 0.0 || stored_hum != 0) { char temp_buf[10]; dtostrf(stored_temp, 4, 1, temp_buf); lv_label_set_text_fmt(ui_lastBodyTempValue, "%s°C", temp_buf); lv_label_set_text_fmt(ui_lastHumidityValue, "%d%%", stored_hum); }
    if (stored_battery > 0) {
      if (is_charging) { lv_label_set_text_fmt(ui_batteryPercentage, LV_SYMBOL_CHARGE " %d", stored_battery); lv_obj_set_style_text_color(ui_batteryPercentage, lv_color_hex(0x00FF00), 0); } 
      else { lv_label_set_text_fmt(ui_batteryPercentage, "%d", stored_battery); lv_obj_set_style_text_color(ui_batteryPercentage, lv_color_hex(0xFFFFFF), 0); }
      lv_arc_set_value(ui_batteryArc, stored_battery);
    }
  }
}

// ============================================================
// POWER MANAGEMENT
// ============================================================
// Human-readable reason sleep is blocked (debug); "" if not blocked
const char* sleep_inhibit_reason() {
  if (hr_state == MEASURING) return "HR measuring";
  if (temp_state == MEASURING) return "temp measuring";
  if (bp_state == MEASURING) return "BP measuring";
  if (sync_state != SYNC_IDLE) return "cloud sync";
  if (trigger_ota_process) return "OTA";
  if (wifi_connecting) return "Wi-Fi connecting";
  if (ma_stage != MA_IDLE) return "Measure All";
  if (is_provisioning) return "setup hotspot";
  if (reboot_pending) return "reboot pending";
  if (pending_version_check) return "version check";
  return "";
}

bool sleep_inhibited() {
  return hr_state == MEASURING || temp_state == MEASURING || bp_state == MEASURING ||
         sync_state != SYNC_IDLE || trigger_ota_process || wifi_connecting ||
         ma_stage != MA_IDLE || is_provisioning || // Prevents sleep during Wi-Fi setup
         reboot_pending || pending_version_check;
}

void display_sleep() {
  if (display_asleep) return;
  tft.writecommand(0x28); delay(10); tft.writecommand(0x10); delay(10);
  display_asleep = true;
}
void display_wake() {
  if (!display_asleep) return;
  tft.writecommand(0x11); delay(120); tft.writecommand(0x29); delay(20);
  display_asleep = false;
}
void wifi_force_off_for_idle() {
  if (is_wifi_on && sync_state == SYNC_IDLE && !is_provisioning) {
    cloudSessionClose();
    WiFi.disconnect(true, true); WiFi.mode(WIFI_OFF); is_wifi_on = false; wifi_connecting = false;
    lv_obj_clear_state(ui_wifiSwitch, LV_STATE_CHECKED);  
  }
}
void enter_idle() {
  if (power_state == PWR_IDLE) return;
  hide_toast();
  wifi_force_off_for_idle();
  analogWrite(TFT_BL_PIN, 0); display_sleep();
  power_state = PWR_IDLE; is_screen_on = false; idle_start_time = millis();
  PWR_LOG("ACTIVE -> IDLE (screen off). Deep sleep in %lu s%s", DEEP_SLEEP_TIMEOUT_MS / 1000,
          continuous_measuring ? " - NO: continuous measuring is ON" : "");
}
void wake_to_active() {
  if (power_state == PWR_ACTIVE) return;
  PWR_LOG("IDLE -> ACTIVE (screen on), was idle %lu ms", millis() - idle_start_time);
  display_wake(); apply_brightness();
  power_state = PWR_ACTIVE; is_screen_on = true; last_activity_time = millis(); last_lv_tick = millis();
  lv_obj_invalidate(lv_scr_act()); update_clock_ui(); update_status_icons();
}
// A press during the final sync must not be lost. The sync blocks for seconds at
// a time, so the press is latched by an interrupt instead of being polled.
static volatile bool button_irq_pressed = false;
static void IRAM_ATTR button_irq() { button_irq_pressed = true; }

static bool final_sync_pump() {               // false = button pressed, abort
  wdt_feed();
  return !button_irq_pressed && digitalRead(BUTTON_PIN) == HIGH;
}

// Uploads pending readings before deep sleep. Returns false if the user pressed
// the button meanwhile, i.e. deep sleep should be cancelled.
bool final_sync_before_deep_sleep() {
  if (pq.count == 0 || g_wifi_ssid == "") return true;
  if (battery_too_low_for_wifi(LOW_BATTERY_SYNC_PERCENT)) {
    PWR_LOG("final sync skipped: battery %d%% < %d%% (readings stay queued)", stored_battery, LOW_BATTERY_SYNC_PERCENT);
    return true;
  }

  button_irq_pressed = false;
  attachInterrupt(digitalPinToInterrupt(BUTTON_PIN), button_irq, FALLING);

  WiFi.mode(WIFI_STA);
  WiFi.begin(g_wifi_ssid.c_str(), g_wifi_pass.c_str());

  unsigned long started = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - started < 10000UL && final_sync_pump()) {
    delay(50);
  }
  if (WiFi.status() == WL_CONNECTED && final_sync_pump()) {
    performHistoricalCloudSync(final_sync_pump);
  }

  WiFi.disconnect(true, true);
  WiFi.mode(WIFI_OFF);
  detachInterrupt(digitalPinToInterrupt(BUTTON_PIN));
  return final_sync_pump();
}

// The user pressed the button while we were preparing for deep sleep: go back
// to Active instead, and swallow that press so loop() doesn't treat it as a new
// "go to Idle" press.
void cancel_deep_sleep() {
  PWR_LOG("deep sleep CANCELLED by button press");
  wake_to_active();
  int level = digitalRead(BUTTON_PIN);
  button_state = level; last_button_val = level; last_debounce = millis();
}

void enter_deep_sleep() {
  stop_HEART(); if (bp_state == MEASURING) stop_BP(); aht.cancel(); hr_state = IDLE; temp_state = IDLE; bp_state = IDLE;
#if DEEP_SLEEP_FINAL_SYNC
  if (!final_sync_before_deep_sleep()) { cancel_deep_sleep(); return; }
#endif
  WiFi.disconnect(true, true); WiFi.mode(WIFI_OFF);
  analogWrite(TFT_BL_PIN, 0); display_sleep();
  // Touch controller into its deep-standby mode (register 0xA5 = 0x03). Only a
  // reset wakes it, which touch.begin() does in setup() after the wake-up. Its
  // RST pin is held HIGH during deep sleep so it can't float and reset the chip.
  detachInterrupt(digitalPinToInterrupt(TOUCH_INT_PIN));
  touch.sleep();
  digitalWrite(TFT_CS_PIN, HIGH); pinMode(TFT_RST_PIN, OUTPUT); digitalWrite(TFT_RST_PIN, HIGH);
  gpio_hold_en((gpio_num_t)TFT_BL_PIN); gpio_hold_en((gpio_num_t)TFT_CS_PIN); gpio_hold_en((gpio_num_t)TFT_RST_PIN);
  gpio_hold_en((gpio_num_t)TOUCH_RST_PIN); gpio_deep_sleep_hold_en();
  unsigned long t = millis(); while (digitalRead(BUTTON_PIN) == LOW && millis() - t < 3000) delay(10);  
  esp_sleep_pd_config(ESP_PD_DOMAIN_RTC_PERIPH, ESP_PD_OPTION_ON);
  esp_sleep_enable_ext0_wakeup((gpio_num_t)BUTTON_PIN, 0); rtc_gpio_pullup_en((gpio_num_t)BUTTON_PIN); rtc_gpio_pulldown_dis((gpio_num_t)BUTTON_PIN);
  // Let the monotonic clock continue across deep sleep (see init_persistent_queue)
  pq.mono_at_sleep = mono_now_s(); pq.sys_at_sleep = (uint32_t)time(nullptr);
  PWR_LOG("entering DEEP SLEEP (queue=%d records). Press button to wake (reboots).", (int)pq.count);
  serial_flush_bounded(); esp_deep_sleep_start();   // NOT Serial.flush(): can hang forever
}
void light_sleep_ms(uint32_t ms) {
  esp_sleep_enable_timer_wakeup((uint64_t)ms * 1000ULL);
  gpio_wakeup_enable((gpio_num_t)BUTTON_PIN, GPIO_INTR_LOW_LEVEL);
  esp_sleep_enable_gpio_wakeup();
  PWR_LOG("light sleep for up to %lu ms", (unsigned long)ms);
  serial_flush_bounded();         // NOT Serial.flush(): it can hang forever (core 2.0.12 HWCDC)
  uint32_t t0 = millis();
  esp_light_sleep_start();
  woke_by_button = (esp_sleep_get_wakeup_cause() == ESP_SLEEP_WAKEUP_GPIO);
  PWR_LOG("light sleep ended after %lu ms, cause=%s, button=%s", (unsigned long)(millis() - t0),
          woke_by_button ? "BUTTON" : "timer", digitalRead(BUTTON_PIN) == LOW ? "LOW(pressed)" : "HIGH");
  loop_stall_skip = true;
  gpio_wakeup_disable((gpio_num_t)BUTTON_PIN); esp_sleep_disable_wakeup_source(ESP_SLEEP_WAKEUP_GPIO); esp_sleep_disable_wakeup_source(ESP_SLEEP_WAKEUP_TIMER);
}
static uint32_t remaining_ms(unsigned long start, unsigned long period) { unsigned long el = millis() - start; return (el >= period) ? 0 : (uint32_t)(period - el); }
void idle_power_step() {
  wifi_force_off_for_idle();
  if (sleep_inhibited() || button_state == LOW || digitalRead(BUTTON_PIN) != button_state) { delay(5); return; }
#if DEBUG_NO_SLEEP
  delay(5); return;               // debug: stay awake so USB serial keeps working
#endif
  uint32_t next = 0xFFFFFFFFUL;
#if DEEP_SLEEP_ENABLED
  if (!continuous_measuring) {
    if (millis() - idle_start_time >= DEEP_SLEEP_TIMEOUT_MS) { enter_deep_sleep(); return; }
    next = remaining_ms(idle_start_time, DEEP_SLEEP_TIMEOUT_MS);
  }
#endif
  uint32_t s = remaining_ms(last_auto_sync, AUTO_SYNC_INTERVAL_MINUTES * 60000UL); if (s < next) next = s;
  if (continuous_measuring) { uint32_t m = remaining_ms(last_auto_measure, AUTO_MEASURE_INTERVAL_MINUTES * 60000UL); if (m < next) next = m; }
  if (next < 20) { delay(5); return; }
  light_sleep_ms(next + 5);   
}

// ============================================================
// DEBUG SERIAL COMMANDS  (type a letter in Serial Monitor + Enter)
// ============================================================
void debug_print_button_status() {
  Serial.println(F("----------- BUTTON / POWER -----------"));
  Serial.printf("GPIO%d raw=%s debounced=%s woke_by_button=%d\n", BUTTON_PIN,
                digitalRead(BUTTON_PIN) == LOW ? "LOW" : "HIGH", button_state == LOW ? "LOW" : "HIGH", woke_by_button);
  Serial.printf("power=%s screen=%s brightness=%d%%\n", power_state == PWR_ACTIVE ? "ACTIVE" : "IDLE",
                is_screen_on ? "on" : "off", current_brightness);
  Serial.printf("last activity %lu ms ago (idle after %lu ms)\n", millis() - last_activity_time, IDLE_TIMEOUT_MS);
  if (power_state == PWR_IDLE)
    Serial.printf("idle for %lu ms (deep sleep after %lu ms, continuous=%d)\n", millis() - idle_start_time, DEEP_SLEEP_TIMEOUT_MS, continuous_measuring);
  const char* r = sleep_inhibit_reason();
  Serial.printf("sleep blocked by: %s\n", *r ? r : "nothing");
  Serial.printf("DEBUG_NO_SLEEP=%d DEEP_SLEEP_ENABLED=%d\n", DEBUG_NO_SLEEP, DEEP_SLEEP_ENABLED);
  Serial.println(F("--------------------------------------"));
}

void debug_serial_commands() {
  while (Serial.available()) {
    char c = Serial.read();
    switch (c) {
      case 'r': case 'R': rtcDebugDump(); break;
      case 'b': case 'B': debug_print_button_status(); break;
      case 'n': case 'N':
        if (sync_state == SYNC_IDLE) { sync_state = SYNC_START; Serial.println("Sync started (Wi-Fi + NTP + upload)"); }
        else Serial.println("Sync already running");
        break;
      case 'h': case 'H': case '?':
        Serial.println("Commands: r=RTC dump  b=button/power status  n=start sync (NTP+upload)  h=help");
        break;
      default: break;   // ignore newlines etc.
    }
  }
}

// ============================================================
// MAIN SETUP
// ============================================================
void setup() {
  // Watch the loop task (setup() runs in it too). Re-initialising updates the
  // core's default 5 s timeout.
  esp_task_wdt_init(LOOP_WDT_TIMEOUT_S, true);
  esp_task_wdt_add(NULL);
  gpio_deep_sleep_hold_dis(); gpio_hold_dis((gpio_num_t)TFT_BL_PIN); gpio_hold_dis((gpio_num_t)TFT_CS_PIN); gpio_hold_dis((gpio_num_t)TFT_RST_PIN);
  gpio_hold_dis((gpio_num_t)TOUCH_RST_PIN);
  setCpuFrequencyMhz(ACTIVE_CPU_MHZ); Serial.begin(115200);

  esp_sleep_wakeup_cause_t wake_cause = esp_sleep_get_wakeup_cause();
  if (wake_cause != ESP_SLEEP_WAKEUP_UNDEFINED) { rtc_gpio_deinit((gpio_num_t)BUTTON_PIN); }
  init_persistent_queue(wake_cause);
  PWR_LOG("BOOT: wake cause=%d (%s), button=%s, queue=%d records", (int)wake_cause,
          wake_cause == ESP_SLEEP_WAKEUP_EXT0 ? "button, from deep sleep" : wake_cause == ESP_SLEEP_WAKEUP_UNDEFINED ? "power-on/reset" : "other",
          digitalRead(BUTTON_PIN) == LOW ? "LOW(pressed)" : "HIGH", (int)pq.count);

  initDeviceCredentials(); 
  loadWiFiCredentials(); // Load dynamic Wi-Fi SSID/PASS from NVS
  
  pinMode(BUTTON_PIN, INPUT_PULLUP); last_button_val = digitalRead(BUTTON_PIN); button_state = last_button_val;
  pinMode(TFT_BL_PIN, OUTPUT); digitalWrite(TFT_BL_PIN, LOW);

  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);
  delay(100);

  init_RTC();

  init_AHT10();
  init_BATTERY();
  init_HEART();
  stop_HEART();

  tft.begin(); tft.setRotation(3); touch.begin();
  
  lv_init();
  static lv_disp_draw_buf_t draw_buf; static lv_color_t buf[240 * 60]; 
  lv_disp_draw_buf_init(&draw_buf, buf, NULL, 240 * 60);
  static lv_disp_drv_t disp_drv; lv_disp_drv_init(&disp_drv);
  disp_drv.hor_res = 240; disp_drv.ver_res = 240; disp_drv.flush_cb = my_disp_flush; disp_drv.draw_buf = &draw_buf;
  lv_disp_drv_register(&disp_drv);
  static lv_indev_drv_t indev_drv; lv_indev_drv_init(&indev_drv);
  indev_drv.type = LV_INDEV_TYPE_POINTER; indev_drv.read_cb = my_touchpad_read; 
  lv_indev_drv_register(&indev_drv);
  
  ui_init();
  current_screen = ui_Screen1;
  lv_label_set_text(ui_heartRateLive, "--"); lv_label_set_text(ui_sysLive, "--"); lv_label_set_text(ui_diaLive, "--"); lv_label_set_text(ui_heartRateLiveBP, "-- BPM"); lv_label_set_text(ui_tempLive, "--"); lv_label_set_text(ui_humLive, "--"); lv_label_set_text(ui_SpO2Live, "--"); lv_label_set_text(ui_lastSpO2Value, "--"); lv_arc_set_value(ui_spO2Arc, 0);

  lv_obj_add_event_cb(ui_buttonHeart, start_hr_measurement, LV_EVENT_CLICKED, NULL);
  lv_obj_add_event_cb(ui_buttonSpO2, start_hr_measurement, LV_EVENT_CLICKED, NULL);
  lv_obj_add_event_cb(ui_buttonTemp, start_temp_measurement, LV_EVENT_CLICKED, NULL);
  lv_obj_add_event_cb(ui_buttonBP, start_bp_measurement, LV_EVENT_CLICKED, NULL);
  lv_obj_add_event_cb(ui_wifiSwitch, wifi_toggle, LV_EVENT_VALUE_CHANGED, NULL);
  lv_obj_add_event_cb(ui_Slider1, brightness_slider_event_cb, LV_EVENT_VALUE_CHANGED, NULL);
  lv_obj_add_event_cb(ui_ButtonSyncNow, [](lv_event_t* e){ if(sync_state == SYNC_IDLE){ sync_state = SYNC_START; show_toast("Starting Sync..."); } }, LV_EVENT_CLICKED, NULL);
  
  lv_obj_add_event_cb(ui_Screen8, screen8_loaded_cb, LV_EVENT_SCREEN_LOADED, NULL);
  lv_obj_add_event_cb(ui_Screen8, screen8_unloaded_cb, LV_EVENT_SCREEN_UNLOAD_START, NULL);
  lv_obj_add_event_cb(ui_confirmButton, ota_confirm_event_cb, LV_EVENT_RELEASED, NULL);

  if (ui_contiMeasSwitch) lv_obj_add_event_cb(ui_contiMeasSwitch, continuous_toggle_event, LV_EVENT_VALUE_CHANGED, NULL);
  if (ui_measureAllButton) lv_obj_add_event_cb(ui_measureAllButton, start_measure_all_event, LV_EVENT_CLICKED, NULL);

  // Setup Portal UI Bindings
  if (ui_wifihotspotinstructions) {
    lv_textarea_set_text(ui_wifihotspotinstructions, "Tap Start to open the\n'" PORTAL_AP_SSID "' hotspot.\n\nThe password will be\nshown here.");
  }
  if (ui_startButton) lv_obj_add_event_cb(ui_startButton, start_provisioning_cb, LV_EVENT_CLICKED, NULL);
  if (ui_cancelButton2) lv_obj_add_event_cb(ui_cancelButton2, cancel_provisioning_cb, LV_EVENT_CLICKED, NULL);
  
  // ADD THIS LINE FOR YOUR REBOOT BUTTON:
  if (ui_reboot_button) lv_obj_add_event_cb(ui_reboot_button, reboot_button_cb, LV_EVENT_CLICKED, NULL);

  if (ui_Slider1) lv_slider_set_value(ui_Slider1, current_brightness, LV_ANIM_OFF);  // slider matches actual brightness

  update_battery(); update_clock_ui();            
  last_lv_tick = millis(); delay(40); lvgl_service(); delay(40); lvgl_service();
  apply_brightness();

  last_activity_time = millis(); last_auto_measure = millis(); last_auto_sync = millis();
  esp_ota_mark_app_valid_cancel_rollback();
}

// ============================================================
// MAIN LOOP
// ============================================================
void loop() {
  wdt_feed();
#if DEBUG_BUTTON
  {   // loop stall detector: button presses during a stall are missed
    static uint32_t last_loop_ms = 0;
    uint32_t now = millis();
    if (!loop_stall_skip && last_loop_ms && now - last_loop_ms > 250)
      PWR_LOG("loop BLOCKED for %lu ms (button presses during this time are missed)", (unsigned long)(now - last_loop_ms));
    loop_stall_skip = false;
    last_loop_ms = now;
  }
#endif
#if DEBUG_RTC || DEBUG_BUTTON
  debug_serial_commands();
#endif
  if (power_state == PWR_ACTIVE) lvgl_service();   

  // Service the captive portal while provisioning is active
  serviceWiFiPortal();

  // If the user submitted credentials, spin down the portal and connect
  if (pending_portal_stop) {
    stopWiFiProvisioningPortal();
    show_toast("Connecting to new Wi-Fi...");
    wifi_connect_start();
  }
  if (portalTimedOut()) {
    stopWiFiProvisioningPortal();
    show_toast("Hotspot timed out");
  }

  if (reboot_pending && millis() - reboot_requested_ms >= 1000) ESP.restart();

  int reading = digitalRead(BUTTON_PIN); 
  if (reading != last_button_val) {
    last_debounce = millis();
    BTN_LOG("raw %s", reading == LOW ? "LOW  (contact closed)" : "HIGH (contact open)");
  }
  
  unsigned long debounce_ms = woke_by_button ? BUTTON_WAKE_DEBOUNCE_MS : BUTTON_DEBOUNCE_MS;
  if ((millis() - last_debounce) > debounce_ms) {
    if (reading != button_state) {
      button_state = reading;
      woke_by_button = false;     // fast debounce applies to the waking press only
      if (button_state == LOW) { 
        BTN_LOG("PRESS accepted (debounce %lu ms) in state %s -> %s", debounce_ms,
                power_state == PWR_ACTIVE ? "ACTIVE" : "IDLE", power_state == PWR_ACTIVE ? "screen OFF" : "screen ON");
        last_activity_time = millis(); 
        if (power_state == PWR_ACTIVE) enter_idle(); else wake_to_active();
      } else {
        BTN_LOG("release accepted");
      }
    }
  }
  last_button_val = reading;

  if (power_state == PWR_ACTIVE && !sleep_inhibited() && (millis() - last_activity_time > IDLE_TIMEOUT_MS)) {
    PWR_LOG("no touch/button for %lu s -> going idle", IDLE_TIMEOUT_MS / 1000);
    enter_idle();
  }
#if DEBUG_BUTTON
  {   // log when the reason sleep is blocked changes
    static const char* last_reason = "";
    const char* r = sleep_inhibit_reason();
    if (strcmp(r, last_reason) != 0) {
      if (*r) PWR_LOG("sleep/idle BLOCKED by: %s", r); else PWR_LOG("sleep/idle no longer blocked");
      last_reason = r;
    }
  }
#endif

  if (is_wifi_on && wifi_connecting) {
      if (WiFi.status() == WL_CONNECTED) {
          show_toast("Wi-Fi Connected!");
          wifi_connecting = false;

          // Request a new NTP update without waiting.
          syncTimeRTC(true);
      }
      else if (millis() - wifi_start_time > 8000UL) {
          show_toast("Cannot Connect Wi-Fi");
          wifi_connecting = false;
      }
  }
  // Process a completed NTP update.
  // Returns immediately when there is nothing to process.
  if (!is_provisioning) {
      syncTimeRTC();
  }

  if (sync_state == SYNC_START) {
    if (g_wifi_ssid == "") {
      show_toast("No Wi-Fi setup!");
      sync_state = SYNC_IDLE;
    } else if (battery_too_low_for_wifi(LOW_BATTERY_SYNC_PERCENT)) {
      // Wi-Fi peaks could brown out a low battery; readings stay queued
      PWR_LOG("sync skipped: battery %d%% < %d%%", stored_battery, LOW_BATTERY_SYNC_PERCENT);
      show_toast("Battery low - sync skipped");
      sync_state = SYNC_IDLE;
    } else if (is_provisioning) {
      show_toast("Sync skipped: Wi-Fi setup active");
      sync_state = SYNC_IDLE;
    } else {
      WiFi.mode(WIFI_STA);
      if (WiFi.status() != WL_CONNECTED) {
        WiFi.begin(g_wifi_ssid.c_str(), g_wifi_pass.c_str());
      }
      sync_timer = millis();
      sync_state = SYNC_WAIT_WIFI;
    }
  }
  else if (sync_state == SYNC_WAIT_WIFI) {
    if (WiFi.status() == WL_CONNECTED) {
      show_toast("Syncing Time & Data...");
      rtc_sync_baseline = rtcSyncCount;
      syncTimeRTC(true);            // start a fresh background NTP request
      sync_timer = millis();
      sync_state = SYNC_EXECUTE;
    }
    else if (millis() - sync_timer >= 10000UL) {
      show_toast("Sync Failed: No Wi-Fi");
      if (!is_wifi_on) {
        WiFi.disconnect(true, true);
        WiFi.mode(WIFI_OFF);
      }
      sync_state = SYNC_IDLE;
    }
  }
  else if (sync_state == SYNC_EXECUTE) {
    const bool rtcUpdated = rtcSyncCount != rtc_sync_baseline;
    const bool rtcTimedOut = millis() - sync_timer >= 15000UL;

    if (rtcUpdated || rtcTimedOut) {
      const bool cloudOK = performHistoricalCloudSync(sync_pump);

      if (!is_wifi_on) {
        WiFi.disconnect(true, true);
        WiFi.mode(WIFI_OFF);
      }
      sync_state = SYNC_IDLE;

      if (!cloudOK) show_toast("Data sync incomplete");
      else if (!rtcUpdated) show_toast("Data synced; time pending");
      else show_toast("Sync Complete!");
    }
  }

  // Firmware version check requested by Screen 8 (kept out of the LVGL callback)
  if (pending_version_check) {
    pending_version_check = false;
    lvgl_service();                 // draw "Checking..." before blocking on HTTP
    String latest = fetchLatestVersion();
    lv_label_set_text(ui_latestVersionNumber, latest != "" ? latest.c_str() : "Error");
  }

  lv_obj_t* act_scr = lv_scr_act();
  if (current_screen != act_scr) {
    if (is_hr_screen(current_screen) && !is_hr_screen(act_scr) && hr_state == MEASURING && !hr_auto) {
      stop_HEART(); hr_state = IDLE; set_hr_buttons(false); lv_label_set_text(ui_heartRateLive, "--"); lv_label_set_text(ui_SpO2Live, "--");
    }
    else if (current_screen == ui_Screen4 && bp_state == MEASURING) {
      stop_BP(); bp_state = IDLE; set_button_state(ui_buttonBP, ui_StartMeasure4, false, 0x007E79, 0); lv_label_set_text(ui_sysLive, "--"); lv_label_set_text(ui_diaLive, "--"); lv_label_set_text(ui_heartRateLiveBP, "-- BPM");
    }
    else if (current_screen == ui_Screen5 && temp_state == MEASURING) {
      aht.cancel(); temp_state = IDLE; set_button_state(ui_buttonTemp, ui_StartMeasure5, false, 0xB25100, 0); lv_label_set_text(ui_tempLive, "--"); lv_label_set_text(ui_humLive, "--");
    }
    if (is_hr_screen(current_screen) && !is_hr_screen(act_scr)) left_hr_screen_time = millis();
    if (current_screen == ui_Screen5) left_temp_screen_time = millis();
    if (is_hr_screen(act_scr)) left_hr_screen_time = 0;
    if (act_scr == ui_Screen5) left_temp_screen_time = 0;
    current_screen = act_scr;
  }

  if (left_hr_screen_time > 0 && !is_hr_screen(act_scr) && (millis() - left_hr_screen_time > 60000)) { lv_label_set_text(ui_heartRateLive, "--"); lv_label_set_text(ui_SpO2Live, "--"); left_hr_screen_time = 0; }
  if (left_temp_screen_time > 0 && act_scr != ui_Screen5 && (millis() - left_temp_screen_time > 60000)) { lv_label_set_text(ui_tempLive, "--"); lv_label_set_text(ui_humLive, "--"); left_temp_screen_time = 0; }

  if (hr_state == MEASURING) {
    heart_update(); unsigned long now = millis();
    if (heart_finger_present()) hr_last_finger_ms = now;
    int live = heart_live_bpm(); if (live > 0 && live != hr_live_shown) { lv_label_set_text_fmt(ui_heartRateLive, "%d", live); hr_live_shown = live; }
    int spo2_now = spo2_live(); if (spo2_now > 0 && spo2_now != spo2_live_shown) { lv_label_set_text_fmt(ui_SpO2Live, SPO2_LABEL_FMT, spo2_now); spo2_live_shown = spo2_now; }
    bool hr_ok = heart_done(), sp_ok = spo2_done(); if (hr_ok && hr_done_ms == 0) hr_done_ms = now;

    if (hr_ok && sp_ok) finish_hr_measurement(true, true, NULL);
    else if (hr_ok && !sp_ok && (now - hr_done_ms > SPO2_GRACE_MS)) finish_hr_measurement(true, false, NULL);    
    else if (hr_auto && (now - hr_last_finger_ms > HR_AUTO_NOFINGER_MS)) finish_hr_measurement(hr_ok, sp_ok, NULL);   
    else if (now - hr_meas_start > (hr_auto ? HR_AUTO_TIMEOUT_MS : HR_MANUAL_TIMEOUT_MS)) finish_hr_measurement(hr_ok, sp_ok, "HR Timeout");
    else if (!hr_auto && !hr_hint_shown && (now - hr_last_finger_ms > HR_MANUAL_HINT_MS)) { show_toast("Place finger on sensor"); hr_hint_shown = true; }
  }

  if (temp_state == MEASURING) {
    // Non-blocking: trigger a conversion every 2 s, collect it ~80 ms later
    if (!aht.busy() && millis() - last_temp_poll >= 2000) { aht.startMeasurement(); last_temp_poll = millis(); }
    AHT10::Status st = aht.update();
    if (st == AHT10::READY) {
      float t = aht.temperature(), h = aht.humidity();
      if (t > -10.0 && t < 80.0) { 
        char temp_buf[10]; dtostrf(t, 4, 1, temp_buf);
        lv_label_set_text_fmt(ui_tempLive, "%s°C", temp_buf); lv_label_set_text_fmt(ui_humLive, "%d%%", (int)h);
        if (abs(t - last_temp_val) <= 0.2) temp_stable_count++; else temp_stable_count = 0;
        last_temp_val = t;
        if (temp_stable_count >= 3) { 
          stored_temp = t; stored_hum = (int)h; queue_record(0, stored_temp, stored_hum, 0);
          if (ma_stage == MA_TEMP) ma_temp_ok = true;
          temp_state = IDLE; set_button_state(ui_buttonTemp, ui_StartMeasure5, false, 0xB25100, 0); show_toast("Temp Updated!"); 
        }
      } else { temp_stable_count = 0; }
    }
    else if (st == AHT10::ERROR) {
      temp_stable_count = 0;
      if (!aht10_present()) {                      // sensor stopped answering: end cleanly
        temp_state = IDLE; set_button_state(ui_buttonTemp, ui_StartMeasure5, false, 0xB25100, 0); lv_label_set_text(ui_tempLive, "--"); lv_label_set_text(ui_humLive, "--");
        show_toast("Temp sensor error");
      }
    }
    if (temp_state == MEASURING && millis() - temp_meas_start > 20000) { 
      aht.cancel();
      temp_state = IDLE; set_button_state(ui_buttonTemp, ui_StartMeasure5, false, 0xB25100, 0); lv_label_set_text(ui_tempLive, "--"); lv_label_set_text(ui_humLive, "--");
      if (hr_state != MEASURING) show_toast("Temp Timeout");
    }
  }

  if (bp_state == MEASURING) {
    BP_Data bp = readBP();
    // Only real UART traffic counts as activity ('n' = nothing received this pass)
    if (bp.status == 's' || bp.status == 'w' || bp.status == 'f') { bp_last_activity = millis(); bp_link_seen = true; }
    else if (bp.status == 'v') { 
      stored_bp_sys = bp.sys; stored_bp_dia = bp.dia; stored_bp_hr = bp.heart; 
      queue_bp_record(stored_bp_sys, stored_bp_dia, stored_bp_hr);
      stop_BP(); bp_state = COMPLETE; set_button_state(ui_buttonBP, ui_StartMeasure4, false, 0x007E79, 0);
      lv_label_set_text_fmt(ui_sysLive, "%d mmHg", stored_bp_sys); lv_label_set_text_fmt(ui_diaLive, "%d mmHg", stored_bp_dia); lv_label_set_text_fmt(ui_heartRateLiveBP, "%d BPM", stored_bp_hr);
    } 
    else if (bp.status == 'e' || bp.status == 'o') { 
      stop_BP(); bp_state = SENSOR_ERROR; set_button_state(ui_buttonBP, ui_StartMeasure4, false, 0x007E79, 0); lv_label_set_text(ui_sysLive, "--"); lv_label_set_text(ui_diaLive, "--"); lv_label_set_text(ui_heartRateLiveBP, "-- BPM"); show_toast("BP Error/Finished");
    }
    // Silence for 10 s after the monitor started talking = link lost. Before the first
    // byte the user may still be starting the cuff; BP_TIMEOUT_MS covers that case.
    if (bp_state == MEASURING && bp_link_seen && millis() - bp_last_activity > 10000) { 
      stop_BP(); bp_state = SENSOR_ERROR; set_button_state(ui_buttonBP, ui_StartMeasure4, false, 0x007E79, 0); lv_label_set_text(ui_sysLive, "--"); lv_label_set_text(ui_diaLive, "--"); lv_label_set_text(ui_heartRateLiveBP, "-- BPM"); show_toast("BP Disconnected");
    }
    if (bp_state == MEASURING && millis() - bp_meas_start > BP_TIMEOUT_MS) {
      stop_BP(); bp_state = SENSOR_ERROR; set_button_state(ui_buttonBP, ui_StartMeasure4, false, 0x007E79, 0); lv_label_set_text(ui_sysLive, "--"); lv_label_set_text(ui_diaLive, "--"); lv_label_set_text(ui_heartRateLiveBP, "-- BPM"); show_toast("BP Timeout");
    }
  }

  if (ma_stage != MA_IDLE) {
    unsigned long now_ma = millis();
    switch (ma_stage) {
      case MA_HR: if (hr_state != MEASURING) { ma_stage = MA_GAP; ma_stage_ms = now_ma; } break;
      case MA_GAP: if (now_ma - ma_stage_ms >= MEASURE_ALL_GAP_MS) { begin_temp_measurement(); show_toast("Measuring Temp/Humidity..."); ma_stage = MA_TEMP; ma_stage_ms = now_ma; } break;
      case MA_TEMP: if (temp_state != MEASURING) { ma_stage = MA_DONE_WAIT; ma_stage_ms = now_ma; } break;
      case MA_DONE_WAIT: if (now_ma - ma_stage_ms >= MEASURE_ALL_GAP_MS) finish_measure_all(); break;
      default: break;
    }
  }

  if (trigger_ota_process) {
    trigger_ota_process = false;
    if (battery_too_low_for_wifi(OTA_MIN_BATTERY_PERCENT)) {
      // A brownout mid-download would fail the update (the old firmware stays)
      PWR_LOG("OTA refused: battery %d%% < %d%%", stored_battery, OTA_MIN_BATTERY_PERCENT);
      _ui_opacity_set(ui_Popup1, 0);
      char msg[40]; snprintf(msg, sizeof(msg), "Charge battery to %d%% to update", OTA_MIN_BATTERY_PERCENT);
      show_toast(msg);
    }
    else if (g_wifi_ssid == "") { _ui_opacity_set(ui_Popup1, 0); _ui_opacity_set(ui_Popup2, 255); lv_timer_create([](lv_timer_t* t){ _ui_opacity_set(ui_Popup2, 0); lv_timer_del(t); }, 3000, NULL); } 
    else {
      String latest = fetchLatestVersion();
      if (latest != "" && latest != currentFirmwareVersion) {
        _ui_opacity_set(ui_Popup1, 255); lv_slider_set_value(ui_upgradeProgressBarPopUp, 0, LV_ANIM_OFF); lv_label_set_text(ui_UpgradingTextPopUp, "DOWNLOADING..."); lvgl_service(); downloadAndApplyFirmware(latest);
      } else {
        _ui_opacity_set(ui_Popup1, 0); _ui_opacity_set(ui_Popup2, 255); lv_timer_create([](lv_timer_t* t){ _ui_opacity_set(ui_Popup2, 0); lv_timer_del(t); }, 3000, NULL);
      }
    }
    last_activity_time = millis();   
  }

  if (power_state == PWR_ACTIVE && millis() - last_1sec_timer >= 1000) { update_clock_ui(); update_status_icons(); last_1sec_timer = millis(); }
  if (millis() - last_battery_timer >= ((power_state == PWR_ACTIVE) ? 5000UL : 60000UL)) { update_battery(); last_battery_timer = millis(); }

  if (continuous_measuring && millis() - last_auto_measure >= (AUTO_MEASURE_INTERVAL_MINUTES * 60000UL)) {
    last_auto_measure = millis(); 
    if (hr_state == IDLE) begin_hr_measurement(true);
    if (temp_state == IDLE) begin_temp_measurement();
  }

  if (millis() - last_auto_sync >= (AUTO_SYNC_INTERVAL_MINUTES * 60000UL)) {
    last_auto_sync = millis(); 
    if (sync_state == SYNC_IDLE) { sync_state = SYNC_START; }
  }

  if (power_state == PWR_IDLE) idle_power_step(); else delay(5);
}