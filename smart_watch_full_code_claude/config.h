#ifndef CONFIG_H
#define CONFIG_H

#include <Arduino.h>

// ==========================================
// 1. HARDWARE PINS
// ==========================================

// I2C Bus (Shared across Touch, AHT10, RTC, MAX30100)
#define I2C_SDA_PIN 11
#define I2C_SCL_PIN 12

// Touch Controller (CST816S)
#define TOUCH_INT_PIN 13
#define TOUCH_RST_PIN 8

// User Interaction & Power
#define BUTTON_PIN 1
#define BATTERY_ADC_PIN 3 // Placeholder: Update to your actual BMS voltage divider pin

// Display Pins (GC9A01)
// Note: These are actively managed by User_Setup.h for TFT_eSPI, 
// File Path : "C:\Users\Username\Documents\Arduino\libraries\TFT_eSPI\User_Setup.h"
// but documented here for project reference and backlight control.
#define TFT_BL_PIN 2
#define TFT_CS_PIN 5
#define TFT_DC_PIN 4
#define TFT_MOSI_PIN 7
#define TFT_SCLK_PIN 9
#define TFT_RST_PIN 6

// ==========================================
// 2. I2C DEVICE ADDRESSES
// ==========================================
#define TOUCH_I2C_ADDR 0x15 // CST816S Touch Interface
#define AHT10_I2C_ADDR 0x38 // AHT10 Temp/Humidity Sensor
#define EEPROM_I2C_ADDR 0x50 // DS1307 Attached EEPROM
#define MAX30100_I2C_ADDR 0x57 // SpO2 & Heart Rate Sensor
#define RTC_I2C_ADDR 0x51 // PCF85263AT

// ==========================================
// 3. NETWORK & CLOUD CONFIGURATION
// ==========================================
// Wi-Fi credentials are entered through the setup hotspot (wifi_portal.h) and
// stored in NVS. The device token lives in secrets.h (git-ignored).

#define VERCEL_API_URL "https://patient-health-monitoring-pi.vercel.app/api/entry"
#define VERCEL_API_KEY "your_auth_token_here"
#define OTA_UPDATE_URL "https://your-custom-dashboard.vercel.app/api/firmware.bin"

// ==========================================
// 4. POWER MANAGEMENT & THRESHOLDS
// ==========================================
#define LONG_PRESS_MS 2000  // (currently unused)

// Background schedules (run in ACTIVE and IDLE; paused in DEEP SLEEP)
#define AUTO_MEASURE_INTERVAL_MINUTES  5   // Take HR/Temp readings every 5 mins
#define AUTO_SYNC_INTERVAL_MINUTES     60  // Upload to Vercel every 60 mins

// --- Three-state power management ---
#define ACTIVE_CPU_MHZ            80          // CPU clock in all states (Wi-Fi needs >= 80)
#define IDLE_TIMEOUT_MS           60000UL     // Active -> Idle (light sleep) after 60 s without interaction
#define DEEP_SLEEP_ENABLED        1           // 0 = never enter deep sleep (Idle forever)
#define DEEP_SLEEP_TIMEOUT_MS     180000UL    // ADDITIONAL time in Idle before deep sleep (3 min); ignored while Continuous Measuring is ON
#define DEEP_SLEEP_FINAL_SYNC     1           // 1 = try one cloud sync (up to 10 s) before deep sleep

// Low-battery protection. Wi-Fi transmit peaks (>300 mA) can pull a small,
// low LiPo below the brownout threshold and reset the watch mid-sync or
// mid-update. Below these levels (and not charging) the watch skips them;
// queued readings simply wait for the next sync.
#define LOW_BATTERY_SYNC_PERCENT  20   // cloud sync, incl. the final sync before deep sleep (~3.55 V)
#define OTA_MIN_BATTERY_PERCENT   30   // firmware update download

// Battery Calibration (Adjust based on your voltage divider resistors)
#define BATT_MAX_VOLTAGE 4.2f
#define BATT_MIN_VOLTAGE 3.2f

// ==========================================
// 5. DEBUG (Serial Monitor @ 115200)
// ==========================================
#define DEBUG_RTC       1   // RTC init, NTP sync steps, time source changes, register dumps
#define DEBUG_BUTTON    1   // raw/debounced button edges, power-state changes, sleep, loop stalls
// USB serial drops out during light/deep sleep, so logs from Idle get lost.
// 1 = never light/deep sleep (screen still turns off) so the log stays live.
#define DEBUG_NO_SLEEP  0
// Serial commands (type a letter + Enter): h=help r=RTC dump b=button/power status n=start sync

// Display Settings
#define DEFAULT_BRIGHTNESS   0    // percent 0-100 (same scale as the brightness slider); 0 = dimmest, still visible (PWM 25/255)

#endif // CONFIG_H