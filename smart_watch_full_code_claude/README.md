# Smart Watch Firmware (ESP32-S3)

Firmware for an ESP32-S3 health watch with a round 240×240 touch display. It measures **heart rate, SpO2, temperature/humidity and blood pressure**, keeps time with an external RTC, stores readings while offline, uploads them to a cloud API, and updates itself over the air.

![Architecture](docs/architecture.svg)

---

## Contents

1. [Features](#features)
2. [Hardware](#hardware)
3. [Repository layout](#repository-layout)
4. [Building and flashing](#building-and-flashing)
5. [How the firmware works](#how-the-firmware-works)
   - [Layers](#layers)
   - [The main loop](#the-main-loop)
   - [Power management](#power-management)
   - [Measurements](#measurements)
   - [Data flow and the offline queue](#data-flow-and-the-offline-queue)
   - [Cloud sync](#cloud-sync)
   - [Time keeping](#time-keeping)
   - [Wi-Fi setup hotspot](#wi-fi-setup-hotspot)
   - [OTA firmware updates](#ota-firmware-updates)
   - [Robustness: watchdog and non-blocking rules](#robustness-watchdog-and-non-blocking-rules)
6. [Screens](#screens)
7. [Configuration reference](#configuration-reference)
8. [Debugging](#debugging)
9. [Releasing a new firmware version](#releasing-a-new-firmware-version)
10. [Known limitations](#known-limitations)

---

## Features

| Area | What it does |
|---|---|
| Heart rate + SpO2 | MAX30102 optical sensor, own beat detection and R-ratio SpO2, live values while measuring |
| Temperature + humidity | AHT10 with a custom non-blocking driver (`src/AHT10`) |
| Blood pressure | Reads results from an external BP monitor's UART log |
| Measure All / Continuous | One-tap HR → temperature sequence; optional automatic measurement every 5 min |
| Clock | PCF85263A RTC, set from NTP; falls back to the system clock if the RTC write fails |
| Offline storage | Up to 120 readings kept in RTC memory, surviving deep sleep and software resets |
| Cloud upload | HTTPS to a Vercel API, one reading per request with its measurement time |
| Wi-Fi setup | Phone-based setup through a temporary hotspot, credentials stored in flash (NVS) |
| OTA updates | Checks a version file on GitHub, downloads the release binary, flashes and restarts |
| Power saving | Active → Idle (light sleep) → Deep sleep, button wake, 80 MHz CPU |
| Robustness | 60 s loop watchdog, bounded network/sensor calls, debug logging that never blocks |

---

## Hardware

### Parts used

| Part | Key specs |
|---|---|
| **Waveshare ESP32-S3 Mini development board** | ESP32-S3FH4R2: dual-core up to 240 MHz (run at 80 MHz), **4 MB flash, 2 MB PSRAM**, 2.4 GHz Wi-Fi, Bluetooth 5 (LE), native USB |
| **Waveshare 1.28inch Round LCD Display Module with Touch** | 240×240 IPS, GC9A01 display driver (SPI), CST816S capacitive touch (I2C) |
| **WLY602030 LiPo battery** | 3.7 V nominal (4.2 V full), 300 mAh, 1S |
| MAX30102, AHT10, PCF85263A, external BP monitor | see the wiring table below |

### Wiring

| Part | Interface | Pins / address |
|---|---|---|
| ESP32-S3 Mini (ESP32-S3FH4R2) | – | – |
| GC9A01 240×240 round display (Waveshare 1.28") | SPI | MOSI 7, SCLK 9, CS 5, DC 4, RST 6, backlight PWM 2 |
| CST816S touch controller (on the display module) | I2C + INT | 0x15, INT 13, RST 8 |
| MAX30102 heart rate / SpO2 | I2C | 0x57 |
| AHT10 temperature / humidity | I2C | 0x38 |
| PCF85263A real-time clock | I2C | 0x51 |
| BP monitor (external) | UART (Serial1) | RX 44 (TX 43 unused), 115200 baud |
| LiPo battery (WLY602030, 300 mAh) | ADC via 10 kΩ / 15 kΩ divider | GPIO 3 |
| Push button | GPIO to GND, internal pull-up | GPIO 1 (also the deep-sleep wake pin) |

All I2C devices share one bus: **SDA GPIO 11, SCL GPIO 12**. Pins are defined in [`config.h`](config.h). Display pins must also be set in TFT_eSPI's `User_Setup.h` (see below).

### Notes on these parts

- **Flash and PSRAM:** the 4 MB flash is why the *Minimal SPIFFS (1.9MB APP with OTA)* partition is required: two 1.9 MB app slots for OTA. The 2 MB PSRAM is **not used** by the firmware; everything fits in internal RAM (about 129 KB of 320 KB).
- **Small battery, high Wi-Fi peaks:** Wi-Fi transmit peaks on the ESP32-S3 can exceed 300 mA, which is above 1C for a 300 mAh cell. On a low or cold battery, the voltage can sag enough to trip the brownout detector during a sync or OTA update, and the watch resets. A low-ESR capacitor (100–470 µF) close to the board's supply input helps. To reduce the risk, the firmware skips cloud syncs below 20 % battery and refuses OTA updates below 30 %, unless the watch is charging (see [Low-battery protection](#low-battery-protection)).
- **Charging:** charging detection in the firmware is voltage-based only (battery ≥ 4.22 V). The charger and protection circuit for the cell are external to this firmware. If a TP4056-type charger is used, set its charge current to suit a 300 mAh cell (about 150–300 mA, not the common 1 A default).
- **Constant drains in deep sleep** set how long the watch lasts unused:
  - The battery divider (10 kΩ + 15 kΩ) draws about 0.16 mA all the time.
  - The board's voltage regulator has its own standby current.
  - The CST816S touch controller is put into its standby mode before deep sleep, and its reset pin is held high so it stays there. A small standby current remains.

  Measure the deep-sleep current with a meter to know the real standby time.

---

## Repository layout

| File | Purpose |
|---|---|
| [`smart_watch_full_code_claude.ino`](smart_watch_full_code_claude.ino) | Main sketch: global state, all state machines, power management, sync, OTA, `setup()` and `loop()` |
| [`config.h`](config.h) | Pins, I2C addresses, power/timing settings, debug flags |
| [`debug.h`](debug.h) | Debug log macros (`RTC_LOG`, `BTN_LOG`, `PWR_LOG`) and safe serial helpers |
| [`heart_rate.h`](heart_rate.h) | MAX30102 driver and heart-rate algorithm (reads the sensor FIFO directly) |
| [`SpO2.h`](SpO2.h) | SpO2 algorithm, fed by `heart_rate.h` |
| [`temperature.h`](temperature.h) | AHT10 wrapper |
| [`src/AHT10/`](src/AHT10) | Custom non-blocking AHT10 driver (replaces Adafruit_AHTX0) |
| [`BP.h`](BP.h) | BP monitor UART log parser |
| [`battery.h`](battery.h) | Battery voltage → percentage |
| [`rtc.h`](rtc.h) | RTC access, NTP sync, time-source fallback, RTC debug dump |
| [`api_sync.h`](api_sync.h) | HTTPS client for the cloud API, device token handling |
| [`wifi_portal.h`](wifi_portal.h) | Wi-Fi setup hotspot (captive portal) |
| [`ota.h`](ota.h) | Current firmware version and OTA URLs |
| `secrets.h` | **Not in git.** Device token. Copy from [`secrets.example.h`](secrets.example.h) |
| `ui*.c / ui*.h`, `ui_img_*.c` | UI generated by SquareLine Studio 1.6.1 (do not edit by hand) |
| `SquareLine_Project.*`, `assets/` | SquareLine Studio project and images |
| [`docs/`](docs) | Diagrams used in this README |

---

## Building and flashing

### 1. Arduino IDE board settings

| Setting | Value |
|---|---|
| Board | ESP32S3 Dev Module (esp32 core **2.0.12**) |
| USB CDC On Boot | **Enabled** (the build stops with an error otherwise, see `BP.h`) |
| USB Mode | **Hardware CDC and JTAG** (TinyUSB can hang serial output after sleep) |
| Partition Scheme | **Minimal SPIFFS (1.9MB APP with OTA/190KB SPIFFS)**. Any scheme with two OTA app slots of at least 1.7 MB works. |
| Flash size | Match your module (4 MB on the ESP32-S3-Zero) |

The firmware is about 1.66 MB, which does **not** fit the default 1.2 MB app partition.

### 2. Libraries

| Library | Tested version | Notes |
|---|---|---|
| lvgl | 8.3.11 | Needs `lv_conf.h` next to the library folder (`Documents/Arduino/libraries/lv_conf.h`) |
| TFT_eSPI | 2.5.43 | Configure `User_Setup.h`: `GC9A01_DRIVER`, the SPI pins above, `SPI_FREQUENCY 27000000` |
| CST816S (fbiego) | 1.3.0 | Prints a harmless `0xA7 error` at every boot (library bug) |
| SparkFun MAX3010x Pulse and Proximity Sensor Library | 1.1.2 | |
| RTC_NXP_Arduino (+ I2C_device_Arduino) | 1.2.1 | Provides `PCF85263A` |
| ArduinoJson | 7.4.2 | |

`WiFi`, `HTTPClient`, `WiFiClientSecure`, `WebServer`, `DNSServer`, `Preferences` and `Update` come with the ESP32 core. Adafruit_AHTX0 is **no longer needed**.

### 3. Secrets

```bash
cp secrets.example.h secrets.h
```

Then set `DEFAULT_DEVICE_TOKEN_VALUE` in `secrets.h`. It is the token used until the server assigns one (the assigned token is stored in NVS). `secrets.h` is git-ignored, and the build fails with a clear message if it is missing.

### 4. Flash

Open `smart_watch_full_code_claude.ino`, select the port and upload. Open the Serial Monitor at **115200** baud to see the boot log.

---

## How the firmware works

### Layers

The architecture diagram at the top shows five layers:

1. **External services**: the Vercel API (uploads), GitHub (OTA), NTP servers (time) and the user's phone (Wi-Fi setup).
2. **UI layer**: LVGL renders the SquareLine screens. `my_disp_flush()` sends pixels to the display through TFT_eSPI, and `my_touchpad_read()` feeds touch points from the CST816S. UI events (button taps, switches) call small callbacks in the main sketch.
3. **Application core** (the `.ino`): every feature is a small **state machine** polled from `loop()`. Callbacks only *request* work (set a state or flag); `loop()` does the work.
4. **Service modules**: cloud client, Wi-Fi hotspot, time keeping, OTA constants, configuration and debug.
5. **Drivers**: sensor drivers and display/touch libraries, each talking to one piece of hardware.

### The main loop

`loop()` runs about every 5 ms while the screen is on. Each pass, in order:

1. Feed the watchdog; check for loop stalls and serial debug commands (debug builds).
2. `lvgl_service()`: advance LVGL's clock and redraw (screen on only).
3. Service the Wi-Fi setup hotspot (connect after save, 5 min timeout); handle a pending reboot.
4. **Button**: debounce GPIO 1 (50 ms, 15 ms for the press that woke the CPU). A press toggles ACTIVE ↔ IDLE.
5. Idle timeout: go to IDLE after 60 s without input, unless something is blocking sleep.
6. Wi-Fi connection progress (8 s timeout), then `syncTimeRTC()` to apply a finished NTP update.
7. **Cloud sync state machine** (`SYNC_START → SYNC_WAIT_WIFI → SYNC_EXECUTE`).
8. Firmware version check requested by Screen 8.
9. Screen-change handling: leaving a measurement screen cancels that manual measurement; live values clear after 60 s.
10. **Measurement state machines**: HR/SpO2, temperature, BP, Measure All.
11. OTA request.
12. Every 1 s: clock, home screen and status icons. Battery: every 5 s (ACTIVE) or 60 s (IDLE).
13. Schedulers: automatic measurement (every 5 min, if Continuous is on) and automatic sync (every 60 min).
14. In IDLE, `idle_power_step()` light-sleeps until the next job; otherwise `delay(5)`.

### Power management

![Power states](docs/power-states.svg)

| State | Screen | CPU | Entered when | Left when |
|---|---|---|---|---|
| **ACTIVE** | on | running | boot, button press in IDLE | button press, or 60 s without touch/button and nothing blocking sleep |
| **IDLE** | off (display in sleep mode, backlight 0) | light sleep between jobs | from ACTIVE | button press (→ ACTIVE), or 3 more minutes (→ DEEP SLEEP) |
| **DEEP SLEEP** | off | off | 3 min in IDLE, Continuous Measuring **off**, nothing blocking sleep | button press → full reboot |

- **What blocks sleep** (`sleep_inhibited()`): any measurement, a cloud sync, OTA, Wi-Fi connecting, Measure All, the setup hotspot, a pending reboot or version check. The automatic 60 s timeout waits for these to finish. The button always turns the screen off immediately.
- **Light sleep** keeps RAM, so the watch resumes instantly. It wakes on the button (GPIO low level) or a timer set to the next scheduled job (auto-sync, auto-measure, deep-sleep deadline).
- **Deep sleep sequence** (`enter_deep_sleep()`):
  1. Stop the sensors.
  2. Upload any queued readings (the *final sync*, up to 10 s to connect). A button press during this cancels deep sleep and returns to ACTIVE. The final sync is skipped below `LOW_BATTERY_SYNC_PERCENT` (the readings stay queued in RTC memory).
  3. Turn Wi-Fi and the display off, put the touch controller into standby, and hold the display and touch-reset pins.
  4. Arm the ext0 wake on GPIO 1, save the monotonic clock, and sleep.
- **Waking from deep sleep** is a reboot: `setup()` runs again (about 1 to 1.5 s until the screen shows). The queue and last readings survive in RTC memory, the time survives in the external RTC. Continuous Measuring and brightness return to their defaults.

### Measurements

All measurements are non-blocking. A measurement starts from a screen button, from **Measure All**, or from the **Continuous** scheduler (every 5 min, runs even with the screen off).

#### Heart rate and SpO2 (`heart_rate.h`, `SpO2.h`)

- **Sensor setup:** LED current about 12 mA, 4-sample averaging at 100 samples/s (so 25 samples/s out), 18-bit ADC, Red + IR LEDs.
- **FIFO reading:** the sensor's own 32-sample FIFO is read directly. The SparkFun library's 4-sample buffer loses data when `loop()` is slow. The FIFO overflow counter detects gaps, and beat timing restarts after one.
- **Finger detection:** IR below 50 000 counts means no finger. About 1 s of settling time follows a new finger.
- **Beat detection:**
  - The DC baseline is a moving average (α = 0.95); AC = IR − DC.
  - A beat is a falling zero crossing of AC, interpolated between samples.
  - Intervals outside 300 to 2000 ms (200 to 30 BPM) are rejected.
- **Result:**
  - Live value: the median of the beats so far (from 3 beats).
  - Final value: a trimmed mean of the last 6 beats, once the middle 4 agree within 8 BPM.
- **SpO2:** per beat, R = (AC_red / DC_red) / (AC_ir / DC_ir) and SpO2 = 103 − 17·R. The result is a trimmed mean of 6 values agreeing within 3 points.
- **Timeouts** (main sketch):

  | Rule | Value |
  |---|---|
  | Manual measurement | 30 s |
  | Automatic measurement | 20 s, or 3 s without a finger |
  | Wait for SpO2 after HR is done | 8 s |
  | "Place finger on sensor" hint | after 3 s without a finger |

#### Temperature and humidity (`temperature.h`, `src/AHT10`)

- A conversion is started every 2 s and collected about 80 ms later, without blocking.
- The result is accepted after **3 consecutive readings within 0.2 °C** (−10 to 80 °C). The timeout is 20 s.
- If the sensor stops answering, the measurement ends with "Temp sensor error" instead of freezing. The old Adafruit library could hang forever here.

#### Blood pressure (`BP.h`)

- The watch listens to the BP monitor's UART log on Serial1 while the BP screen is measuring. The result comes from the hex line after `save record`: `SYS DIA MAP HR`.
- **Timeouts:** 70 s overall. After the monitor has started sending data, 10 s of silence counts as "BP Disconnected".

#### Measure All and Continuous

- **Measure All** (Screen 9) runs HR/SpO2, waits 1.5 s, runs temperature, then shows a summary toast. If the HR sensor is missing, it skips that step.
- **Continuous** (Screen 9 switch) starts an automatic HR + temperature measurement every `AUTO_MEASURE_INTERVAL_MINUTES`. While it is on, the watch never deep-sleeps.

Each finished measurement updates the home screen and is added to the offline queue.

### Data flow and the offline queue

![Data flow](docs/data-flow.svg)

- **Record contents:** each finished measurement becomes a `HealthRecord`. A record holds the measurement time, a monotonic timestamp, the values (HR, SpO2, temperature, humidity, BP systolic/diastolic/HR) and a `sent_mask` of fields already uploaded.
- **Storage:** the queue (`pq`, 120 records, about 3.4 KB) lives in **RTC_NOINIT memory**. It survives deep sleep and software resets (OTA, reboot button). A magic number detects garbage after a power cut. When full, the oldest record is dropped.
- **Readings taken before the clock is set:** a reading taken while the time is unknown gets `unix_time = 0` plus a monotonic time `mono_s`. `mono_s` keeps counting across light and deep sleep (deep-sleep time comes from the ESP32 system clock). At sync time the record is dated as `now − (mono_now − mono_s)`. If a reset happened in between, it can't be dated and is dropped rather than uploaded with a wrong time.

### Cloud sync

Triggered by **Sync Now** (Screen 6), automatically every 60 min, and once before deep sleep.

1. `SYNC_START`: switch Wi-Fi to station mode and connect (needs saved credentials).
2. `SYNC_WAIT_WIFI`: wait up to 10 s for a connection, then send a fresh NTP request.
3. `SYNC_EXECUTE`: wait up to 15 s for the RTC to be updated from NTP, then upload:
   - Each pending **field** is one `POST` with `recorded_at`, for example `{"heart_rate": 72, "recorded_at": "2026-12-04T14:17:26+05:30"}`. BP is sent as `{"bp_value": 120, "bp_type": "systolic", ...}`, `"diastolic"`, and `{"heart_rate": .., "source": "bp_monitor"}`.
   - HTTP 200/201 sets the field's bit in `sent_mask`, so a retry never sends it twice. Fully sent records are removed.
   - One TLS session is reused (keep-alive). Timeouts: connect 5 s, TLS handshake 10 s, response 8 s. The sync stops after 3 failures in a row.
   - The UI keeps redrawing and the watchdog is fed between uploads.
4. Wi-Fi is switched off again unless the user turned it on. The toast reports **Sync Complete!**, **Data synced; time pending** (no NTP reply within 15 s; the old time stays in use) or **Data sync incomplete**.

If a response contains `"new_token"`, it is saved to NVS and replaces the device token ("User Assigned!").

#### Low-battery protection

Wi-Fi peaks can brown out a low 300 mAh cell (see [Notes on these parts](#notes-on-these-parts)), so on battery power:

| Action | Skipped below | What happens |
|---|---|---|
| Cloud sync (Sync Now, auto-sync) | `LOW_BATTERY_SYNC_PERCENT` (20 %, about 3.55 V) | Toast **Battery low - sync skipped**; readings stay queued |
| Final sync before deep sleep | `LOW_BATTERY_SYNC_PERCENT` | Skipped silently; the watch goes straight to deep sleep |
| OTA update (Confirm on Screen 8) | `OTA_MIN_BATTERY_PERCENT` (30 %) | Toast **Charge battery to 30% to update** |

The checks are bypassed while charging (battery ≥ 4.22 V) and when no battery is detected on the divider (below 2.5 V, for example when powered from USB only).

### Time keeping

- **Time zone:** IST (`IST-5:30`), set in `init_RTC()`.
- **Boot:** `init_RTC()` checks the PCF85263A, forces 24-hour mode, and treats the stored time as valid unless the oscillator-stop flag or STOP bit is set.
- **NTP:** started whenever Wi-Fi connects. The reply arrives in the background (SNTP callback). `syncTimeRTC()` then writes it to the RTC: set STOP, clear the prescaler, burst-write the calendar, release STOP, then read back to verify.
- **Which time is shown** (`readRTC()`):
  1. The RTC, if valid. The calendar registers are read by `rtcReadCalendar()`, which masks the status bits (OS in Seconds, EMON in Minutes). The library's `rtc.time()` doesn't mask them, and a set EMON bit made it read 17:47 as 19:07.
  2. Otherwise the ESP32 system clock, once NTP has set it this boot. This covers a failed RTC write.
  3. Otherwise unknown: the clock shows `--:--`.

  **The old time is never thrown away before a new one is written and verified.**

NTP needs UDP port 123. Some networks block it, and then syncs report "time pending".

### Wi-Fi setup hotspot

1. On **Screen 10**, tap **Start**. The watch opens a WPA2 hotspot **`Smartwatch-Setup`** with a **random 8-digit password**, shown on the screen.
2. Join it from a phone. The setup page opens automatically, or go to `192.168.4.1`.
3. Enter the home network name and password and tap **Save & Connect**. The credentials are saved to NVS, the hotspot closes, and the watch connects.

The hotspot closes itself after 5 min. Inputs are validated: SSID 1 to 32 characters; password empty or 8 to 63 characters.

### OTA firmware updates

1. **Screen 8** shows the current version (`currentFirmwareVersion` in [`ota.h`](ota.h)) and fetches the latest from `version.txt` on GitHub.
2. **Confirm** downloads `firmwareBaseUrl + <version> + firmwareFilename`, which is a GitHub release asset, and writes it with `Update`. A progress bar shows the download. On battery below `OTA_MIN_BATTERY_PERCENT` (30 %), the update is refused until the watch is charged.
3. On success the watch restarts into the new firmware. `esp_ota_mark_app_valid_cancel_rollback()` is called at the end of `setup()`.

### Robustness: watchdog and non-blocking rules

- **Loop watchdog (60 s):** if `loop()` stops returning (a hung driver or network call), the chip resets instead of freezing until the battery dies.
- **No unbounded waits:** every network call has a timeout. Sensor drivers never wait in a loop: the custom AHT10 driver, and the heart-rate code reading the FIFO directly.
- **No blocking in UI callbacks:** callbacks set flags; `loop()` does slow work such as the version check or a reboot.
- **Serial output can't freeze the watch:** in core 2.0.12, `Serial.flush()` can hang forever when no USB host is reading, so it is not used. Debug output is dropped rather than blocking when the buffer is full.
- **Button presses aren't lost:**
  - During the final sync, an interrupt catches the press.
  - After light sleep, a shorter 15 ms debounce catches quick taps.

---

## Screens

| Screen | Content |
|---|---|
| 1 – Home | Time, date, last HR / SpO2 / temperature / humidity, battery, activity indicators (HR, temp, BP, Wi-Fi sync) |
| 2 – Heart rate | Start button, live BPM |
| 3 – SpO2 | Same measurement as Screen 2, live SpO2 |
| 4 – Blood pressure | Start listening to the BP monitor; SYS / DIA / HR |
| 5 – Temperature | Start; live temperature and humidity |
| 6 – Settings | Wi-Fi switch, Bluetooth switch (not implemented), Sync Now, Upgrade, brightness slider |
| 7 – Upgrade warning | Confirmation before OTA |
| 8 – Version / OTA | Current vs latest version, confirm, progress popup |
| 9 – Measurements | Continuous Measuring switch, Measure All |
| 10 – Wi-Fi setup | Hotspot start/cancel, instructions with password, reboot button |

The UI is generated by **SquareLine Studio 1.6.1** (LVGL 8.3.11). Edit the `SquareLine_Project.spj` project and re-export rather than editing `ui_*.c` by hand. Event callbacks are attached in `setup()`, not in the generated code.

---

## Configuration reference

**[`config.h`](config.h)**

| Setting | Default | Meaning |
|---|---|---|
| `AUTO_MEASURE_INTERVAL_MINUTES` | 5 | Continuous measurement interval |
| `AUTO_SYNC_INTERVAL_MINUTES` | 60 | Automatic cloud sync interval |
| `ACTIVE_CPU_MHZ` | 80 | CPU clock (Wi-Fi needs ≥ 80) |
| `IDLE_TIMEOUT_MS` | 60 000 | ACTIVE → IDLE without input |
| `DEEP_SLEEP_ENABLED` | 1 | 0 = stay in IDLE forever |
| `DEEP_SLEEP_TIMEOUT_MS` | 180 000 | Extra time in IDLE before deep sleep |
| `DEEP_SLEEP_FINAL_SYNC` | 1 | Upload queued readings before deep sleep |
| `LOW_BATTERY_SYNC_PERCENT` | 20 | Skip cloud syncs (incl. the final sync) below this battery %, unless charging |
| `OTA_MIN_BATTERY_PERCENT` | 30 | Refuse OTA updates below this battery %, unless charging |
| `DEFAULT_BRIGHTNESS` | 0 | Boot brightness, 0–100 % (0 = dimmest, still visible) |
| `DEBUG_RTC`, `DEBUG_BUTTON` | 1 | Debug logging (see below) |
| `DEBUG_NO_SLEEP` | 0 | 1 = never light/deep sleep, so USB serial stays connected |

**Main sketch** (overridable with `#define` before use)

| Setting | Default | Meaning |
|---|---|---|
| `HR_MANUAL_TIMEOUT_MS` / `HR_AUTO_TIMEOUT_MS` | 30 000 / 20 000 | HR measurement limits |
| `HR_AUTO_NOFINGER_MS` | 3 000 | Auto measurement gives up without a finger |
| `SPO2_GRACE_MS` | 8 000 | Extra wait for SpO2 after HR is done |
| `BP_TIMEOUT_MS` | 70 000 | BP session limit |
| `MEASURE_ALL_GAP_MS` | 1 500 | Pause between Measure All steps |
| `BUTTON_DEBOUNCE_MS` / `BUTTON_WAKE_DEBOUNCE_MS` | 50 / 15 | Button debounce (normal / waking press) |
| `LOOP_WDT_TIMEOUT_S` | 60 | Watchdog timeout |
| `MAX_RECORDS` | 120 | Offline queue size |

**Other modules:** `PORTAL_TIMEOUT_MS` ([`wifi_portal.h`](wifi_portal.h)), `VOLTAGE_DIVIDER_RATIO` ([`battery.h`](battery.h)), `SPO2_CAL_A/B` ([`SpO2.h`](SpO2.h)), `HEART_*` tuning ([`heart_rate.h`](heart_rate.h)).

---

## Debugging

Enable the flags in [`config.h`](config.h) and open the Serial Monitor at 115200 baud (line ending "Newline").

| Log tag | Content |
|---|---|
| `[RTC]` | RTC init and registers, NTP request/reply timing, each RTC write step and failure reason, time-source changes |
| `[BTN]` | Raw contact changes (shows contact bounce), accepted presses and releases |
| `[PWR]` | Boot wake cause, ACTIVE/IDLE/deep-sleep changes, light-sleep wake cause, what blocks sleep, `loop BLOCKED for X ms` |

**Serial commands** (type a letter + Enter):

| Key | Action |
|---|---|
| `r` | RTC dump: raw registers, decoded time, flags, RTC vs system time, active time source |
| `b` | Button and power status, what is blocking sleep |
| `n` | Start a sync (Wi-Fi + NTP + upload) |
| `h` | Help |

- **Serial in Idle:** USB serial disconnects during light and deep sleep. Set `DEBUG_NO_SLEEP 1` to keep the log live while testing button/idle behaviour.
- **Turn it off when done:** set the debug flags to 0 for release builds. The logging then compiles out completely.

---

## Releasing a new firmware version

1. **Version:** bump `currentFirmwareVersion` in [`ota.h`](ota.h), e.g. `"1.0.8"`.
2. **Build:** set the debug flags in `config.h` to 0, then use **Sketch → Export Compiled Binary**.
3. **Rename the binary** to the name OTA expects, `smart_watch_full_code.ino.bin` (`firmwareFilename` in `ota.h`). The exported file is called `smart_watch_full_code_claude.ino.bin`.
4. **GitHub release:** create a release in the firmware repository whose **tag is exactly the version string** (`1.0.8`), and attach the `.bin`.
5. **Publish:** update `version.txt` on the `main` branch to the same version string. Watches see it on their next Screen 8 check.

---

## Known limitations

- **No TLS certificate checks:** all HTTPS uses `setInsecure()`, so OTA downloads are not authenticated against tampering. Signed firmware or pinned root certificates are recommended before wide deployment.
- **SpO2 is uncalibrated:** `103 − 17·R` is an empirical line. Calibrate `SPO2_CAL_A/B` against a reference pulse oximeter. This is not a medical device.
- **NTP may be blocked:** on networks that block UDP 123, syncs upload data but report "time pending".
- **Settings reset on deep sleep:** Continuous Measuring and brightness are not saved across deep sleep or reboot.
- **Low-battery guard while charging:** "charging" is detected only once the battery reaches 4.22 V. A flat battery that has just been plugged in reads lower than that, so syncs and OTA stay blocked until it charges past 20 % / 30 % or reaches the charge voltage.
