#ifndef RTC_H
#define RTC_H

// ============================================================
// TIME KEEPING (PCF85263A RTC + NTP)
// readRTC()      current local time (IST). Source: the RTC if it holds a valid
//                time, else the ESP32 system clock once NTP set it this boot,
//                else zeros (unixTime == 0 means "time unknown").
// init_RTC()     at boot: checks the chip, forces 24 h mode, and decides
//                whether the stored time is valid (oscillator-stop/STOP flags).
// syncTimeRTC(true)  start an NTP request (needs Wi-Fi).
// syncTimeRTC()      poll from loop(): when the NTP reply arrives, write it to
//                the RTC (STOP, clear prescaler, burst-write, release STOP) and
//                verify. The old RTC time stays in use until that succeeds.
// rtcSyncCount   increments on each successful RTC write.
// ============================================================

#include <Arduino.h>
#include <WiFi.h>
#include <Wire.h>
#include <time.h>
#include <stdlib.h>
#include <atomic>
#include <esp_sntp.h>
#include <PCF85263A.h>

#include "config.h"
#include "debug.h"

static_assert(
    
    RTC_I2C_ADDR == 0x51,
    "Set RTC_I2C_ADDR to 0x51 in config.h"
);

PCF85263A rtc(Wire, RTC_I2C_ADDR);

uint32_t lastSyncUnixTime = 0;
uint32_t rtcSyncCount = 0;

bool rtcConnected = false;
bool rtcNeedsSync = true;

// True once NTP has set the ESP32 system clock this boot. While the RTC is
// unusable (never set, or a write failed), readRTC() falls back to the system
// clock so the watch keeps a valid time instead of showing --:--.
bool systemTimeValid = false;

static std::atomic<bool> rtcNtpUpdatePending{false};
static std::atomic<uint32_t> rtcNtpReplyMs{0};   // millis() when the NTP reply arrived (debug)

struct RTC_Data {
    uint32_t unixTime;
    int hour;
    int minute;
    int second;
    int day;
    int month;
    int year;
};

inline uint8_t rtcBCD(uint8_t value) {
    return static_cast<uint8_t>(
        ((value / 10) << 4) | (value % 10)
    );
}

inline bool rtcReadRegister(uint8_t reg, uint8_t& value) {
    Wire.beginTransmission(RTC_I2C_ADDR);
    Wire.write(reg);

    if (Wire.endTransmission(false) != 0) {
        return false;
    }

    if (Wire.requestFrom(
            static_cast<uint8_t>(RTC_I2C_ADDR),
            static_cast<uint8_t>(1)
        ) != 1) {
        return false;
    }

    if (!Wire.available()) {
        return false;
    }

    value = static_cast<uint8_t>(Wire.read());
    return true;
}

// Read the calendar (registers 0x01-0x07) and convert to epoch (local time).
// Replaces the library's rtc.time(), which decodes the registers without
// masking the status bits: bit 7 of Minutes (EMON) or Seconds (OS) set turns
// e.g. 17:47 (0x47 | 0x80 = 0xC7) into 17:00 + 127 min = 19:07.
// Returns 0 if the I2C read fails.
inline uint8_t rtcFromBCD(uint8_t v) { return static_cast<uint8_t>((v >> 4) * 10 + (v & 0x0F)); }

inline time_t rtcReadCalendar() {
    Wire.beginTransmission(RTC_I2C_ADDR);
    Wire.write(static_cast<uint8_t>(0x01));
    if (Wire.endTransmission(false) != 0) return 0;
    if (Wire.requestFrom(static_cast<uint8_t>(RTC_I2C_ADDR), static_cast<uint8_t>(7)) != 7) return 0;
    uint8_t r[7];
    for (uint8_t i = 0; i < 7; i++) r[i] = static_cast<uint8_t>(Wire.read());

#if DEBUG_RTC
    static bool flagsLogged = false;
    if (!flagsLogged && ((r[0] & 0x80) || (r[1] & 0x80) || (r[2] & 0xC0))) {
        flagsLogged = true;
        RTC_LOG("read: status bits set in time registers (sec=0x%02X min=0x%02X hour=0x%02X) - masked", r[0], r[1], r[2]);
    }
#endif

    struct tm t = {};
    t.tm_sec   = rtcFromBCD(r[0] & 0x7F);   // bit 7 = OS flag
    t.tm_min   = rtcFromBCD(r[1] & 0x7F);   // bit 7 = EMON
    t.tm_hour  = rtcFromBCD(r[2] & 0x3F);   // 24-hour mode
    t.tm_mday  = rtcFromBCD(r[3] & 0x3F);
    t.tm_mon   = rtcFromBCD(r[5] & 0x1F) - 1;
    t.tm_year  = rtcFromBCD(r[6]) + 100;
    t.tm_isdst = 0;
    return mktime(&t);
}

inline void rtcNtpSyncCallback(struct timeval* tv) {
    (void)tv;
    rtcNtpReplyMs.store(millis());   // no Serial here: runs in the lwIP task
    rtcNtpUpdatePending.store(true);
}

// "YYYY-MM-DD HH:MM:SS" in local time, or "invalid"
inline const char* rtcFormatEpoch(time_t epoch, char* buf, size_t len) {
    struct tm t = {};
    if (epoch <= 0 || localtime_r(&epoch, &t) == nullptr) { snprintf(buf, len, "invalid(%ld)", (long)epoch); return buf; }
    strftime(buf, len, "%Y-%m-%d %H:%M:%S", &t);
    return buf;
}

inline bool init_RTC() {
    setenv("TZ", "IST-5:30", 1);
    tzset();

    rtcConnected = false;
    rtcNeedsSync = true;

    if (!rtc.ping()) {
        RTC_LOG("init: no ACK from PCF85263A at 0x%02X - check wiring/power", RTC_I2C_ADDR);
        return false;
    }
    RTC_LOG("init: PCF85263A found at 0x%02X", RTC_I2C_ADDR);

    rtc.begin();

    uint8_t oscillator = 0;
    uint8_t functionReg = 0;

    if (!rtcReadRegister(0x25, oscillator) ||
        !rtcReadRegister(0x28, functionReg)) {
        RTC_LOG("init: FAILED reading Oscillator(0x25)/Function(0x28) registers");
        return false;
    }
    RTC_LOG("init: Oscillator=0x%02X (12h mode=%d) Function=0x%02X", oscillator, (oscillator & 0x20) ? 1 : 0, functionReg);

    // Preserve your currently working crystal settings.
    const uint8_t crystalLoad = 0x00;
    const uint8_t crystalDrive = 0x08;

    const bool modeChanged =
        ((oscillator & 0x20) != 0) ||
        ((functionReg & 0x10) != 0);

    const uint8_t desiredOscillator =
        static_cast<uint8_t>(
            (oscillator & 0xD0) |
            crystalLoad |
            crystalDrive
        );

    const uint8_t desiredFunction =
        static_cast<uint8_t>(functionReg & 0xE7);

    // Avoid unnecessary configuration writes on subsequent boots.
    if (oscillator != desiredOscillator) {
        if (rtc.reg_w(
                PCF85263A::Oscillator,
                desiredOscillator
            ) != 2) {
            RTC_LOG("init: FAILED writing Oscillator=0x%02X", desiredOscillator);
            return false;
        }
        RTC_LOG("init: Oscillator 0x%02X -> 0x%02X", oscillator, desiredOscillator);
    }

    if (functionReg != desiredFunction) {
        if (rtc.reg_w(
                PCF85263A::Function,
                desiredFunction
            ) != 2) {
            RTC_LOG("init: FAILED writing Function=0x%02X", desiredFunction);
            return false;
        }
        RTC_LOG("init: Function 0x%02X -> 0x%02X", functionReg, desiredFunction);
    }

    uint8_t seconds = 0;
    uint8_t stop = 0;

    if (!rtcReadRegister(0x01, seconds) ||
        !rtcReadRegister(0x2E, stop)) {
        RTC_LOG("init: FAILED reading Seconds(0x01)/Stop(0x2E)");
        return false;
    }

    rtcConnected = true;

    rtcNeedsSync =
        modeChanged ||
        ((seconds & 0x80) != 0) ||
        ((stop & 0x01) != 0);

#if DEBUG_RTC
    {
        char buf[32];
        RTC_LOG("init: OS flag=%d STOP=%d modeChanged=%d -> %s", (seconds & 0x80) ? 1 : 0, stop & 0x01, modeChanged ? 1 : 0,
                rtcNeedsSync ? "time INVALID, needs NTP sync" : "time valid");
        if (!rtcNeedsSync) RTC_LOG("init: RTC time = %s", rtcFormatEpoch(rtcReadCalendar(), buf, sizeof(buf)));
    }
#endif
    return true;
}

// Fill RTC_Data from an epoch; zeros if the epoch isn't a plausible date.
inline RTC_Data rtcDataFromEpoch(time_t epoch) {
    RTC_Data data = {};
    struct tm local = {};

    if (epoch < 0 ||
        localtime_r(&epoch, &local) == nullptr ||
        local.tm_year < 100 ||
        local.tm_year > 199) {
        return data;
    }

    data.unixTime = static_cast<uint32_t>(epoch);
    data.hour = local.tm_hour;
    data.minute = local.tm_min;
    data.second = local.tm_sec;
    data.day = local.tm_mday;
    data.month = local.tm_mon + 1;
    data.year = local.tm_year + 1900;

    return data;
}

// Current time: the RTC when it holds a valid time, otherwise the system clock
// if NTP has set it this boot, otherwise zeros (unixTime == 0 = time unknown).
// Which source readRTC() last used: 'R' = RTC, 'S' = system clock, '-' = none
char rtcTimeSource = '?';

inline void rtcNoteSource(char src, const char* why) {
    if (src == rtcTimeSource) return;
    RTC_LOG("time source: %s -> %s (%s)",
            rtcTimeSource == 'R' ? "RTC" : rtcTimeSource == 'S' ? "system clock" : rtcTimeSource == '-' ? "NONE" : "?",
            src == 'R' ? "RTC" : src == 'S' ? "system clock" : "NONE (clock shows --:--)", why);
    rtcTimeSource = src;
}

inline RTC_Data readRTC() {
    const char* why = !rtcConnected ? "RTC not connected" : "RTC needs sync";
    if (rtcConnected && !rtcNeedsSync) {
        uint8_t seconds = 0;
        uint8_t stop = 0;

        if (rtcReadRegister(0x01, seconds) &&
            rtcReadRegister(0x2E, stop)) {
            if ((seconds & 0x80) || (stop & 0x01)) {
                RTC_LOG("read: oscillator-stop flag=%d STOP=%d -> RTC time invalid", (seconds & 0x80) ? 1 : 0, stop & 0x01);
                rtcNeedsSync = true;         // oscillator stopped: RTC time is invalid
                why = "oscillator stopped";
            } else {
                time_t e = rtcReadCalendar();
                RTC_Data data = rtcDataFromEpoch(e);
                if (data.unixTime != 0) { rtcNoteSource('R', "RTC valid"); return data; }
                RTC_LOG("read: RTC date implausible (epoch %ld)", (long)e);
                why = "RTC date implausible";
            }
        } else {
            why = "I2C read failed";
        }
        // a transient I2C error falls through to the system clock below
    }

    if (systemTimeValid) {
        rtcNoteSource('S', why);
        return rtcDataFromEpoch(time(nullptr));
    }

    rtcNoteSource('-', why);
    return RTC_Data{};
}

inline void syncTimeRTC(bool requestFreshNtp = false) {
    static bool ntpStarted = false;
    static bool attemptedWrite = false;
    static uint32_t lastAttemptMs = 0;
    static uint32_t ntpRequestMs = 0;     // debug: when the current request was sent
    static bool noReplyWarned = false;

    if (!ntpStarted || requestFreshNtp) {
        if (WiFi.status() != WL_CONNECTED) {
            if (requestFreshNtp) RTC_LOG("ntp: request skipped - Wi-Fi not connected (status %d)", (int)WiFi.status());
            return;
        }
        ntpRequestMs = millis(); noReplyWarned = false;
        RTC_LOG("ntp: request sent (servers pool.ntp.org, time.google.com, time.cloudflare.com; reply may take 0-5 s, retries every 15 s)");

        rtcNtpUpdatePending.store(false);

        sntp_set_time_sync_notification_cb(
            rtcNtpSyncCallback
        );

        configTzTime(
            "IST-5:30",
            "pool.ntp.org",
            "time.google.com",
            "time.cloudflare.com"
        );

        ntpStarted = true;
        attemptedWrite = false;
        return;
    }

    if (!rtcNtpUpdatePending.load()) {
        if (ntpRequestMs && !noReplyWarned && millis() - ntpRequestMs > 15000UL) {
            noReplyWarned = true;
            RTC_LOG("ntp: NO reply 15 s after request (Wi-Fi status %d, IP %s). UDP port 123 blocked? DNS failing?",
                    (int)WiFi.status(), WiFi.localIP().toString().c_str());
        }
        return;
    }

    const uint32_t nowMs = millis();

    if (attemptedWrite &&
        static_cast<uint32_t>(nowMs - lastAttemptMs) < 5000UL) {
        return;
    }

    attemptedWrite = true;
    lastAttemptMs = nowMs;

    if (!rtcNtpUpdatePending.exchange(false)) {
        return;
    }

    time_t epoch = time(nullptr);
    struct tm ntpTime = {};
#if DEBUG_RTC
    char dbuf[32];
    if (ntpRequestMs) {
        RTC_LOG("ntp: reply received %lu ms after request, system time = %s",
                (unsigned long)(rtcNtpReplyMs.load() - ntpRequestMs), rtcFormatEpoch(epoch, dbuf, sizeof(dbuf)));
        ntpRequestMs = 0;
    }
    RTC_LOG("write: attempt to set RTC from system time");
#endif

    if (localtime_r(&epoch, &ntpTime) == nullptr ||
        ntpTime.tm_year < 100 ||
        ntpTime.tm_year > 199) {
        RTC_LOG("write: system time implausible (epoch %ld) - retry in 5 s", (long)epoch);
        rtcNtpUpdatePending.store(true);
        return;
    }

    // The new time has been acquired (the system clock now holds it). Until the
    // RTC is rewritten, the old RTC time stays in use; if the rewrite fails, the
    // system clock is the fallback - the time is never left unknown.
    systemTimeValid = true;

    uint8_t oscillator = 0;
    uint8_t functionReg = 0;

    if (!rtcReadRegister(0x25, oscillator) ||
        !rtcReadRegister(0x28, functionReg)) {
        RTC_LOG("write: FAILED reading Oscillator/Function (I2C) - RTC untouched, retry in 5 s");
        rtcNtpUpdatePending.store(true);
        return;
    }

    rtcConnected = true;

    const uint8_t desiredOscillator =
        static_cast<uint8_t>(oscillator & 0xDF);

    const uint8_t desiredFunction =
        static_cast<uint8_t>(functionReg & 0xE7);

    if (oscillator != desiredOscillator) {
        if (rtc.reg_w(
                PCF85263A::Oscillator,
                desiredOscillator
            ) != 2) {
            RTC_LOG("write: FAILED setting 24h mode (Oscillator=0x%02X) - retry in 5 s", desiredOscillator);
            rtcNtpUpdatePending.store(true);
            return;
        }
    }

    if (functionReg != desiredFunction) {
        if (rtc.reg_w(
                PCF85263A::Function,
                desiredFunction
            ) != 2) {
            RTC_LOG("write: FAILED writing Function=0x%02X - retry in 5 s", desiredFunction);
            rtcNtpUpdatePending.store(true);
            return;
        }
    }

    epoch = time(nullptr);

    if (localtime_r(&epoch, &ntpTime) == nullptr ||
        ntpTime.tm_year < 100 ||
        ntpTime.tm_year > 199) {
        RTC_LOG("write: system time implausible (epoch %ld) - retry in 5 s", (long)epoch);
        rtcNtpUpdatePending.store(true);
        return;
    }

    uint8_t payload[10] = {
        0x01,                         // STOP
        0xA4,                         // Clear prescaler
        0x00,                         // Hundredths
        rtcBCD(ntpTime.tm_sec),
        rtcBCD(ntpTime.tm_min),
        rtcBCD(ntpTime.tm_hour),
        rtcBCD(ntpTime.tm_mday),
        rtcBCD(ntpTime.tm_wday),
        rtcBCD(ntpTime.tm_mon + 1),
        rtcBCD(ntpTime.tm_year - 100)
    };

    // The old RTC time stays valid until the write below actually touches the
    // calendar: every failure before this point leaves the RTC untouched.
    const int calendarResult = rtc.reg_w(
        PCF85263A::Stop_enable,
        payload,
        sizeof(payload)
    );

    // Always attempt to release STOP.
    const int startResult = rtc.reg_w(
        PCF85263A::Stop_enable,
        static_cast<uint8_t>(0x00)
    );

    if (calendarResult != 11 || startResult != 2) {
        RTC_LOG("write: FAILED calendar burst=%d (want 11) start=%d (want 2) - using system clock, retry in 5 s",
                calendarResult, startResult);
        // A failed burst may have stopped the clock or half-written the
        // calendar, so the RTC can no longer be trusted. Use the system clock
        // (which holds the new NTP time) until a retry succeeds.
        rtcNeedsSync = true;
        rtcNtpUpdatePending.store(true);
        return;
    }

    uint8_t seconds = 0;
    uint8_t stop = 0;

    if (!rtcReadRegister(0x01, seconds) ||
        !rtcReadRegister(0x2E, stop)) {
        RTC_LOG("write: FAILED reading back Seconds/Stop - using system clock, retry in 5 s");
        rtcNeedsSync = true;          // can't confirm the new calendar: fall back
        rtcNtpUpdatePending.store(true);
        return;
    }

    if ((seconds & 0x80) || (stop & 0x01)) {
        RTC_LOG("write: verify FAILED oscillator-stop flag=%d STOP=%d (crystal not running?) - using system clock, retry in 5 s",
                (seconds & 0x80) ? 1 : 0, stop & 0x01);
        rtcNeedsSync = true;          // written but clock not running: fall back
        rtcNtpUpdatePending.store(true);
        return;
    }

    rtcNeedsSync = false;
    lastSyncUnixTime = static_cast<uint32_t>(epoch);
    ++rtcSyncCount;
    RTC_LOG("write: OK - RTC set to %s (sync #%lu)", rtcFormatEpoch(epoch, dbuf, sizeof(dbuf)), (unsigned long)rtcSyncCount);
}

// Full RTC state dump (serial command 'r')
inline void rtcDebugDump() {
    char buf[32];
    Serial.println(F("------------- RTC DUMP -------------"));
    Serial.printf("rtcConnected=%d rtcNeedsSync=%d systemTimeValid=%d source=%c syncCount=%lu ntpPending=%d\n",
                  rtcConnected, rtcNeedsSync, systemTimeValid, rtcTimeSource,
                  (unsigned long)rtcSyncCount, rtcNtpUpdatePending.load() ? 1 : 0);
    if (!rtc.ping()) { Serial.printf("PCF85263A at 0x%02X: NO ACK\n", RTC_I2C_ADDR); }
    else {
        uint8_t r[8]; bool ok = true;
        for (uint8_t i = 0; i < 8; i++) ok &= rtcReadRegister(i, r[i]);
        uint8_t osc = 0, fn = 0, stp = 0;
        ok &= rtcReadRegister(0x25, osc); ok &= rtcReadRegister(0x28, fn); ok &= rtcReadRegister(0x2E, stp);
        if (!ok) Serial.println("I2C read error during dump");
        Serial.printf("raw 00-07: %02X %02X %02X %02X %02X %02X %02X %02X  osc(25)=%02X func(28)=%02X stop(2E)=%02X\n",
                      r[0], r[1], r[2], r[3], r[4], r[5], r[6], r[7], osc, fn, stp);
        Serial.printf("decoded : 20%02X-%02X-%02X %02X:%02X:%02X.%02X wday=%X  OSflag=%d STOP=%d 12h=%d\n",
                      r[7], r[6] & 0x1F, r[4] & 0x3F, r[3] & 0x3F, r[2] & 0x7F, r[1] & 0x7F, r[0], r[5] & 0x07,
                      (r[1] & 0x80) ? 1 : 0, stp & 0x01, (osc & 0x20) ? 1 : 0);
        Serial.printf("calendar  : %s (masked, used by the watch)\n", rtcFormatEpoch(rtcReadCalendar(), buf, sizeof(buf)));
        Serial.printf("rtc.time(): %s (library, unmasked)\n", rtcFormatEpoch(rtc.time(nullptr), buf, sizeof(buf)));
    }
    Serial.printf("system time: %s\n", rtcFormatEpoch(time(nullptr), buf, sizeof(buf)));
    Serial.printf("last sync  : %s\n", lastSyncUnixTime ? rtcFormatEpoch(lastSyncUnixTime, buf, sizeof(buf)) : "never (this boot)");
    RTC_Data now = readRTC();
    Serial.printf("readRTC()  : %s (source %c)\n", now.unixTime ? rtcFormatEpoch(now.unixTime, buf, sizeof(buf)) : "UNKNOWN", rtcTimeSource);
    Serial.println(F("------------------------------------"));
}

#endif // RTC_H