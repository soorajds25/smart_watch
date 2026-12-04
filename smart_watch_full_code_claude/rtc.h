#ifndef RTC_H
#define RTC_H

#include <Arduino.h>
#include <WiFi.h>
#include <Wire.h>
#include <time.h>
#include <stdlib.h>
#include <atomic>
#include <esp_sntp.h>
#include <PCF85263A.h>

#include "config.h"

static_assert(
    
    RTC_I2C_ADDR == 0x51,
    "Set RTC_I2C_ADDR to 0x51 in config.h"
);

PCF85263A rtc(Wire, RTC_I2C_ADDR);

uint32_t lastSyncUnixTime = 0;
uint32_t rtcSyncCount = 0;

bool rtcConnected = false;
bool rtcNeedsSync = true;

static std::atomic<bool> rtcNtpUpdatePending{false};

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

inline void rtcNtpSyncCallback(struct timeval* tv) {
    (void)tv;
    rtcNtpUpdatePending.store(true);
}

inline bool init_RTC() {
    setenv("TZ", "IST-5:30", 1);
    tzset();

    rtcConnected = false;
    rtcNeedsSync = true;

    if (!rtc.ping()) {
        return false;
    }

    rtc.begin();

    uint8_t oscillator = 0;
    uint8_t functionReg = 0;

    if (!rtcReadRegister(0x25, oscillator) ||
        !rtcReadRegister(0x28, functionReg)) {
        return false;
    }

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
            return false;
        }
    }

    if (functionReg != desiredFunction) {
        if (rtc.reg_w(
                PCF85263A::Function,
                desiredFunction
            ) != 2) {
            return false;
        }
    }

    uint8_t seconds = 0;
    uint8_t stop = 0;

    if (!rtcReadRegister(0x01, seconds) ||
        !rtcReadRegister(0x2E, stop)) {
        return false;
    }

    rtcConnected = true;

    rtcNeedsSync =
        modeChanged ||
        ((seconds & 0x80) != 0) ||
        ((stop & 0x01) != 0);

    return true;
}

inline RTC_Data readRTC() {
    RTC_Data data = {};

    if (!rtcConnected || rtcNeedsSync) {
        return data;
    }

    uint8_t seconds = 0;
    uint8_t stop = 0;

    if (!rtcReadRegister(0x01, seconds) ||
        !rtcReadRegister(0x2E, stop)) {
        return data;
    }

    if ((seconds & 0x80) || (stop & 0x01)) {
        rtcNeedsSync = true;
        return data;
    }

    time_t epoch = rtc.time(nullptr);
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

inline void syncTimeRTC(bool requestFreshNtp = false) {
    static bool ntpStarted = false;
    static bool attemptedWrite = false;
    static uint32_t lastAttemptMs = 0;

    if (!ntpStarted || requestFreshNtp) {
        if (WiFi.status() != WL_CONNECTED) {
            return;
        }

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

    if (localtime_r(&epoch, &ntpTime) == nullptr ||
        ntpTime.tm_year < 100 ||
        ntpTime.tm_year > 199) {
        rtcNtpUpdatePending.store(true);
        return;
    }

    uint8_t oscillator = 0;
    uint8_t functionReg = 0;

    if (!rtcReadRegister(0x25, oscillator) ||
        !rtcReadRegister(0x28, functionReg)) {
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
            rtcNtpUpdatePending.store(true);
            return;
        }
    }

    if (functionReg != desiredFunction) {
        if (rtc.reg_w(
                PCF85263A::Function,
                desiredFunction
            ) != 2) {
            rtcNtpUpdatePending.store(true);
            return;
        }
    }

    epoch = time(nullptr);

    if (localtime_r(&epoch, &ntpTime) == nullptr ||
        ntpTime.tm_year < 100 ||
        ntpTime.tm_year > 199) {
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

    rtcNeedsSync = true;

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
        rtcNtpUpdatePending.store(true);
        return;
    }

    uint8_t seconds = 0;
    uint8_t stop = 0;

    if (!rtcReadRegister(0x01, seconds) ||
        !rtcReadRegister(0x2E, stop)) {
        rtcNtpUpdatePending.store(true);
        return;
    }

    if ((seconds & 0x80) || (stop & 0x01)) {
        rtcNtpUpdatePending.store(true);
        return;
    }

    rtcNeedsSync = false;
    lastSyncUnixTime = static_cast<uint32_t>(epoch);
    ++rtcSyncCount;
}

#endif // RTC_H