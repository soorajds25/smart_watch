#ifndef DEBUG_H
#define DEBUG_H

// Debug logging macros. Enable/disable in config.h (DEBUG_RTC, DEBUG_BUTTON).
// Output format: [   12345 ms][TAG] message

#include <Arduino.h>
#include <stdarg.h>
#include "config.h"

#ifndef DEBUG_RTC
#define DEBUG_RTC 0
#endif
#ifndef DEBUG_BUTTON
#define DEBUG_BUTTON 0
#endif
#ifndef DEBUG_NO_SLEEP
#define DEBUG_NO_SLEEP 0
#endif

// USB serial on the ESP32-S3 (core 2.0.12) can block forever when nothing is
// reading it - after light sleep, or with the cable unplugged. Debug output
// therefore never blocks: a message that doesn't fit in the free TX buffer is
// dropped (and the number of dropped lines is reported later).
inline void dbg_printf(const char* fmt, ...) __attribute__((format(printf, 1, 2)));
inline void dbg_printf(const char* fmt, ...) {
  static uint32_t dropped = 0;
  char buf[224];
  va_list ap;
  va_start(ap, fmt);
  int n = vsnprintf(buf, sizeof(buf), fmt, ap);
  va_end(ap);
  if (n <= 0) return;
  if (n >= (int)sizeof(buf)) n = sizeof(buf) - 1;
  if (Serial.availableForWrite() < n) { dropped++; return; }
  if (dropped) {
    char note[48];
    int m = snprintf(note, sizeof(note), "[...%lu debug lines dropped]\n", (unsigned long)dropped);
    if (Serial.availableForWrite() >= n + m) { Serial.write((const uint8_t*)note, m); dropped = 0; }
  }
  Serial.write((const uint8_t*)buf, n);
}

#define DBG_PRINT(tag, fmt, ...) dbg_printf("[%8lu ms][" tag "] " fmt "\n", (unsigned long)millis(), ##__VA_ARGS__)

#if DEBUG_RTC
#define RTC_LOG(fmt, ...) DBG_PRINT("RTC", fmt, ##__VA_ARGS__)
#else
#define RTC_LOG(fmt, ...) do {} while (0)
#endif

#if DEBUG_BUTTON
#define BTN_LOG(fmt, ...) DBG_PRINT("BTN", fmt, ##__VA_ARGS__)
#define PWR_LOG(fmt, ...) DBG_PRINT("PWR", fmt, ##__VA_ARGS__)
#else
#define BTN_LOG(fmt, ...) do {} while (0)
#define PWR_LOG(fmt, ...) do {} while (0)
#endif

// Replacement for Serial.flush() before sleeping. HWCDC::flush() in core 2.0.12
// loops forever while unsent data is queued and the host isn't reading (after
// light sleep, or on battery with no USB host) - the watch then freezes with the
// screen off. Give the bytes a moment instead, and never hang.
inline void serial_flush_bounded() { delay(15); }

// TinyUSB CDC (Tools > USB Mode = "USB-OTG (TinyUSB)") spins forever in write()
// when its buffer is full and the host stopped reading (e.g. after light sleep).
#if defined(ARDUINO_USB_MODE) && (ARDUINO_USB_MODE == 0) && defined(ARDUINO_USB_CDC_ON_BOOT) && ARDUINO_USB_CDC_ON_BOOT
#warning "USB Mode is TinyUSB: Serial writes can hang after light sleep. Use Tools > USB Mode > Hardware CDC and JTAG."
#endif

#endif // DEBUG_H
