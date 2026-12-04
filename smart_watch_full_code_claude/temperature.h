#ifndef TEMPERATURE_H
#define TEMPERATURE_H

// ============================================================
// TEMPERATURE / HUMIDITY (AHT10)
// Thin wrapper around the non-blocking driver in src/AHT10. The measurement
// state machine in the main sketch calls aht.startMeasurement() and polls
// aht.update() every loop pass; nothing here ever waits in a loop.
// Note: the AHT10 measures the surrounding air, not body temperature.
// ============================================================

#include <Arduino.h>
#include <Wire.h>
#include "src/AHT10/AHT10.h"   // non-blocking driver (replaces Adafruit_AHTX0)

// 1. Data Structure
struct AHT10_Data {
    float temperature;
    float humidity;
};

// 2. Global instance of the sensor
AHT10 aht;

// 3. Setup Function (bounded: returns false instead of hanging)
inline bool init_AHT10() {
  if (!aht.begin(Wire)) {
    Serial.println("Could not find AHT10? Check wiring");
    return false;
  }
  Serial.println("AHT10 found");
  return true;
}

inline bool aht10_present() { return aht.present(); }

#endif
