#ifndef AHT10_NB_H
#define AHT10_NB_H

// ============================================================
// AHT10 - non-blocking driver (AHT10 / AHT15 / AHT20 compatible)
//
// Why: Adafruit_AHTX0 waits with `while (getStatus() & BUSY)`. A failed I2C
// read returns 0xFF (busy bit set), so a loose wire or bus glitch hangs the
// whole program forever. Every call here is bounded by the Wire timeout and
// a measurement that takes too long ends in an error instead of a hang.
//
// Usage (call update() from loop()):
//   AHT10 aht;
//   aht.begin(Wire);                 // ~40 ms, bounded
//   aht.startMeasurement();          // returns immediately
//   ... each loop:
//   switch (aht.update()) {
//     case AHT10::READY: use aht.temperature(), aht.humidity(); break;
//     case AHT10::ERROR: sensor not answering / timed out;      break;
//     default: still busy or idle
//   }
// ============================================================

#include <Arduino.h>
#include <Wire.h>

class AHT10 {
public:
  enum Status : uint8_t {
    IDLE,       // no measurement in progress
    BUSY,       // measurement running, keep calling update()
    READY,      // new values available (reported once per measurement)
    ERROR       // I2C failure, not calibrated, or measurement timeout
  };

  static const uint8_t  DEFAULT_ADDRESS   = 0x38;
  static const uint16_t MEASURE_TIME_MS   = 80;    // datasheet: >= 75 ms
  static const uint16_t MEASURE_TIMEOUT_MS = 300;  // give up after this

  // Soft reset + calibrate. Returns false if the sensor does not answer.
  bool begin(TwoWire& wire = Wire, uint8_t address = DEFAULT_ADDRESS);

  // True after a successful begin() (and no I2C failure since).
  bool present() const { return _present; }

  // Trigger one measurement. False if the sensor is absent or the write failed.
  bool startMeasurement();

  // Drive the measurement; call often. Non-blocking.
  Status update();

  // Abandon a measurement in progress.
  void cancel() { _state = IDLE; }

  bool  busy() const        { return _state == BUSY; }
  float temperature() const { return _temperature; }   // deg C, valid after READY
  float humidity() const    { return _humidity; }      // %RH, valid after READY

private:
  bool writeCommand(uint8_t cmd, uint8_t arg1, uint8_t arg2, bool withArgs);
  bool readBytes(uint8_t* buf, uint8_t len);
  bool readStatus(uint8_t& status);

  TwoWire* _wire = nullptr;
  uint8_t  _address = DEFAULT_ADDRESS;
  bool     _present = false;
  Status   _state = IDLE;
  uint32_t _startMs = 0;
  float    _temperature = NAN;
  float    _humidity = NAN;
};

#endif // AHT10_NB_H
