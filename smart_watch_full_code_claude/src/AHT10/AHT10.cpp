#include "AHT10.h"

namespace {
const uint8_t CMD_SOFT_RESET    = 0xBA;
const uint8_t CMD_CALIBRATE_10  = 0xE1;   // AHT10 / AHT15
const uint8_t CMD_CALIBRATE_20  = 0xBE;   // AHT20
const uint8_t CMD_TRIGGER       = 0xAC;
const uint8_t STATUS_BUSY       = 0x80;
const uint8_t STATUS_CALIBRATED = 0x08;
}

bool AHT10::writeCommand(uint8_t cmd, uint8_t arg1, uint8_t arg2, bool withArgs) {
  _wire->beginTransmission(_address);
  _wire->write(cmd);
  if (withArgs) { _wire->write(arg1); _wire->write(arg2); }
  return _wire->endTransmission() == 0;
}

bool AHT10::readBytes(uint8_t* buf, uint8_t len) {
  if (_wire->requestFrom(_address, len) != len) return false;
  for (uint8_t i = 0; i < len; i++) buf[i] = (uint8_t)_wire->read();
  return true;
}

bool AHT10::readStatus(uint8_t& status) {
  return readBytes(&status, 1);
}

bool AHT10::begin(TwoWire& wire, uint8_t address) {
  _wire = &wire;
  _address = address;
  _present = false;
  _state = IDLE;

  if (!writeCommand(CMD_SOFT_RESET, 0, 0, false)) return false;
  delay(20);                                       // datasheet: < 20 ms after reset

  // Calibrate (AHT10 command first, AHT20 as fallback), then wait - bounded.
  if (!writeCommand(CMD_CALIBRATE_10, 0x08, 0x00, true) &&
      !writeCommand(CMD_CALIBRATE_20, 0x08, 0x00, true)) return false;

  uint8_t status = 0;
  for (uint8_t tries = 0; tries < 10; tries++) {   // at most ~100 ms
    delay(10);
    if (!readStatus(status)) return false;          // read failure = absent, not "busy"
    if (!(status & STATUS_BUSY)) break;
  }
  if (status & STATUS_BUSY) return false;
  if (!(status & STATUS_CALIBRATED)) return false;

  _present = true;
  return true;
}

bool AHT10::startMeasurement() {
  if (!_present) return false;
  if (!writeCommand(CMD_TRIGGER, 0x33, 0x00, true)) {
    _present = false;                               // lost the sensor; begin() again
    _state = ERROR;
    return false;
  }
  _startMs = millis();
  _state = BUSY;
  return true;
}

AHT10::Status AHT10::update() {
  if (_state == READY || _state == ERROR) {         // report once, then go idle
    Status s = _state;
    _state = IDLE;
    return s;
  }
  if (_state != BUSY) return IDLE;

  uint32_t elapsed = millis() - _startMs;
  if (elapsed < MEASURE_TIME_MS) return BUSY;

  uint8_t d[6];
  if (!readBytes(d, sizeof(d))) {
    _present = false;
    _state = IDLE;
    return ERROR;
  }
  if (d[0] & STATUS_BUSY) {
    if (elapsed > MEASURE_TIMEOUT_MS) { _state = IDLE; return ERROR; }
    return BUSY;                                    // try again next update()
  }

  uint32_t rawHum  = ((uint32_t)d[1] << 12) | ((uint32_t)d[2] << 4) | (d[3] >> 4);
  uint32_t rawTemp = (((uint32_t)d[3] & 0x0F) << 16) | ((uint32_t)d[4] << 8) | d[5];
  _humidity    = rawHum * 100.0f / 1048576.0f;
  _temperature = rawTemp * 200.0f / 1048576.0f - 50.0f;
  if (_humidity > 100.0f) _humidity = 100.0f;

  _state = IDLE;
  return READY;
}
