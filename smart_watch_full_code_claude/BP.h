#ifndef BP_H
#define BP_H

// ============================================================
// BLOOD PRESSURE MONITOR (UART log parser)
// The external BP monitor prints a text log on its UART. We listen on
// Serial1 (RX GPIO44, 115200 baud) and parse it line by line:
//   "startBPTest"            -> 's' measurement started
//   "end test" (+ "err:N")   -> 'f' finished pumping / 'e' error
//   "MSG_POWER_DOWN"         -> 'o' monitor switched off
//   "save record" + next line of hex "SYS DIA MAP HR" -> 'v' valid result
// readBP() is non-blocking; it returns 'n' when no bytes arrived this call.
// ============================================================

#include <Arduino.h>

#define BP_RX_PIN 44 // Default RX pin near the USB-C port on ESP32-S3 Zero 
#define BP_TX_PIN 43 // Default TX pin (unused, but mapped to board layout)

// GPIO43/44 are UART0's default pins. If "USB CDC On Boot" is disabled, Serial
// also runs on UART0 over these pins and collides with the BP monitor link.
#if defined(ARDUINO_USB_CDC_ON_BOOT) && !ARDUINO_USB_CDC_ON_BOOT
#error "BP.h: Serial1 uses GPIO44/43 (UART0 pins). Set Tools > USB CDC On Boot > Enabled so Serial uses native USB."
#endif

#define BP_MAX_LINE 160 // longest log line kept; longer garbage is truncated

// 1. Data Structure
struct BP_Data {
  int sys;
  int dia;
  int heart; 
  // 'n'=no bytes received, 'w'=bytes received but no event, 's'=start,
  // 'f'=finished pumping, 'e'=error, 'o'=off, 'v'=valid reading
  char status;
};

// 2. Global state variables for the BP monitor
String bp_currentLine = "";
bool bp_expecting_result = false;

// 3. Setup Function 
inline bool init_BP() {
  bp_currentLine = "";
  bp_currentLine.reserve(BP_MAX_LINE);
  bp_expecting_result = false;

  // Initialize Serial1 using the default hardware pins
  Serial1.begin(115200, SERIAL_8N1, BP_RX_PIN, BP_TX_PIN);
  while (Serial1.available()) Serial1.read(); // drop stale bytes
  
  // Serial1.begin doesn't return a boolean, so if the board initializes, it's true.
  return true; 
}

// --- Helper Logic for Parsing (Internal to this file) ---
inline BP_Data processMonitorData(const String& line) {
  BP_Data result = {0, 0, 0, 'w'}; // Default state: data seen, no event

  if (line.length() == 0) return result;

  // Detect Start of Measurement
  if (line.indexOf("startBPTest") != -1) {
    result.status = 's';
    return result;
  }
  
  // Detect End of Measurement & Errors
  if (line.indexOf("end test") != -1) {
    if (line.indexOf("err:2") != -1 || line.indexOf("err:4") != -1 || line.indexOf("err:6") != -1) {
      result.status = 'e'; // Error detected
    } else {
      result.status = 'f'; // Finished pumping
    }
    return result;
  }

  // Detect Power Down
  if (line.indexOf("MSG_POWER_DOWN") != -1) {
    result.status = 'o';
    return result;
  }

  // Detect the trigger for the final result payload
  if (line.indexOf("save record") != -1) {
    bp_expecting_result = true;
    return result;
  }

  // Parse the Hex Payload (e.g., "93 5C 82 4A ...")
  if (bp_expecting_result) {
    int sys, dia, map_val, hr;
    int parsed = sscanf(line.c_str(), "%x %x %x %x", &sys, &dia, &map_val, &hr);
    
    if (parsed >= 4) {
      result.sys = sys;
      result.dia = dia;
      result.heart = hr;
      result.status = 'v'; // 'v' for Valid data captured!
    }
    bp_expecting_result = false; // Reset the flag
  }
  
  return result;
}

// 4. Read Function (non-blocking)
inline BP_Data readBP() {
  BP_Data data = {0, 0, 0, 'n'}; // nothing received yet
  bool got_bytes = false;

  while (Serial1.available()) {
    char c = Serial1.read();
    got_bytes = true;
    
    if (c == '\n') {
      bp_currentLine.trim(); 
      data = processMonitorData(bp_currentLine);
      bp_currentLine = ""; // Reset buffer
      
      // If a major event happened (data valid, error, turn off), return it immediately
      if (data.status != 'w') {
        return data;
      }
    } else if (c != '\r' && bp_currentLine.length() < BP_MAX_LINE) {
      bp_currentLine += c; 
    }
  }

  if (got_bytes && data.status == 'n') data.status = 'w';
  return data;
}

inline void stop_BP() {
  Serial1.end();
  Serial.println("BP Monitor UART channel shut down to save power.");
}

#endif
