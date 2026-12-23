// --------------------------------------------------------------------------------------
// Project: MicroManipulatorStepper - ESP32-S3 port
// License: MIT (see LICENSE file for full description)
//
// Host communication over the ESP32-S3 native USB port (USB-Serial-JTAG peripheral).
// Replaces the Arduino 'Serial' (USB CDC) object of the Pico firmware. The host sees a
// normal virtual COM port; the baud rate setting is ignored like with any USB CDC port.
// --------------------------------------------------------------------------------------

#pragma once

#include <stddef.h>

namespace SerialPort {
  // installs the driver (safe to call multiple times)
  void begin();

  // true if a USB host is attached and polling the port
  bool connected();

  // non-blocking read of up to max_len bytes, returns the number of bytes read
  int read(char* buf, size_t max_len);

  // blocking write of the complete buffer (drops data only if no host is attached)
  void write(const char* data, size_t len);
  void write(const char* str);

  // non-blocking: writes the complete buffer or nothing, returns true on success
  bool try_write(const char* data, size_t len);
}
