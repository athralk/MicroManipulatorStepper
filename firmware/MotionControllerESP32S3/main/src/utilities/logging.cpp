// --------------------------------------------------------------------------------------
// Project: MicroManipulatorStepper
// License: MIT (see LICENSE file for full description)
//          All text in here must be included in any redistribution.
// Author:  M. S. (diffraction limited)
// --------------------------------------------------------------------------------------

#include "logging.h"
#include "platform/platform.h"
#include "platform/serial_port.h"
#include <stdio.h>
#include <stdarg.h>
#include <string.h>

Logger& Logger::instance() {
  static Logger logger;
  return logger;
}

void Logger::begin(unsigned long baudrate, bool wait_for_connection) {
  (void)baudrate;  // USB port, baud rate is irrelevant
  SerialPort::begin();
  if(wait_for_connection)
    while(!SerialPort::connected())
      sleep_ms(10);
}

void Logger::set_level(ELogLevel level) {
  current_level = level;
}

void Logger::debug(const char* fmt, ...) {
  if (current_level <= ELogLevel::DEBUG) {
      va_list args;
      va_start(args, fmt);
      log(ELogLevel::DEBUG, fmt, args);
      va_end(args);
  }
}

void Logger::info(const char* fmt, ...) {
  if (current_level <= ELogLevel::INFO) {
      va_list args;
      va_start(args, fmt);
      log(ELogLevel::INFO, fmt, args);
      va_end(args);
  }
}

void Logger::warn(const char* fmt, ...) {
  if (current_level <= ELogLevel::WARN) {
      va_list args;
      va_start(args, fmt);
      log(ELogLevel::WARN, fmt, args);
      va_end(args);
  }
}

void Logger::error(const char* fmt, ...) {
  if (current_level <= ELogLevel::ERROR) {
      va_list args;
      va_start(args, fmt);
      log(ELogLevel::ERROR, fmt, args);
      va_end(args);
  }
}

void Logger::raw(const char* fmt, ...) {
  va_list args;
  va_start(args, fmt);
  log(ELogLevel::NONE, fmt, args);
  va_end(args);
}

void Logger::log(ELogLevel level, const char* fmt, va_list args) {
  char buf[128];  // Adjust size as needed
  vsnprintf(buf, sizeof(buf), fmt, args);

  // Logging runs on core0; a blocking Serial write when the host is slow to drain the
  // USB TX buffer stalls the path planner and starves the motion buffer. To avoid that,
  // drop DEBUG/INFO/WARN lines when the buffer can't take the whole line (they are
  // expendable and typically high-frequency). ERROR is rare and important, so it is
  // allowed to block to guarantee delivery.
  const char* prefix = log_prefix(level);
  char line[160];
  int len = snprintf(line, sizeof(line), "%s%s\r\n", prefix, buf);
  if(len <= 0)
    return;
  if(len >= (int)sizeof(line))
    len = sizeof(line)-1;

  if(level != ELogLevel::ERROR)
    SerialPort::try_write(line, len);  // dropped if the TX buffer can't take the whole line
  else
    SerialPort::write(line, len);
}

const char* Logger::log_prefix(ELogLevel level) {
  switch (level) {
    case ELogLevel::DEBUG: return "D)";
    case ELogLevel::INFO:  return "I)";
    case ELogLevel::WARN:  return "W)";
    case ELogLevel::ERROR: return "E)";
    default:               return "";
  }
}

void error_trap(const char* message) {
  while(true) {
    sleep_ms(1000);
    if(message != nullptr)
      LOG_ERROR(message);
  }
}