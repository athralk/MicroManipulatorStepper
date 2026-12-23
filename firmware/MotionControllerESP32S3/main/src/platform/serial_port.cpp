#include "serial_port.h"

#include <string.h>
#include <algorithm>

#include "driver/usb_serial_jtag.h"
#include "freertos/FreeRTOS.h"

namespace {
  // ring buffer sizes of the USB-Serial-JTAG driver
  constexpr uint32_t TX_BUFFER_SIZE = 4096;
  constexpr uint32_t RX_BUFFER_SIZE = 2048;

  // the driver accepts a write only if it fits completely into the ring buffer,
  // so larger blocks are split into chunks
  constexpr size_t TX_CHUNK_SIZE = 512;

  // if the host stops reading, give up on blocking writes after this time
  constexpr TickType_t BLOCKING_WRITE_TIMEOUT = pdMS_TO_TICKS(500);
}

namespace SerialPort {

void begin() {
  if(usb_serial_jtag_is_driver_installed())
    return;

  usb_serial_jtag_driver_config_t cfg = USB_SERIAL_JTAG_DRIVER_CONFIG_DEFAULT();
  cfg.tx_buffer_size = TX_BUFFER_SIZE;
  cfg.rx_buffer_size = RX_BUFFER_SIZE;
  usb_serial_jtag_driver_install(&cfg);
}

bool connected() {
  return usb_serial_jtag_is_connected();
}

int read(char* buf, size_t max_len) {
  if(max_len == 0)
    return 0;
  int n = usb_serial_jtag_read_bytes(buf, max_len, 0);
  return n < 0 ? 0 : n;
}

void write(const char* data, size_t len) {
  while(len > 0) {
    if(!connected())
      return;  // nobody listening, do not block forever

    size_t chunk = std::min(len, TX_CHUNK_SIZE);
    int written = usb_serial_jtag_write_bytes(data, chunk, BLOCKING_WRITE_TIMEOUT);
    if(written <= 0)
      return;  // host is not reading, drop the rest

    data += written;
    len -= written;
  }
}

void write(const char* str) {
  write(str, strlen(str));
}

bool try_write(const char* data, size_t len) {
  if(len == 0)
    return true;
  if(len > TX_CHUNK_SIZE || !connected())
    return false;
  return usb_serial_jtag_write_bytes(data, len, 0) == (int)len;
}

}  // namespace SerialPort
