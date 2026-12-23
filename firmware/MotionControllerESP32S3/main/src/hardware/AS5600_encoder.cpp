//*** AS5600_encoder.cpp ****************************************************************
// License: MIT (see LICENSE file for full description)
//          All text in here must be included in any redistribution.
//**************************************************************************************

#include "AS5600_encoder.h"

#include "driver/gpio.h"
#include "soc/gpio_struct.h"
#include "esp_cpu.h"
#include "esp_attr.h"
#include "esp_clk_tree.h"
#include "utilities/logging.h"

//*** AS5600Bus ************************************************************************

bool AS5600Bus::begin(int pin_scl, const int* pins_sda, int count, uint32_t freq_hz) {
  if (count < 1 || count > MAX_DEVICES || pin_scl < 32 || pin_scl > 48) {
    LOG_ERROR("AS5600: invalid bus configuration (SCL must be GPIO 32..48)");
    return false;
  }

  device_count = count;
  AS5600Bus::pin_scl = pin_scl;
  scl_mask = 1u << (pin_scl - 32);
  sda_mask_all = 0;

  uint64_t pin_bits = 1ULL << pin_scl;
  for (int i = 0; i < count; i++) {
    if (pins_sda[i] < 0 || pins_sda[i] > 31) {
      LOG_ERROR("AS5600: SDA pins must be GPIO 0..31");
      return false;
    }
    sda_mask[i] = 1u << pins_sda[i];
    sda_mask_all |= sda_mask[i];
    pin_bits |= 1ULL << pins_sda[i];
  }

  // open drain with input enabled: writing 1 releases the line, 0 pulls it low
  gpio_config_t cfg = {};
  cfg.pin_bit_mask = pin_bits;
  cfg.mode = GPIO_MODE_INPUT_OUTPUT_OD;
  cfg.pull_up_en = GPIO_PULLUP_ENABLE;   // weak, external pull-ups are still required
  cfg.pull_down_en = GPIO_PULLDOWN_DISABLE;
  cfg.intr_type = GPIO_INTR_DISABLE;
  gpio_config(&cfg);

  GPIO.out_w1ts = sda_mask_all;
  GPIO.out1_w1ts.val = scl_mask;

  uint32_t cpu_hz = 240000000;
  esp_clk_tree_src_get_freq_hz(SOC_MOD_CLK_CPU, ESP_CLK_TREE_SRC_FREQ_PRECISION_CACHED, &cpu_hz);
  half_period_cycles = cpu_hz / (2 * freq_hz);

  bus_recover();
  return true;
}

IRAM_ATTR void AS5600Bus::delay_half() {
  uint32_t t0 = esp_cpu_get_cycle_count();
  while ((esp_cpu_get_cycle_count() - t0) < half_period_cycles) {}
}

IRAM_ATTR void AS5600Bus::scl_high()    { GPIO.out1_w1ts.val = scl_mask; }
IRAM_ATTR void AS5600Bus::scl_low()     { GPIO.out1_w1tc.val = scl_mask; }
IRAM_ATTR void AS5600Bus::sda_release() { GPIO.out_w1ts = sda_mask_all; }
IRAM_ATTR void AS5600Bus::sda_low()     { GPIO.out_w1tc = sda_mask_all; }
IRAM_ATTR uint32_t AS5600Bus::sda_read() { return GPIO.in; }

IRAM_ATTR void AS5600Bus::start() {
  sda_release(); scl_high(); delay_half();
  sda_low(); delay_half();
  scl_low(); delay_half();
}

IRAM_ATTR void AS5600Bus::stop() {
  sda_low(); delay_half();
  scl_high(); delay_half();
  sda_release(); delay_half();
}

IRAM_ATTR uint32_t AS5600Bus::write_byte(uint8_t b) {
  for (int bit = 7; bit >= 0; bit--) {
    if ((b >> bit) & 1) sda_release(); else sda_low();
    delay_half();
    scl_high(); delay_half();
    scl_low();
  }

  // ack clock: every chip pulls its own SDA low
  sda_release(); delay_half();
  scl_high(); delay_half();
  uint32_t in = sda_read();
  scl_low();

  uint32_t acked = 0;
  for (int i = 0; i < device_count; i++)
    if ((in & sda_mask[i]) == 0) acked |= 1u << i;
  return acked;
}

IRAM_ATTR void AS5600Bus::read_byte(uint8_t* out, int stride, bool ack) {
  uint8_t v[MAX_DEVICES] = {0};
  sda_release();
  for (int bit = 7; bit >= 0; bit--) {
    delay_half();
    scl_high(); delay_half();
    uint32_t in = sda_read();
    scl_low();
    for (int i = 0; i < device_count; i++)
      v[i] = (v[i] << 1) | ((in & sda_mask[i]) ? 1 : 0);
  }

  // master ack / nack
  if (ack) sda_low(); else sda_release();
  delay_half();
  scl_high(); delay_half();
  scl_low();
  sda_release();

  for (int i = 0; i < device_count; i++)
    out[i * stride] = v[i];
}

void AS5600Bus::bus_recover() {
  // clock out any half finished transfer, then a stop condition
  sda_release();
  for (int i = 0; i < 9; i++) {
    scl_low(); delay_half();
    scl_high(); delay_half();
  }
  stop();
}

void AS5600Bus::point_to(uint8_t reg) {
  start();
  write_byte(AS5600_I2C_ADDR << 1);
  write_byte(reg);
  stop();
}

IRAM_ATTR bool AS5600Bus::update_angles() {
  if (!lock.try_lock())
    return false;

  // The register pointer stays on RAW ANGLE (0x0C): the AS5600 does not auto increment
  // it for the angle registers, so a plain read returns the angle every time.
  uint8_t data[MAX_DEVICES * 2];
  start();
  uint32_t acked = write_byte((AS5600_I2C_ADDR << 1) | 1);
  read_byte(&data[0], 2, true);
  read_byte(&data[1], 2, false);
  stop();

  for (int i = 0; i < device_count; i++) {
    if ((acked >> i) & 1)
      angle[i] = (uint16_t)(((data[i*2] & 0x0F) << 8) | data[i*2 + 1]);
  }
  ack_mask = acked;
  generation.fetch_add(1, std::memory_order_release);

  lock.unlock();
  return acked == ((1u << device_count) - 1);
}

bool AS5600Bus::read_registers(uint8_t reg, uint8_t* out, int n) {
  lock.lock();

  start();
  uint32_t acked = write_byte(AS5600_I2C_ADDR << 1);
  write_byte(reg);
  start();  // repeated start
  write_byte((AS5600_I2C_ADDR << 1) | 1);
  for (int b = 0; b < n; b++)
    read_byte(&out[b], n, b < n - 1);
  stop();

  point_to(AS5600_REG_RAW_ANGLE);
  ack_mask = acked;

  lock.unlock();
  return acked == ((1u << device_count) - 1);
}

bool AS5600Bus::write_register(uint8_t reg, uint8_t value) {
  lock.lock();

  start();
  uint32_t acked = write_byte(AS5600_I2C_ADDR << 1);
  acked &= write_byte(reg);
  acked &= write_byte(value);
  stop();

  point_to(AS5600_REG_RAW_ANGLE);

  lock.unlock();
  return acked == ((1u << device_count) - 1);
}

//*** AS5600Encoder ********************************************************************

AS5600Encoder::AS5600Encoder(AS5600Bus* bus, int index) : bus(bus), index(index) {
}

bool AS5600Encoder::init(uint8_t bandwidth, uint8_t hysteresis) {
  // CONF (volatile, not burned to OTP):
  //   CONF_H 0x07: WD=0, FTH=001 (fast filter threshold 6 LSB), SF=11 (2x, fastest)
  //   CONF_L 0x08: PWMF=00, OUTS=00, HYST=00 (off, needed for smooth servo feedback), PM=00
  bool ok = bus->write_register(AS5600_REG_CONF_H, 0x07);
  ok &= bus->write_register(AS5600_REG_CONF_L, 0x00);

  if (!ok) {
    LOG_ERROR("AS5600 #%i does not answer on the bus (check SDA wire and pull-up)", index);
    return false;
  }

  last_status_time = 0;
  refresh_status();
  LOG_INFO("AS5600 #%i: magnet %s, AGC=%i, magnitude=%i",
           index,
           (status & AS5600_STATUS_NO_MAGNET) ? "NOT detected" :
           (status & AS5600_STATUS_WEAKFIELD) ? "too weak" :
           (status & AS5600_STATUS_STRONGFIELD) ? "too strong" : "ok",
           agc, magnitude);

  // seed the multi turn counter so the first reading does not count as a wrap
  bus->update_angles();
  last_raw_angle = bus->get_angle(index);
  abs_raw_angle = last_raw_angle;
  seen_generation = bus->get_generation();

  initialized = true;
  return true;
}

bool AS5600Encoder::is_connected() {
  uint8_t st[AS5600Bus::MAX_DEVICES];
  bus->read_registers(AS5600_REG_STATUS, st, 1);
  return bus->is_acked(index);
}

void AS5600Encoder::refresh_status() {
  uint64_t now = time_us_64();
  if (last_status_time != 0 && now - last_status_time < 50000)
    return;
  last_status_time = now;

  uint8_t st[AS5600Bus::MAX_DEVICES];
  uint8_t ag[AS5600Bus::MAX_DEVICES];
  uint8_t mg[AS5600Bus::MAX_DEVICES * 2];
  bus->read_registers(AS5600_REG_STATUS, st, 1);
  bool acked = bus->is_acked(index);
  bus->read_registers(AS5600_REG_AGC, ag, 1);
  bus->read_registers(AS5600_REG_MAGNITUDE, mg, 2);

  uint8_t s = st[index];
  status = 0;
  if (!acked)                status |= AS5600_STATUS_COMM_ERROR;
  if (!(s & AS5600_CHIP_MD)) status |= AS5600_STATUS_NO_MAGNET | AS5600_STATUS_WEAKFIELD;
  if (s & AS5600_CHIP_ML)    status |= AS5600_STATUS_WEAKFIELD;
  if (s & AS5600_CHIP_MH)    status |= AS5600_STATUS_STRONGFIELD;
  agc = ag[index];
  magnitude = (uint16_t)(((mg[index*2] & 0x0F) << 8) | mg[index*2 + 1]);
}

uint8_t AS5600Encoder::get_status() {
  refresh_status();
  return status;
}

void AS5600Encoder::reset_abs_angle(int32_t abs_raw_angle) {
  AS5600Encoder::abs_raw_angle = abs_raw_angle;
}

void AS5600Encoder::reset_abs_angle_period() {
  abs_raw_angle %= AS5600_CPR;
  if (abs_raw_angle < 0)
    abs_raw_angle += AS5600_CPR;
}

float AS5600Encoder::read_abs_angle() {
  return read_abs_angle_raw() * RAW_TO_ANGLE;
}

float AS5600Encoder::get_last_abs_angle() const {
  return abs_raw_angle * RAW_TO_ANGLE;
}

AS5600Encoder::AbsRawAngleType AS5600Encoder::get_last_abs_raw_angle() const {
  return abs_raw_angle;
}

IRAM_ATTR AS5600Encoder::AbsRawAngleType AS5600Encoder::read_abs_angle_raw() {
  // One bus read serves all encoders: only start a new read if this encoder has already
  // consumed the latest sample (e.g. joint 1 reuses the sample joint 0 just triggered).
  if (bus->get_generation() == seen_generation)
    bus->update_angles();

  seen_generation = bus->get_generation();
  if (!bus->is_acked(index))
    return abs_raw_angle;   // keep the last good value on a bus error

  return update_abs_raw_angle(bus->get_angle(index));
}

AS5600Encoder::AbsRawAngleType AS5600Encoder::update_abs_raw_angle(int32_t raw_angle) {
  int32_t half_max = AS5600_CPR >> 1;

  int32_t d = raw_angle - last_raw_angle;
  if (d > half_max) d -= AS5600_CPR;
  else if (d < -half_max) d += AS5600_CPR;

  abs_raw_angle += d;
  last_raw_angle = raw_angle;
  return abs_raw_angle;
}
