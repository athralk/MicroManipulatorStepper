//*** AS5600_encoder.h ******************************************************************
//
// Driver for up to three AS5600 12-bit magnetic encoders on the ESP32-S3.
//
// All AS5600 chips have the same fixed I2C address (0x36). Instead of a multiplexer, the
// chips share one SCL line and each has its own SDA line. The bus is bit-banged and
// every bit is clocked to all chips at once, so a single transaction reads the angle of
// all three encoders simultaneously (same sample instant, one bus time for all three).
//
// Wiring per encoder module: VCC 3.3V (set the module to 3.3V mode: VDD5V tied to 3V3),
// GND, SCL -> PIN_AS5600_SCL (shared), SDA -> PIN_AS5600_SDAx, DIR -> GND.
// Use external pull-ups on SCL and every SDA line (2.2 kOhm for 400 kHz, 1 kOhm for 1 MHz).
//
// License: MIT (see LICENSE file for full description)
//          All text in here must be included in any redistribution.
//**************************************************************************************

#pragma once

#include <stdint.h>
#include <atomic>
#include "platform/platform.h"

#define AS5600_CPR 4096

#define AS5600_I2C_ADDR      0x36
#define AS5600_REG_CONF_H    0x07
#define AS5600_REG_CONF_L    0x08
#define AS5600_REG_RAW_ANGLE 0x0C
#define AS5600_REG_STATUS    0x0B
#define AS5600_REG_AGC       0x1A
#define AS5600_REG_MAGNITUDE 0x1B

// status register bits of the chip
#define AS5600_CHIP_MH 0x08   // magnet too strong
#define AS5600_CHIP_ML 0x10   // magnet too weak
#define AS5600_CHIP_MD 0x20   // magnet detected

// status bits returned by AS5600Encoder::get_status() (same meaning as the MT6835 ones)
#define AS5600_STATUS_STRONGFIELD 0x01
#define AS5600_STATUS_WEAKFIELD   0x02
#define AS5600_STATUS_NO_MAGNET   0x04
#define AS5600_STATUS_COMM_ERROR  0x08

//*** CLASS ****************************************************************************

class AS5600Bus {
  public:
    static constexpr int MAX_DEVICES = 3;

    // pin_sda: one SDA pin per encoder. All SDA pins must be GPIO 0..31.
    bool begin(int pin_scl, const int* pin_sda, int device_count, uint32_t freq_hz);

    // Reads the raw angle of all encoders in one transaction. Non-blocking: returns false
    // if another core is using the bus right now (cached values stay valid).
    bool update_angles();

    // Register access (used at init and for diagnostics, not in the servo loop).
    // 'out' receives n bytes per device: out[device*n + byte].
    bool read_registers(uint8_t reg, uint8_t* out, int n);
    bool write_register(uint8_t reg, uint8_t value);   // same value written to all chips

    uint16_t get_angle(int i) const { return angle[i]; }
    bool is_acked(int i) const { return (ack_mask >> i) & 1; }
    uint32_t get_generation() const { return generation.load(std::memory_order_acquire); }
    int get_device_count() const { return device_count; }

  private:
    int device_count = 0;
    int pin_scl = -1;
    uint32_t scl_mask = 0;            // bit in the GPIO 32..48 bank
    uint32_t sda_mask_all = 0;        // bits in the GPIO 0..31 bank
    uint32_t sda_mask[MAX_DEVICES] = {0};
    uint32_t half_period_cycles = 300;

    volatile uint16_t angle[MAX_DEVICES] = {0};
    volatile uint32_t ack_mask = 0;
    std::atomic<uint32_t> generation{0};
    SpinLock lock;

    void delay_half();
    void scl_high();
    void scl_low();
    void sda_release();
    void sda_low();
    uint32_t sda_read();

    void start();
    void stop();
    uint32_t write_byte(uint8_t b);           // returns mask of devices that acked
    void read_byte(uint8_t* out, int stride, bool ack);
    void point_to(uint8_t reg);               // sets the chips' register pointer
    void bus_recover();
};

class AS5600Encoder {
  public:
    typedef int32_t AbsRawAngleType;

    static constexpr float RAW_TO_ANGLE = (2.0f*3.14159265358979323846f)/float(AS5600_CPR);

    AS5600Encoder(AS5600Bus* bus, int index);
    virtual ~AS5600Encoder() {}

    // bandwidth / hysteresis are accepted for interface compatibility and ignored
    bool init(uint8_t bandwidth=0, uint8_t hysteresis=0);
    bool is_connected();
    bool is_initialized() { return initialized; }

    void reset_abs_angle(int32_t abs_raw_angle=0);
    void reset_abs_angle_period();
    float read_abs_angle();
    float get_last_abs_angle() const;
    AbsRawAngleType read_abs_angle_raw();
    AbsRawAngleType get_last_abs_raw_angle() const;
    int32_t get_rawcounts_per_rev() { return AS5600_CPR; }

    uint8_t get_status();           // refreshed from the chip at most every 50 ms
    uint8_t get_agc() const { return agc; }
    uint16_t get_magnitude() const { return magnitude; }

    // the AS5600 has no CRC, these exist for interface compatibility
    void set_crc_enabled(bool enable) {}
    bool is_crc_enabled() { return false; }
    uint32_t get_crc_error_count(bool reset=false) { return 0; }

  private:
    AS5600Bus* bus;
    int index;
    bool initialized = false;
    uint32_t seen_generation = 0xFFFFFFFF;
    uint64_t last_status_time = 0;
    uint8_t status = 0;
    uint8_t agc = 0;
    uint16_t magnitude = 0;

    int32_t last_raw_angle = 0;
    AbsRawAngleType abs_raw_angle = 0;

    void refresh_status();
    AbsRawAngleType update_abs_raw_angle(int32_t raw_angle);
};
