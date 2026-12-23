// --------------------------------------------------------------------------------------
// Project: MicroManipulatorStepper - ESP32-S3 port
// License: MIT (see LICENSE file for full description)
//
// Thin platform layer replacing the Raspberry Pi Pico SDK primitives used by the
// shared firmware code (time, sleep, inter-core locks, critical sections).
// --------------------------------------------------------------------------------------

#pragma once

#include <stdint.h>
#include <atomic>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_timer.h"
#include "esp_rom_sys.h"

//*** TIME ******************************************************************************

// microseconds since boot (replacement for pico time_us_64)
static inline uint64_t time_us_64() {
  return (uint64_t)esp_timer_get_time();
}

// busy wait (replacement for pico busy_wait_us / short sleep_us)
static inline void busy_wait_us(uint32_t us) {
  esp_rom_delay_us(us);
}

// Short sleeps are busy waits like on the Pico, they are used inside control loops
// (e.g. open loop moves) where a 1 ms RTOS tick would be far too coarse.
static inline void sleep_us(uint32_t us) {
  esp_rom_delay_us(us);
}

// Millisecond sleeps yield to the scheduler.
static inline void sleep_ms(uint32_t ms) {
  TickType_t ticks = pdMS_TO_TICKS(ms);
  if(ticks == 0)
    esp_rom_delay_us(ms*1000u);
  else
    vTaskDelay(ticks);
}

//*** SpinLock **************************************************************************

// Busy-waiting inter-core lock that does NOT disable interrupts. This mirrors the
// semantics of the Pico 'spin_lock_unsafe_*' functions used by the original firmware.
// It must not be replaced with portENTER_CRITICAL: the joint lock is held for seconds
// during homing / calibration, which would starve interrupts on the holding core.
class SpinLock {
  public:
    inline void lock() {
      uint32_t expected = 0;
      while(!flag.compare_exchange_weak(expected, 1, std::memory_order_acquire,
                                        std::memory_order_relaxed)) {
        expected = 0;
      }
    }

    inline bool try_lock() {
      uint32_t expected = 0;
      return flag.compare_exchange_strong(expected, 1, std::memory_order_acquire,
                                          std::memory_order_relaxed);
    }

    inline void unlock() {
      flag.store(0, std::memory_order_release);
    }

  private:
    std::atomic<uint32_t> flag{0};   // 32 bit -> native S32C1I atomics on Xtensa LX7
};

//*** CRITICAL SECTION ******************************************************************

// Short critical section that blocks interrupts and task switches on the calling core
// and excludes the other core. Replacement for save_and_disable_interrupts().
extern portMUX_TYPE g_platform_critical_mux;

static inline void platform_enter_critical() {
  portENTER_CRITICAL(&g_platform_critical_mux);
}

static inline void platform_exit_critical() {
  portEXIT_CRITICAL(&g_platform_critical_mux);
}
