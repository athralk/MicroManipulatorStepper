// --------------------------------------------------------------------------------------
// Project: MicroManipulatorStepper - ESP32-S3 port
// License: MIT (see LICENSE file for full description)
//          All text in here must be included in any redistribution.
// Author:  M. S. (diffraction limited)
// --------------------------------------------------------------------------------------
//
// Task layout (mirrors the dual core layout of the RP2040/RP2350 firmware):
//
//  core 0  app_main task, idle priority  : command parser + path planner (busy loop)
//  core 0  esp_timer task, 2 kHz         : motion controller (Robot::update_motion_controller_isr)
//  core 1  servo task, highest priority  : servo loops of all joints (busy loop, never yields)
//
// The core 0 main loop runs at idle priority so that every other core 0 task (USB driver,
// esp_timer, idle/watchdog) preempts it, exactly like interrupts preempt the Pico main loop.
// --------------------------------------------------------------------------------------

#include <algorithm>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_clk_tree.h"
#include "esp_attr.h"
#include "led_strip.h"

#include "robot.h"
#include "utilities/logging.h"
#include "version.h"
#include "hw_config.h"
#include "platform/platform.h"
#include "platform/filesystem.h"
#include "platform/serial_port.h"

#include "demo_gcode_generator.h"

//*** GLOBALS ***************************************************************************

static Robot robot(0.01f);
static led_strip_handle_t s_led_strip = nullptr;

//*** FUNCTIONS *************************************************************************

static void led_init() {
  led_strip_config_t strip_cfg = {};
  strip_cfg.strip_gpio_num = PIN_RGB_LED;
  strip_cfg.max_leds = 1;
  strip_cfg.led_model = LED_MODEL_WS2812;
  strip_cfg.color_component_format = LED_STRIP_COLOR_COMPONENT_FMT_GRB;

  led_strip_rmt_config_t rmt_cfg = {};
  rmt_cfg.clk_src = RMT_CLK_SRC_DEFAULT;
  rmt_cfg.resolution_hz = 10 * 1000 * 1000;

  if(led_strip_new_rmt_device(&strip_cfg, &rmt_cfg, &s_led_strip) != ESP_OK)
    s_led_strip = nullptr;
}

void set_led_color(uint8_t r, uint8_t g, uint8_t b) {
  if(s_led_strip == nullptr)
    return;
  led_strip_set_pixel(s_led_strip, 0, r, g, b);
  led_strip_refresh(s_led_strip);
}

void led_blink(uint8_t r, uint8_t g, uint8_t b, int count, int period_time_ms) {
  for(int i=0; i<count; i++) {
    set_led_color(r, g, b);
    sleep_ms(period_time_ms/2);
    set_led_color(0, 0, 0);
    sleep_ms(period_time_ms/2);
  }
}

static void main_core0() {
  #ifdef DEMO_MODE
    auto* demo_gcode_generator = new DemoGcodeGenerator(&robot);
    demo_gcode_generator->run();  // blocks forever
  #endif

  while(true) {
    // update motion controller
    robot.update_command_parser();
    robot.update_path_planner();
  }
}

static void servo_task_core1(void*) {
  LOG_INFO("Starting servo control loops on core 1...");

  uint64_t last_time = time_us_64();
  while(true) {
    // get time and delta time
    uint64_t time_us = time_us_64();
    float dt = float(time_us - last_time)*1e-6f;
    last_time = time_us;

    // limit time delta
    dt = std::min(dt, SERVO_MAX_DT);

    // update servo loops
    robot.update_servo_controllers(dt);
  }
}

extern "C" void app_main(void) {
  led_init();
  led_blink(0, 0, 30, 3, 100);

  Logger::instance().begin(921600, false);
  #ifndef DEMO_MODE
  // wait until a USB host is attached (like 'while(!Serial)' on the Pico)
  while(!SerialPort::connected())
    sleep_ms(10);
  #endif

  set_led_color(50, 10, 0);

  sleep_ms(100);  // Allow time for serial monitor to connect

  uint32_t cpu_hz = 0;
  esp_clk_tree_src_get_freq_hz(SOC_MOD_CLK_CPU, ESP_CLK_TREE_SRC_FREQ_PRECISION_CACHED, &cpu_hz);
  LOG_INFO("Open Micro Stage Firmware: %s (ESP32-S3)", FIRMWARE_VERSION);
  LOG_INFO("System clock: %i Mhz", int32_t(cpu_hz/1000/1000));

  if (!FileSystem::begin()) {
    LOG_ERROR("Mounting filesystem failed");
  } else {
    size_t used = 0, total = 0;
    FileSystem::info(used, total);
    LOG_INFO("Mounting filesystem successfully [%i/%i bytes used]", (int)used, (int)total);
  }

  LOG_INFO("Initializing device...");
  robot.init();

  // servo loops own core 1
  xTaskCreatePinnedToCore(servo_task_core1, "servo", 8192, nullptr,
                          configMAX_PRIORITIES - 1, nullptr, 1);
  sleep_ms(100);

  set_led_color(0, 20, 0);
  LOG_INFO("Initialization finished");
  LOG_INFO(" ");

  // run the main loop at idle priority on core 0 (app_main is pinned to core 0)
  vTaskPrioritySet(nullptr, tskIDLE_PRIORITY);
  main_core0();
}
