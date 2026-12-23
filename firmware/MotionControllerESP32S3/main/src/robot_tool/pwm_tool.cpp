#include "pwm_tool.h"
#include "utilities/logging.h"

#include "driver/ledc.h"

namespace {
  constexpr ledc_mode_t LEDC_MODE = LEDC_LOW_SPEED_MODE;
  constexpr ledc_timer_t LEDC_TIMER = LEDC_TIMER_0;
  constexpr int MAX_CHANNELS = 8;

  int s_next_channel = 0;
  bool s_timer_configured = false;
}

//--- PwmTool -------------------------------------------------------------------------------------

void PwmTool::init(int output_pin, int frequency, int resolution_bits) {
  this->output_pin = output_pin;
  max_pwm = (1u << resolution_bits) - 1;

  if(s_next_channel >= MAX_CHANNELS) {
    LOG_ERROR("PwmTool::init: No free LEDC channel available");
    return;
  }

  if(!s_timer_configured) {
    ledc_timer_config_t timer_cfg = {};
    timer_cfg.speed_mode = LEDC_MODE;
    timer_cfg.duty_resolution = (ledc_timer_bit_t)resolution_bits;
    timer_cfg.timer_num = LEDC_TIMER;
    timer_cfg.freq_hz = frequency;
    timer_cfg.clk_cfg = LEDC_AUTO_CLK;
    if(ledc_timer_config(&timer_cfg) != ESP_OK) {
      LOG_ERROR("PwmTool::init: LEDC timer config failed");
      return;
    }
    s_timer_configured = true;
  }

  ledc_channel_config_t ch_cfg = {};
  ch_cfg.gpio_num = output_pin;
  ch_cfg.speed_mode = LEDC_MODE;
  ch_cfg.channel = (ledc_channel_t)s_next_channel;
  ch_cfg.timer_sel = LEDC_TIMER;
  ch_cfg.duty = 0;
  ch_cfg.hpoint = 0;
  if(ledc_channel_config(&ch_cfg) != ESP_OK) {
    LOG_ERROR("PwmTool::init: LEDC channel config failed");
    return;
  }

  channel = s_next_channel++;
  set_value(0.0f);
}

void PwmTool::set_value(float v) {
  if(channel < 0)
    return;

  if (v < 0.0f) v = 0.0f;
  if (v > 1.0f) v = 1.0f;

  // Scale 0.0-1.0 to 0-max_pwm, full scale gives a continuous high output
  uint32_t duty = (uint32_t)(v * max_pwm);
  if(duty >= max_pwm)
    duty = max_pwm + 1;

  ledc_set_duty(LEDC_MODE, (ledc_channel_t)channel, duty);
  ledc_update_duty(LEDC_MODE, (ledc_channel_t)channel);
}
