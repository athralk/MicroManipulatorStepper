// --------------------------------------------------------------------------------------
// Project: MicroManipulatorStepper
// License: MIT (see LICENSE file for full description)
//          All text in here must be included in any redistribution.
// Author:  M. S. (diffraction limited)
// --------------------------------------------------------------------------------------

#pragma once

#include <stdint.h>
#include "robot_tool_interface.h"

//*** CLASS *****************************************************************************

//--- PwmTool ---------------------------------------------------------------------------

// ESP32-S3 port: uses the LEDC peripheral (the Pico version used a PIO state machine).
// All PwmTool instances share one LEDC timer, so they must use the same frequency and
// resolution.
class PwmTool : public IRobotTool {
  public:
    ~PwmTool() {};

    void init(int output_pin, int frequency, int resolution_bits);
    void set_value(float v) override;

  private:
    int channel = -1;
    int output_pin = 0;

    uint32_t max_pwm = 0;
};
