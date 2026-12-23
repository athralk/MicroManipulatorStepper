#pragma once

namespace Constants {
  constexpr float PI_F = 3.1415927f;
  constexpr float TWO_PI_F = 6.2831855f;
  constexpr float RAD2DEG = 57.29577951308232f;
  constexpr float DEG2RAD = 0.017453292519943295f;
}
// Arduino compatibility (the Pico build got these from Arduino.h)
#ifndef DEG_TO_RAD
  #define DEG_TO_RAD Constants::DEG2RAD
#endif
#ifndef RAD_TO_DEG
  #define RAD_TO_DEG Constants::RAD2DEG
#endif
