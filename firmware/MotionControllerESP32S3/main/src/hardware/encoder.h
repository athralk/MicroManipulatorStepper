//*** encoder.h ************************************************************************
// Selects the encoder driver used by the whole firmware (see ENCODER_AS5600 in hw_config.h).
// License: MIT (see LICENSE file for full description)
//**************************************************************************************

#pragma once

#include "hw_config.h"

#if ENCODER_AS5600
  #include "hardware/AS5600_encoder.h"
  typedef AS5600Encoder EncoderType;
  #define ENCODER_STATUS_WEAKFIELD AS5600_STATUS_WEAKFIELD
#else
  #include "hardware/MT6835_encoder.h"
  typedef MT6835Encoder EncoderType;
  #define ENCODER_STATUS_WEAKFIELD MT6835_STATUS_WEAKFIELD
#endif
