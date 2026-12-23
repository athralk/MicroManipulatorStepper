#pragma once
#include "utilities/math_constants.h"

// #define DEMO_MODE

//--- MOTORS ------------------------------------------------------------------

// motor pole pair count
//  * 100 for 0.9deg stepper motors
//  * 50  for 1.8deg stepper motors
constexpr float MOTOR1_POLE_PAIRS = 50;
constexpr float MOTOR2_POLE_PAIRS = 50;
constexpr float MOTOR3_POLE_PAIRS = 50;

// max current factor in range [0..1]. Lower values reduce pwm resolution so a
// value above 0.4 is recommended.
constexpr float MOTOR_MAX_CURRENT_FACTOR = 0.6f;

//--- ENCODERS ----------------------------------------------------------------

// Encoder chip:
//   0 = MT6835 (21 bit, SPI)  - the original design
//   1 = AS5600 (12 bit, I2C)  - 4096 counts per 6 mm magnet period (~1.5 um per count)
#define ENCODER_AS5600 1

// AS5600 bus speed. 400 kHz needs 2.2k pull-ups, 1 MHz needs ~1k pull-ups and short wires.
// At 400 kHz one read of all three encoders takes ~75 us.
#define AS5600_I2C_FREQ_HZ 400000

// Largest time step the servo loop may use [s]. The AS5600 bus read makes the loop slower,
// so the limit is raised to avoid underestimating dt.
#if ENCODER_AS5600
constexpr float SERVO_MAX_DT = 0.0005f;
#else
constexpr float SERVO_MAX_DT = 0.0001f;
#endif

// Conversion factor from encoder angle (one 2pi period every two magnets) to rotor angle.
// Used when the system can not rely on calibration data being present (e.g. during homing)
constexpr float ENCODER_MAGNET_PITCH = 3.0f;    // [mm]
constexpr float ENCODER_MAGNET_RADIUS = 30.0f;  // [mm]
constexpr float ENCODER_ANGLE_TO_ROTOR_ANGLE = (ENCODER_MAGNET_PITCH*2.0f) / 
                                               (ENCODER_MAGNET_RADIUS * Constants::TWO_PI_F);
											   
// enables error checking for encoders (slow) - useful for debugging
// Note: some chips seem to return always a crc of 0 producing massiv false errors       
constexpr bool ENABLE_ENCODER_CRC = false;

//--- HOMING ------------------------------------------------------------------

constexpr float HOMING_VELOCITY   = 1.0f;        // rad per s
constexpr float HOMING_CURRENT    = 0.15f;       // range 0..1
// NOT IMPLEMENTED YET: constexpr float HOMING_FINISH_POS = 0.5f;        // in rad

//--- CALIBRATION -------------------------------------------------------------

// degrees from home position
constexpr float CALIBRATION_RANGE = 83; 

// velocity of the magnetic field during calibration (lower is more accurate)
constexpr float CALIBRATION_FIELD_VELOCITY = 20.0f; 

// size of the calibration lookup table
constexpr int ENCODER_LUT_SIZE = 256;

//--- CLOSED LOOP CONTROL -----------------------------------------------------

// position controller 
constexpr float POS_KP = 60.0f;
constexpr float POS_KI = 30000.0f;

// velocity controller
constexpr float VEL_LOWPASS_TC = 0.004f;
constexpr float VEL_KP = 0.2f;
constexpr float VEL_KI = 90.0f;

//--- PATH PLANNING -------------------------------------------------------------

// maximum deviation from the ideal path allowed at junctions between path
// segments. Higher values allow faster cornering at the cost of accuracy.
constexpr float JUNCTION_DEVIATION_LINEAR  = 0.0005f; // mm
constexpr float JUNCTION_DEVIATION_ANGULAR = 0.001f;  // rad

//--- KINEMATIC ---------------------------------------------------------------

// Kinematic Parameters are defined kinematic_modes/kinematic_model_delta3d.cpp

// NUM_JOINTS and NUM_TOOLS are defined in 'path_segment.h'. Note that changing
// the number of joints requires changing the kinematic model accordingly and
// also requires the initialization of the correct number of 'RobotJoint' objects
// in the Robtos init method.

//--- PINS (ESP32-S3-DevKitC-1) ------------------------------------------------

#define JOINT_READY_OVERRIDE

// Pin selection avoids:
//  * strapping pins          GPIO 0, 3, 45, 46
//  * native USB (host link)  GPIO 19, 20
//  * SPI flash / PSRAM       GPIO 26..32, 33..37 (octal PSRAM on N8R8 / N16R8 modules)
//  * UART0 console           GPIO 43, 44
// All signals are 3.3V logic, compatible with the TB6612 and MT6835 boards.

// Onboard addressable RGB LED (WS2812):
//   GPIO 48 on DevKitC-1 v1.0, GPIO 38 on DevKitC-1 v1.1 -> change if needed
#define PIN_RGB_LED       48

// motor 1 (MCPWM group 0)
#define PIN_M1_PWM_A_POS  4
#define PIN_M1_PWM_A_NEG  5
#define PIN_M1_PWM_B_POS  6
#define PIN_M1_PWM_B_NEG  7

// motor 2 (MCPWM group 0 / 1)
#define PIN_M2_PWM_A_POS  15
#define PIN_M2_PWM_A_NEG  16
#define PIN_M2_PWM_B_POS  17
#define PIN_M2_PWM_B_NEG  18

// motor 3 (MCPWM group 1)
#define PIN_M3_PWM_A_POS  8
#define PIN_M3_PWM_A_NEG  9
#define PIN_M3_PWM_B_POS  10
#define PIN_M3_PWM_B_NEG  11

// shared TB6612 enable (STBY) and PWMA/PWMB inputs
#define PIN_MOTOR_EN      12
#define PIN_MOTOR_PWMAB   13

// MT6835 encoders (SPI mode 3, 8 MHz, one shared bus with software chip selects)
#define ENCODER_SPI_HOST  SPI2_HOST
#define PIN_ENCODER1_CS   1
#define PIN_ENCODER2_CS   2
#define PIN_ENCODER3_CS   42
#define PIN_ENCODER_SCK   39
#define PIN_ENCODER_MISO  41
#define PIN_ENCODER_MOSI  40

// AS5600 encoders (used when ENCODER_AS5600 is 1): one shared SCL, one SDA per encoder.
// SCL must be GPIO 32..48, SDA pins must be GPIO 0..31. External pull-ups required.
#define PIN_AS5600_SCL    39
#define PIN_AS5600_SDA1   1
#define PIN_AS5600_SDA2   2
#define PIN_AS5600_SDA3   14

// tool outputs (LEDC PWM)
#define PIN_TOOL1         21
#define PIN_TOOL2         47
