# Motion Controller firmware – ESP32-S3 port

Port of `firmware/MotionControllerRP` (Raspberry Pi Pico / RP2350) to the
**ESP32-S3-DevKitC-1**, built with **ESP-IDF 6.1** (no Arduino layer).
Kinematics, path planning, servo control, calibration and the G-code protocol are the
same code as the Pico firmware; only the hardware layer was replaced.

## Build and flash

```powershell
idf.py build
idf.py -p COMx flash
```

The target (`esp32s3`) is set in `CMakeLists.txt` / `sdkconfig.defaults`. The
`littlefs` and `led_strip` components come from the ESP component registry (see
`main/idf_component.yml`).

## Which USB port

The DevKitC-1 has two USB-C ports:

| Port   | Used for |
|--------|----------|
| **USB** (native, GPIO19/20) | G-code protocol / Python API (USB-Serial-JTAG). Flashing works here as well. |
| **UART** (USB-UART bridge)  | ESP-IDF system log / crash dumps only (`idf.py monitor`). |

Connect the Python API (`software/PythonAPI`) to the COM port of the **USB** connector.
The baud rate setting is ignored (it is a native USB port).

## Pin map

| Function | GPIO |
|---|---|
| Motor 1 A+ / A- / B+ / B- | 4 / 5 / 6 / 7 |
| Motor 2 A+ / A- / B+ / B- | 15 / 16 / 17 / 18 |
| Motor 3 A+ / A- / B+ / B- | 8 / 9 / 10 / 11 |
| TB6612 enable (STBY) | 12 |
| TB6612 PWMA/PWMB | 13 |
| MT6835 encoder SCK / MOSI / MISO | 39 / 40 / 41 |
| MT6835 encoder CS 1 / 2 / 3 | 1 / 2 / 42 |
| AS5600 encoder SCL (shared) | 39 |
| AS5600 encoder SDA 1 / 2 / 3 | 1 / 2 / 14 |
| Tool 1 / Tool 2 | 21 / 47 |
| Onboard RGB LED | 48 (DevKitC-1 v1.0) – **use 38 for v1.1**, see `hw_config.h` |

Avoided pins: strapping (0, 3, 45, 46), native USB (19, 20), flash/PSRAM (26–37),
UART0 console (43, 44). The map works with all module variants (N8, N8R2, N8R8, N16R8).
Change the pins in `main/src/hw_config.h`.

When wiring the DevKitC to the existing control board: keep the encoder SPI wires short,
route them away from the motor PWM wires and use a solid common ground.

## Encoder choice: MT6835 or AS5600

`ENCODER_AS5600` in `main/src/hw_config.h` selects the encoder (currently **1 = AS5600**).

- **MT6835 (0):** the original 21-bit SPI encoder.
- **AS5600 (1):** 12-bit, 4096 counts per 6 mm magnet period, so about 1.5 µm per count along the arc.
  - All AS5600 chips share the fixed I2C address 0x36. The driver (`hardware/AS5600_encoder.*`) bit-bangs one shared SCL with a separate SDA per chip, so a single 400 kHz transaction reads all three at the same instant. That takes about 75 µs and needs no multiplexer.
  - Fit 2.2 kΩ pull-ups on SCL and every SDA. Run the modules at 3.3 V and tie DIR to GND.
  - The servo `dt` limit is raised to 0.5 ms (`SERVO_MAX_DT`), because the I2C read slows the loop.
  - The PID gains were tuned for the MT6835 and will probably need retuning with `M55`.
  - The AS5600 senses the field normal to its surface. Facing the rim like the stock MT6835 mount, its reading flips by half a turn and it does not work. Lay the chip flat beside the rim, level with the middle of the magnets. The field simulator suggests 3 stacked Ø3×1.5 mm magnets and a 0.8 mm gap.
- **Not tested on hardware yet.**

## What changed compared to the Pico firmware

| Pico | ESP32-S3 |
|---|---|
| core 1 servo loop (`multicore_launch_core1`) | FreeRTOS task pinned to core 1, highest priority, never yields |
| core 0 `loop()` | `app_main` task on core 0 at idle priority (everything else preempts it) |
| 2 kHz `add_repeating_timer_us` ISR | `esp_timer` (task dispatch) on core 0 – Xtensa ISRs must not use the FPU |
| `spin_lock_unsafe_*` | `SpinLock` (atomic, does not disable interrupts) in `platform/platform.h` |
| `save_and_disable_interrupts` | `portENTER_CRITICAL` |
| SPI0 + `spi_write_read_blocking` | `spi_master` on SPI2, polling transfers, bus acquired once, no DMA |
| RP PWM slices (20 kHz, 12 bit) | MCPWM, 2 groups × 3 operators = 12 outputs, 160 MHz counter → 8000 steps per period |
| PIO PWM for tools | LEDC (2 kHz, 12 bit) |
| arduino-pico `LittleFS` | `joltwallet/littlefs` on the `littlefs` partition (1 MB), stdio API |
| Arduino `Serial` (TinyUSB CDC) | USB-Serial-JTAG driver |
| NeoPixel / GPIO LED | `led_strip` (RMT) |
| 250 MHz overclock | 240 MHz (ESP32-S3 maximum) |

## Bring-up checklist

1. Flash, connect to the **USB** port, check the startup log and `M58` (version).
2. `M57` prints encoder angles/status of all joints, the **servo loop frequency** and the
   motion controller frequency. The servo loop should be ≥ 10 kHz – the controller
   clamps `dt` to 100 µs and the PID gains were tuned for the Pico loop rate.
3. Calibration data from the Pico does not carry over – run `M56 J<n> S` for every joint.
4. Test a single axis before running all three.
5. For debugging wiring noise, enable `ENABLE_ENCODER_CRC` in `hw_config.h` and watch
   `crc_errors` in `M57`.

## Known limitations / not verified yet

* Built only – **not yet tested on hardware**.
* The USB device shows up as "USB JTAG/serial debug unit", not "Micro-Manipulator"
  (a custom USB product string would need TinyUSB CDC instead of USB-Serial-JTAG).
* On power-up the ESP32-S3 ROM prints a short boot banner on the USB port before the
  firmware starts.
