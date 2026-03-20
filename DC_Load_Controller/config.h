/**
 * =============================================================================
 * config.h — DC Load Controller Configuration
 * =============================================================================
 * Centralised hardware constants, protection limits, PID tuning values,
 * calibration defaults and timing parameters.
 *
 * Edit ONLY this file to adapt the firmware to different hardware revisions.
 * =============================================================================
 */

#ifndef CONFIG_H
#define CONFIG_H

// ─────────────────────────────────────────────────────────────────────────────
// Firmware identification
// ─────────────────────────────────────────────────────────────────────────────
#define FIRMWARE_VERSION   "1.0.0"
#define DEVICE_NAME        "DC LOAD CTRL"

// ─────────────────────────────────────────────────────────────────────────────
// Pin definitions
// ─────────────────────────────────────────────────────────────────────────────
// Digital outputs
#define PIN_PWM_GATE        3   // OC2B — Timer2 PWM → MOSFET gate driver

// I²C bus (Software I²C via SoftwareWire library)
// Wire library uses A4/A5; change here for hardware I²C instead.
#define PIN_I2C_SDA         4   // D4 — SDA for I²C LCD 20×4
#define PIN_I2C_SCL         5   // D5 — SCL for I²C LCD 20×4

// Analogue inputs
#define PIN_VOLTAGE_IN      A0  // Voltage measurement (via voltage divider)
#define PIN_CURRENT_SET     A1  // Current setpoint potentiometer
#define PIN_CURRENT_FB      A2  // Current feedback — Op-Amp LM358 output
#define PIN_TEMP_SENSOR     A3  // Temperature sensor (LM35 or NTC)

// ─────────────────────────────────────────────────────────────────────────────
// LCD configuration
// ─────────────────────────────────────────────────────────────────────────────
#define LCD_I2C_ADDR        0x27  // PCF8574 backpack — try 0x3F if not found
#define LCD_COLS            20
#define LCD_ROWS            4

// ─────────────────────────────────────────────────────────────────────────────
// ADC / reference
// ─────────────────────────────────────────────────────────────────────────────
#define ADC_REF_VOLTAGE     5.0f   // V   — supply voltage used as AREF
#define ADC_RESOLUTION      1023   // 10-bit ADC full-scale count

// ─────────────────────────────────────────────────────────────────────────────
// Shunt resistor & Op-Amp
// ─────────────────────────────────────────────────────────────────────────────
// R_shunt = 0.1 Ω → V_shunt = I × 0.1
// LM358 configured as unity-gain buffer (gain = 1.0).
// Increase OPAMP_GAIN if a transimpedance / difference amplifier with gain is
// used.  E.g. for gain = 10 the max measurable current decreases to 5 A.
#define SHUNT_RESISTANCE    0.1f   // Ω
#define OPAMP_GAIN          1.0f   // dimensionless

// Derived: full-scale voltage on A2 = ADC_REF_VOLTAGE → max current (A)
// MAX_ADC_CURRENT = ADC_REF_VOLTAGE / (SHUNT_RESISTANCE * OPAMP_GAIN)
// With defaults: 5 / (0.1 × 1) = 50 A — matches hardware spec.

// ─────────────────────────────────────────────────────────────────────────────
// Voltage divider on A0
// ─────────────────────────────────────────────────────────────────────────────
// Use a resistor divider:  Vin ─ R1 ─┬─ R2 ─ GND
//                                     └─ A0
// VOLTAGE_DIV_RATIO = (R1 + R2) / R2
// Example: R1 = 100 kΩ, R2 = 10 kΩ → ratio = 11, range ≈ 0 – 55 V
#define VOLTAGE_DIV_RATIO   11.0f

// ─────────────────────────────────────────────────────────────────────────────
// Temperature sensor — define exactly ONE of the two macros below
// ─────────────────────────────────────────────────────────────────────────────
#define TEMP_SENSOR_LM35          // LM35: 10 mV/°C, 0 V at 0 °C
// #define TEMP_SENSOR_NTC        // NTC thermistor (Steinhart-Hart)

// NTC parameters (ignored when TEMP_SENSOR_LM35 is active)
#define NTC_NOMINAL_RESISTANCE  10000  // Ω at 25 °C
#define NTC_NOMINAL_TEMP           25  // °C
#define NTC_BETA_COEFFICIENT     3950  // K
#define NTC_SERIES_RESISTANCE   10000  // Ω series pull-up resistor

// ─────────────────────────────────────────────────────────────────────────────
// Protection limits
// ─────────────────────────────────────────────────────────────────────────────
#define MAX_CURRENT_A       50.0f   // A   — absolute hardware limit
#define MAX_TEMP_C          80.0f   // °C  — overtemperature shutdown
#define OVERTEMP_HYST_C      5.0f   // °C  — hysteresis before re-enabling
#define OVERCURRENT_MARGIN   1.05f  // ×   — allow 5 % above setpoint before OC fault

// ─────────────────────────────────────────────────────────────────────────────
// PI(D) controller — constant-current loop
// ─────────────────────────────────────────────────────────────────────────────
// Runs every CONTROL_LOOP_MS milliseconds.
// Output is PWM duty cycle [0 – 255] applied to OCR2B (Pin D3).
#define PID_KP               3.0f    // Proportional gain (tune for your circuit)
#define PID_KI               0.8f    // Integral gain
#define PID_KD               0.05f   // Derivative gain (set 0 to use PI only)
#define PID_INTEGRAL_LIMIT  50.0f    // Anti-windup clamp (same units as error in A)
#define PID_OUTPUT_MIN       0       // PWM minimum (MOSFET fully off)
#define PID_OUTPUT_MAX     255       // PWM maximum (MOSFET fully on)

// Soft-start ramp: maximum PWM increment per control cycle (counts / cycle)
// Limits inrush current when load is first enabled.
#define SOFTSTART_MAX_STEP   2

// ─────────────────────────────────────────────────────────────────────────────
// Timing  (milliseconds)
// ─────────────────────────────────────────────────────────────────────────────
#define CONTROL_LOOP_MS      10     // PI(D) update rate  (100 Hz)
#define DISPLAY_UPDATE_MS   200     // LCD refresh rate   (5 Hz)
#define SERIAL_LOG_MS       500     // Serial data log rate
#define ADC_SAMPLES          8      // Oversampling count — averaged per reading
#define CAL_ENTRY_HOLD_MS  3000     // Hold pot at minimum this long → cal mode

// ─────────────────────────────────────────────────────────────────────────────
// EEPROM calibration storage
// ─────────────────────────────────────────────────────────────────────────────
#define EEPROM_MAGIC        0xDC    // Marker byte to detect valid data
#define EEPROM_ADDR_MAGIC      0    // byte
#define EEPROM_ADDR_CUR_SCALE  1    // float (4 bytes) — current scale factor
#define EEPROM_ADDR_VOL_SCALE  5    // float (4 bytes) — voltage scale factor
#define EEPROM_ADDR_TMP_OFFS   9    // float (4 bytes) — temperature offset (°C)

// Default calibration values (used when EEPROM contains no valid data)
#define CAL_DEFAULT_CUR_SCALE  1.0f
#define CAL_DEFAULT_VOL_SCALE  1.0f
#define CAL_DEFAULT_TMP_OFFS   0.0f

// ─────────────────────────────────────────────────────────────────────────────
// Serial debug
// ─────────────────────────────────────────────────────────────────────────────
#define SERIAL_BAUD        115200
#define DEBUG_ENABLED       true   // Set false to suppress all Serial output

#endif  // CONFIG_H
