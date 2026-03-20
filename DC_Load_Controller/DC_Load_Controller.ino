/**
 * =============================================================================
 * DC_Load_Controller.ino
 * =============================================================================
 * Production-grade constant-current DC electronic load controller.
 *
 * Hardware summary
 * ────────────────
 *  • Arduino Nano (ATmega328P, 16 MHz, 5 V)
 *  • 6× MOSFET IRF540 in parallel — gate driven by D3 (PWM ~62.5 kHz)
 *  • Shunt resistor 0.1 Ω / 5 W for current sensing
 *  • Op-Amp LM358 (single supply) — buffers shunt voltage → A2
 *  • LCD I²C 20×4 (PCF8574 backpack) — Software I²C on D4 (SDA) / D5 (SCL)
 *  • Temperature sensor LM35 or NTC on A3
 *  • Voltage measurement on A0 via resistor divider (R1=100 kΩ, R2=10 kΩ)
 *  • Current setpoint potentiometer on A1
 *
 * Features
 * ────────
 *  • Constant-current closed-loop control via PI(D) controller (100 Hz)
 *  • Soft-start ramp to limit MOSFET inrush
 *  • Over-current & over-temperature protection with hysteresis recovery
 *  • Real-time LCD display: I, V, P, T, setpoint, status, PWM%
 *  • Calibration mode — entered via serial command 'C' or by holding the
 *    setpoint pot at minimum for CAL_ENTRY_HOLD_MS (3 s by default)
 *  • EEPROM persistence for calibration coefficients
 *  • Serial debug output (115200 baud)
 *
 * Required libraries (install via Arduino IDE Library Manager)
 * ────────────────────────────────────────────────────────────
 *  1. LiquidCrystal_I2C  — by Frank de Brabander (v1.1.2+)
 *  2. SoftwareWire        — by Stevie Eppe / Testato  (for D4/D5 I²C)
 *
 * Wiring quick-reference
 * ──────────────────────
 *  D3  ── 10 Ω gate resistor ── MOSFET gates (all 6 in parallel)
 *  D4  ── SDA of I²C LCD backpack
 *  D5  ── SCL of I²C LCD backpack
 *  A0  ── mid-point of voltage divider (R1=100k upper, R2=10k to GND)
 *  A1  ── wiper of 10 kΩ setpoint potentiometer (ends to 5V / GND)
 *  A2  ── Op-Amp output (LM358 amplifying shunt voltage)
 *  A3  ── LM35 Vout  OR  NTC divider mid-point
 *  GND ── Arduino GND, MOSFET source-side, shunt low side, LCD GND
 *  5V  ── LCD VCC, LM358 VCC, LM35 VCC, pot ends
 *
 * =============================================================================
 *  Version history
 *  1.0.0 — 2026-03-20   Initial release
 * =============================================================================
 */

#include <Arduino.h>
#include <EEPROM.h>
#include <math.h>          // log() for NTC Steinhart-Hart
#include <SoftwareWire.h>  // Software I²C — must be installed first
#include <LiquidCrystal_I2C.h>

#include "config.h"

// ─────────────────────────────────────────────────────────────────────────────
// Software I²C bus and LCD object
// ─────────────────────────────────────────────────────────────────────────────
SoftwareWire softWire(PIN_I2C_SDA, PIN_I2C_SCL);  // SDA=D4, SCL=D5
LiquidCrystal_I2C lcd(LCD_I2C_ADDR, LCD_COLS, LCD_ROWS);

// ─────────────────────────────────────────────────────────────────────────────
// State machine
// ─────────────────────────────────────────────────────────────────────────────
enum class LoadState : uint8_t {
    IDLE,         // Waiting — PWM = 0
    ACTIVE,       // Normal constant-current operation
    FAULT_OC,     // Over-current fault — latched off
    FAULT_OT,     // Over-temperature fault — latched off
    CALIBRATION   // Interactive calibration mode
};

// ─────────────────────────────────────────────────────────────────────────────
// Calibration coefficients (loaded from / saved to EEPROM)
// ─────────────────────────────────────────────────────────────────────────────
struct CalData {
    float currentScale;   // multiplied with raw ADC-derived current
    float voltageScale;   // multiplied with raw ADC-derived voltage
    float tempOffset;     // added to raw temperature reading (°C)
};

// ─────────────────────────────────────────────────────────────────────────────
// Global state variables
// ─────────────────────────────────────────────────────────────────────────────
static LoadState  g_state          = LoadState::IDLE;
static CalData    g_cal;

static float      g_currentSetA    = 0.0f;   // A — desired load current
static float      g_currentMeasA   = 0.0f;   // A — measured load current
static float      g_voltageV       = 0.0f;   // V — measured input voltage
static float      g_powerW         = 0.0f;   // W — calculated power
static float      g_tempC          = 0.0f;   // °C — heatsink temperature

static uint8_t    g_pwmDuty        = 0;       // 0–255 — current PWM output
static bool       g_otRecovery     = false;   // true while waiting for OT hysteresis

// PI(D) controller state
static float      g_pidIntegral    = 0.0f;
static float      g_pidPrevError   = 0.0f;

// Timing
static uint32_t   g_lastControlMs  = 0;
static uint32_t   g_lastDisplayMs  = 0;
static uint32_t   g_lastSerialMs   = 0;
static uint32_t   g_calHoldStartMs = 0;
static bool       g_calHoldActive  = false;

// ─────────────────────────────────────────────────────────────────────────────
// Custom LCD characters
// ─────────────────────────────────────────────────────────────────────────────
// Degree symbol (°) — CGRAM slot 0
static const uint8_t CHAR_DEGREE[8] PROGMEM = {
    0b00110,
    0b01001,
    0b01001,
    0b00110,
    0b00000,
    0b00000,
    0b00000,
    0b00000
};

// ─────────────────────────────────────────────────────────────────────────────
// Forward declarations
// ─────────────────────────────────────────────────────────────────────────────
static void     timerInit();
static void     setPwm(uint8_t duty);
static uint16_t adcReadAvg(uint8_t pin);
static float    readCurrentA();
static float    readVoltageV();
static float    readTemperatureC();
static float    readSetpointA();
static void     pidReset();
static uint8_t  pidUpdate(float setpoint, float measured, float dtSec);
static void     protectionCheck();
static void     updateDisplay();
static void     displayStatusRow(const char* status, uint8_t pwmPct);
static void     printPaddedFloat(float val, uint8_t totalWidth, uint8_t decimals);
static void     calibrationMode();
static void     loadCalibration();
static void     saveCalibration();
static void     serialLog();
static void     debugPrint(const char* msg);
static void     debugPrintln(const char* msg);

// ─────────────────────────────────────────────────────────────────────────────
//  setup()
// ─────────────────────────────────────────────────────────────────────────────
void setup() {
    // ── Serial ──────────────────────────────────────────────────────────────
    if (DEBUG_ENABLED) {
        Serial.begin(SERIAL_BAUD);
        Serial.println(F("=== DC Load Controller " FIRMWARE_VERSION " ==="));
        Serial.println(F("Type 'C' to enter calibration mode"));
        Serial.println(F("Type 'R' to reset faults"));
    }

    // ── Pin modes ───────────────────────────────────────────────────────────
    pinMode(PIN_PWM_GATE, OUTPUT);
    digitalWrite(PIN_PWM_GATE, LOW);  // MOSFETs off at startup

    // ── Timer2 — high-frequency PWM on D3 (OC2B) ────────────────────────────
    // Fast PWM, non-inverting, prescaler = 1 → f_PWM = 16 MHz / 256 ≈ 62.5 kHz
    timerInit();

    // ── LCD ─────────────────────────────────────────────────────────────────
    // Initialise SoftwareWire bus first
    softWire.begin();

    // Pass the SoftwareWire instance to LiquidCrystal_I2C.
    // LiquidCrystal_I2C v1.1.2 accepts an optional TwoWire* parameter;
    // if your version does not, use the standard Wire (A4/A5) instead.
    lcd.begin(LCD_COLS, LCD_ROWS, LCD_5x8DOTS, softWire);
    lcd.backlight();

    // Upload custom characters to CGRAM
    uint8_t degBuf[8];
    for (uint8_t i = 0; i < 8; i++) degBuf[i] = pgm_read_byte(&CHAR_DEGREE[i]);
    lcd.createChar(0, degBuf);

    // Splash screen
    lcd.clear();
    lcd.setCursor(3, 1);
    lcd.print(F(DEVICE_NAME));
    lcd.setCursor(5, 2);
    lcd.print(F("v" FIRMWARE_VERSION));
    delay(1500);
    lcd.clear();

    // ── EEPROM calibration ───────────────────────────────────────────────────
    loadCalibration();

    // ── Ready ────────────────────────────────────────────────────────────────
    g_state = LoadState::ACTIVE;
    debugPrintln("Initialisation complete — entering ACTIVE state.");
}

// ─────────────────────────────────────────────────────────────────────────────
//  loop()
// ─────────────────────────────────────────────────────────────────────────────
void loop() {
    uint32_t now = millis();

    // ── Check for serial commands ────────────────────────────────────────────
    if (DEBUG_ENABLED && Serial.available()) {
        char cmd = (char)Serial.read();
        if (cmd == 'C' || cmd == 'c') {
            g_state = LoadState::CALIBRATION;
            setPwm(0);
        } else if (cmd == 'R' || cmd == 'r') {
            if (g_state == LoadState::FAULT_OC || g_state == LoadState::FAULT_OT) {
                pidReset();
                g_state = LoadState::ACTIVE;
                debugPrintln("Fault cleared — resuming ACTIVE.");
            }
        }
    }

    // ── Calibration mode (blocking) ──────────────────────────────────────────
    if (g_state == LoadState::CALIBRATION) {
        calibrationMode();
        // calibrationMode() returns when done; resume ACTIVE
        g_state = LoadState::ACTIVE;
        pidReset();
        lcd.clear();
        return;
    }

    // ── Sensor readings (always) ─────────────────────────────────────────────
    g_currentSetA  = readSetpointA();
    g_currentMeasA = readCurrentA();
    g_voltageV     = readVoltageV();
    g_tempC        = readTemperatureC();
    g_powerW       = g_currentMeasA * g_voltageV;

    // ── Protection check ─────────────────────────────────────────────────────
    protectionCheck();

    // ── Detect calibration entry via hardware (hold pot at min) ─────────────
    if (g_state == LoadState::ACTIVE) {
        if (g_currentSetA < 0.05f) {
            if (!g_calHoldActive) {
                g_calHoldActive  = true;
                g_calHoldStartMs = now;
            } else if ((now - g_calHoldStartMs) >= CAL_ENTRY_HOLD_MS) {
                g_state = LoadState::CALIBRATION;
                setPwm(0);
                g_calHoldActive = false;
            }
        } else {
            g_calHoldActive = false;
        }
    }

    // ── Control loop (100 Hz) ────────────────────────────────────────────────
    if ((now - g_lastControlMs) >= CONTROL_LOOP_MS) {
        float dtSec = (now - g_lastControlMs) / 1000.0f;
        g_lastControlMs = now;

        if (g_state == LoadState::ACTIVE) {
            g_pwmDuty = pidUpdate(g_currentSetA, g_currentMeasA, dtSec);
        } else {
            // Any fault or idle — MOSFETs off
            setPwm(0);
            g_pwmDuty = 0;
            pidReset();
        }
    }

    // ── Display update (5 Hz) ────────────────────────────────────────────────
    if ((now - g_lastDisplayMs) >= DISPLAY_UPDATE_MS) {
        g_lastDisplayMs = now;
        updateDisplay();
    }

    // ── Serial telemetry ─────────────────────────────────────────────────────
    if (DEBUG_ENABLED && (now - g_lastSerialMs) >= SERIAL_LOG_MS) {
        g_lastSerialMs = now;
        serialLog();
    }
}

// =============================================================================
//  Timer / PWM helpers
// =============================================================================

/**
 * @brief Configure Timer2 for Fast PWM, ~62.5 kHz, non-inverting on OC2B (D3).
 *
 * Setting:  WGM = 011 (Fast PWM, TOP = 0xFF)
 *           COM2B = 10  (Clear OC2B on compare match, set at BOTTOM)
 *           CS2   = 001 (prescaler = 1)
 * f_PWM = 16 000 000 / (1 × 256) = 62 500 Hz
 */
static void timerInit() {
    TCCR2A = _BV(COM2B1) | _BV(WGM21) | _BV(WGM20);
    TCCR2B = _BV(CS20);
    OCR2B  = 0;  // Start with gate fully off
}

/**
 * @brief Set Timer2 OC2B duty cycle without disturbing timer settings.
 * @param duty  0 (fully off) … 255 (fully on)
 */
static void setPwm(uint8_t duty) {
    OCR2B = duty;
}

// =============================================================================
//  ADC helpers
// =============================================================================

/**
 * @brief Read an analogue pin ADC_SAMPLES times and return the averaged count.
 * @param pin  Arduino analogue pin identifier (e.g. A0, A1 …)
 * @return     Averaged 10-bit ADC count [0 – 1023]
 */
static uint16_t adcReadAvg(uint8_t pin) {
    uint32_t sum = 0;
    for (uint8_t i = 0; i < ADC_SAMPLES; i++) {
        sum += analogRead(pin);
        delayMicroseconds(100);  // Allow ADC mux to settle
    }
    return (uint16_t)(sum / ADC_SAMPLES);
}

// =============================================================================
//  Sensor reading functions
// =============================================================================

/**
 * @brief Read the calibrated load current from Op-Amp output on A2.
 *
 * Circuit: shunt 0.1 Ω → LM358 (gain = OPAMP_GAIN) → A2
 * Calculation:
 *   V_adc = (raw / 1023) × 5.0 V
 *   V_shunt = V_adc / OPAMP_GAIN
 *   I = V_shunt / SHUNT_RESISTANCE   × g_cal.currentScale
 *
 * @return Current in amperes [0 – 50 A].
 */
static float readCurrentA() {
    uint16_t raw  = adcReadAvg(PIN_CURRENT_FB);
    float    vAdc = (raw / (float)ADC_RESOLUTION) * ADC_REF_VOLTAGE;
    float    iRaw = (vAdc / OPAMP_GAIN) / SHUNT_RESISTANCE;
    return iRaw * g_cal.currentScale;
}

/**
 * @brief Read the calibrated input voltage from resistor divider on A0.
 *
 * Circuit: Vin ─ R1 ─┬─ R2 ─ GND
 *                     └─ A0
 * Calculation:
 *   V_adc = (raw / 1023) × 5.0 V
 *   Vin   = V_adc × VOLTAGE_DIV_RATIO   × g_cal.voltageScale
 *
 * @return Voltage in volts.
 */
static float readVoltageV() {
    uint16_t raw  = adcReadAvg(PIN_VOLTAGE_IN);
    float    vAdc = (raw / (float)ADC_RESOLUTION) * ADC_REF_VOLTAGE;
    return vAdc * VOLTAGE_DIV_RATIO * g_cal.voltageScale;
}

/**
 * @brief Read the calibrated temperature from the sensor on A3.
 *
 * LM35:  V_out = 10 mV/°C  →  T = V_adc(mV) / 10
 * NTC:   Steinhart-Hart approximation using BETA parameter.
 *
 * @return Temperature in degrees Celsius.
 */
static float readTemperatureC() {
    uint16_t raw  = adcReadAvg(PIN_TEMP_SENSOR);
    float    vAdc = (raw / (float)ADC_RESOLUTION) * ADC_REF_VOLTAGE;
    float    temp = 0.0f;

#ifdef TEMP_SENSOR_LM35
    // LM35: 10 mV per °C
    temp = (vAdc * 1000.0f) / 10.0f;

#elif defined(TEMP_SENSOR_NTC)
    // NTC: voltage divider with series pull-up to 5 V
    // Prevent divide-by-zero when ADC is saturated
    if (raw == 0) return -999.0f;
    float rNtc = NTC_SERIES_RESISTANCE * ((float)ADC_RESOLUTION / (float)raw - 1.0f);
    float steinhart = log(rNtc / NTC_NOMINAL_RESISTANCE) / NTC_BETA_COEFFICIENT;
    steinhart += 1.0f / ((float)NTC_NOMINAL_TEMP + 273.15f);
    temp = (1.0f / steinhart) - 273.15f;

#else
#error "Define either TEMP_SENSOR_LM35 or TEMP_SENSOR_NTC in config.h"
#endif

    return temp + g_cal.tempOffset;
}

/**
 * @brief Read the current setpoint from the potentiometer on A1.
 * @return Setpoint current in amperes [0 – MAX_CURRENT_A].
 */
static float readSetpointA() {
    uint16_t raw = adcReadAvg(PIN_CURRENT_SET);
    return (raw / (float)ADC_RESOLUTION) * MAX_CURRENT_A;
}

// =============================================================================
//  Protection
// =============================================================================

/**
 * @brief Evaluate protection conditions and update g_state accordingly.
 *
 * Over-current: measured current > setpoint × OVERCURRENT_MARGIN
 *               → immediate PWM shutdown, latch FAULT_OC
 *
 * Over-temperature: g_tempC > MAX_TEMP_C
 *                   → immediate PWM shutdown, latch FAULT_OT
 *                   Recovery when T drops below (MAX_TEMP_C − OVERTEMP_HYST_C)
 */
static void protectionCheck() {
    // ── Over-current ─────────────────────────────────────────────────────────
    if (g_state == LoadState::ACTIVE) {
        float limit = g_currentSetA * OVERCURRENT_MARGIN;
        // Also apply hard absolute cap
        if (limit > MAX_CURRENT_A) limit = MAX_CURRENT_A;

        if (g_currentMeasA > limit && g_currentSetA > 0.1f) {
            setPwm(0);
            g_state = LoadState::FAULT_OC;
            debugPrintln("FAULT: Over-current detected!");
        }
    }

    // ── Over-temperature ─────────────────────────────────────────────────────
    if (g_tempC >= MAX_TEMP_C) {
        if (g_state == LoadState::ACTIVE) {
            setPwm(0);
            g_state     = LoadState::FAULT_OT;
            g_otRecovery = false;
            debugPrintln("FAULT: Over-temperature detected!");
        }
    } else if (g_state == LoadState::FAULT_OT) {
        // Auto-recovery once temperature drops below hysteresis band
        if (g_tempC <= (MAX_TEMP_C - OVERTEMP_HYST_C)) {
            pidReset();
            g_state = LoadState::ACTIVE;
            debugPrintln("Recovery: Temperature normal — resuming ACTIVE.");
        }
    }
}

// =============================================================================
//  PI(D) controller
// =============================================================================

/** @brief Reset PI(D) integrator and derivative state. */
static void pidReset() {
    g_pidIntegral   = 0.0f;
    g_pidPrevError  = 0.0f;
}

/**
 * @brief Discrete-time PI(D) with anti-windup and soft-start ramp.
 *
 * @param setpoint  Desired current (A)
 * @param measured  Measured current (A)
 * @param dtSec     Time elapsed since last call (s)
 * @return          PWM duty cycle [0 – 255]
 */
static uint8_t pidUpdate(float setpoint, float measured, float dtSec) {
    float error = setpoint - measured;

    // Integral with anti-windup clamping
    g_pidIntegral += error * dtSec;
    if      (g_pidIntegral >  PID_INTEGRAL_LIMIT) g_pidIntegral =  PID_INTEGRAL_LIMIT;
    else if (g_pidIntegral < -PID_INTEGRAL_LIMIT) g_pidIntegral = -PID_INTEGRAL_LIMIT;

    // Derivative of error with respect to time
    float derivative = 0.0f;
    if (dtSec > 0.0f) {
        derivative = (error - g_pidPrevError) / dtSec;
    }
    g_pidPrevError = error;

    float output = PID_KP * error + PID_KI * g_pidIntegral + PID_KD * derivative;

    // Clamp output to PWM range
    if      (output > PID_OUTPUT_MAX) output = PID_OUTPUT_MAX;
    else if (output < PID_OUTPUT_MIN) output = PID_OUTPUT_MIN;

    uint8_t newDuty = (uint8_t)output;

    // Soft-start: limit rate of increase to SOFTSTART_MAX_STEP per cycle
    if (newDuty > g_pwmDuty + SOFTSTART_MAX_STEP) {
        newDuty = g_pwmDuty + SOFTSTART_MAX_STEP;
    }

    setPwm(newDuty);
    return newDuty;
}

// =============================================================================
//  LCD display
// =============================================================================

/**
 * @brief Print a right-justified padded float to the LCD.
 *
 * @param val        Value to print
 * @param totalWidth Total character width including sign, digits, '.', decimals
 * @param decimals   Number of decimal places
 */
static void printPaddedFloat(float val, uint8_t totalWidth, uint8_t decimals) {
    // Build a formatted string and pad with spaces on the left
    char buf[16];
    dtostrf(val, totalWidth, decimals, buf);
    lcd.print(buf);
}

/**
 * @brief Render the status row (row 3) with setpoint, PWM%, and state label.
 */
static void displayStatusRow(const char* status, uint8_t pwmPct) {
    lcd.setCursor(0, 3);
    lcd.print(F("SP:"));
    printPaddedFloat(g_currentSetA, 5, 2);
    lcd.print(F("A "));
    if (pwmPct < 10)  lcd.print(' ');
    if (pwmPct < 100) lcd.print(' ');
    lcd.print(pwmPct);
    lcd.print(F("% "));
    lcd.print(status);
}

/**
 * @brief Refresh the entire LCD with current measurements and status.
 *
 * Layout (20 columns × 4 rows):
 *
 *   Row 0: "I: 00.00A  V: 00.0V"
 *   Row 1: "P:  0000.0W         "
 *   Row 2: "T:  000.0°C  [STAT] "  ← degree = CGRAM char 0
 *   Row 3: "SP:00.00A  100% [OK]"
 */
static void updateDisplay() {
    // Row 0 — Current and Voltage
    lcd.setCursor(0, 0);
    lcd.print(F("I:"));
    printPaddedFloat(g_currentMeasA, 5, 2);
    lcd.print(F("A V:"));
    printPaddedFloat(g_voltageV, 4, 1);
    lcd.print(F("V"));

    // Row 1 — Power
    lcd.setCursor(0, 1);
    lcd.print(F("P:"));
    printPaddedFloat(g_powerW, 7, 1);
    lcd.print(F("W       "));  // trailing spaces clear old chars

    // Row 2 — Temperature
    lcd.setCursor(0, 2);
    lcd.print(F("T:"));
    printPaddedFloat(g_tempC, 5, 1);
    lcd.write((uint8_t)0);  // custom degree character
    lcd.print(F("C           "));

    // Row 3 — Setpoint, PWM%, status
    uint8_t pwmPct = (uint8_t)((g_pwmDuty * 100UL) / 255);
    const char* statusStr;
    switch (g_state) {
        case LoadState::ACTIVE:       statusStr = "[OK] "; break;
        case LoadState::FAULT_OC:     statusStr = "[OC!]"; break;
        case LoadState::FAULT_OT:     statusStr = "[OT!]"; break;
        case LoadState::CALIBRATION:  statusStr = "[CAL]"; break;
        default:                      statusStr = "[---]"; break;
    }
    displayStatusRow(statusStr, pwmPct);
}

// =============================================================================
//  Serial telemetry
// =============================================================================

/** @brief Print a one-line CSV telemetry record over Serial. */
static void serialLog() {
    // Header comment (printed once at startup — handled separately in setup)
    // Format: millis,state,setA,measA,V,W,tempC,pwmDuty
    Serial.print(millis());
    Serial.print(F(","));
    Serial.print((uint8_t)g_state);
    Serial.print(F(","));
    Serial.print(g_currentSetA, 3);
    Serial.print(F(","));
    Serial.print(g_currentMeasA, 3);
    Serial.print(F(","));
    Serial.print(g_voltageV, 2);
    Serial.print(F(","));
    Serial.print(g_powerW, 1);
    Serial.print(F(","));
    Serial.print(g_tempC, 1);
    Serial.print(F(","));
    Serial.println(g_pwmDuty);
}

static void debugPrint(const char* msg) {
    if (DEBUG_ENABLED) Serial.print(msg);
}

static void debugPrintln(const char* msg) {
    if (DEBUG_ENABLED) Serial.println(msg);
}

// =============================================================================
//  EEPROM calibration
// =============================================================================

/** @brief Load calibration data from EEPROM; use defaults if invalid. */
static void loadCalibration() {
    uint8_t magic = EEPROM.read(EEPROM_ADDR_MAGIC);
    if (magic == EEPROM_MAGIC) {
        EEPROM.get(EEPROM_ADDR_CUR_SCALE, g_cal.currentScale);
        EEPROM.get(EEPROM_ADDR_VOL_SCALE, g_cal.voltageScale);
        EEPROM.get(EEPROM_ADDR_TMP_OFFS,  g_cal.tempOffset);
        debugPrintln("Calibration loaded from EEPROM.");
    } else {
        g_cal.currentScale = CAL_DEFAULT_CUR_SCALE;
        g_cal.voltageScale = CAL_DEFAULT_VOL_SCALE;
        g_cal.tempOffset   = CAL_DEFAULT_TMP_OFFS;
        debugPrintln("No EEPROM calibration found — using defaults.");
    }
}

/** @brief Write current calibration data to EEPROM. */
static void saveCalibration() {
    EEPROM.write(EEPROM_ADDR_MAGIC, EEPROM_MAGIC);
    EEPROM.put(EEPROM_ADDR_CUR_SCALE, g_cal.currentScale);
    EEPROM.put(EEPROM_ADDR_VOL_SCALE, g_cal.voltageScale);
    EEPROM.put(EEPROM_ADDR_TMP_OFFS,  g_cal.tempOffset);
    debugPrintln("Calibration saved to EEPROM.");
}

// =============================================================================
//  Calibration mode
// =============================================================================

/**
 * @brief Interactive calibration mode — runs until 'X' received over Serial.
 *
 * Procedure (via Serial Monitor at 115200 baud):
 *  Step 1 — Current calibration
 *    Connect a known reference ammeter in series.
 *    Set the potentiometer to a mid-range position.
 *    Enter the actual measured current when prompted (e.g. "12.50").
 *
 *  Step 2 — Voltage calibration
 *    Connect a reference voltmeter across the load terminals.
 *    Enter the actual measured voltage when prompted.
 *
 *  Step 3 — Temperature calibration
 *    Allow the sensor to reach ambient temperature.
 *    Enter the actual temperature when prompted.
 *
 *  Type 'S' to save and exit, 'X' to exit without saving.
 */
static void calibrationMode() {
    setPwm(0);

    lcd.clear();
    lcd.setCursor(0, 0);
    lcd.print(F("== CALIBRATION ==   "));
    lcd.setCursor(0, 1);
    lcd.print(F("See Serial Monitor  "));
    lcd.setCursor(0, 2);
    lcd.print(F("115200 baud         "));

    if (DEBUG_ENABLED) {
        Serial.println(F("\n=== CALIBRATION MODE ==="));
        Serial.println(F("Commands: S=save&exit  X=exit without save"));
        Serial.println(F("-------------------------------"));
    }

    // ── Step 1: Current calibration ─────────────────────────────────────────
    float rawCurrent = readCurrentA() / g_cal.currentScale;  // unscaled value
    if (DEBUG_ENABLED) {
        Serial.print(F("Raw ADC current (unscaled): "));
        Serial.print(rawCurrent, 3);
        Serial.println(F(" A"));
        Serial.println(F("Enter ACTUAL current (A) from reference meter, then press Enter:"));
        Serial.println(F("(or press Enter to skip this step)"));
    }
    lcd.setCursor(0, 3);
    lcd.print(F("Step 1: Current CAL "));

    // Wait for user input with timeout (30 s)
    String inputStr = "";
    uint32_t stepStart = millis();
    bool stepDone = false;
    while (!stepDone && (millis() - stepStart) < 30000UL) {
        if (Serial.available()) {
            char ch = (char)Serial.read();
            if (ch == '\n' || ch == '\r') {
                stepDone = true;
            } else if (ch == 'X' || ch == 'x') {
                debugPrintln("Calibration aborted by user.");
                return;
            } else {
                inputStr += ch;
            }
        }
        delay(10);
    }
    if (inputStr.length() > 0) {
        float actualCurrent = inputStr.toFloat();
        if (actualCurrent > 0.01f && rawCurrent > 0.01f) {
            g_cal.currentScale = actualCurrent / rawCurrent;
            if (DEBUG_ENABLED) {
                Serial.print(F("Current scale set to: "));
                Serial.println(g_cal.currentScale, 4);
            }
        }
    }

    // ── Step 2: Voltage calibration ─────────────────────────────────────────
    float rawVoltage = readVoltageV() / g_cal.voltageScale;
    if (DEBUG_ENABLED) {
        Serial.print(F("Raw ADC voltage (unscaled): "));
        Serial.print(rawVoltage, 2);
        Serial.println(F(" V"));
        Serial.println(F("Enter ACTUAL voltage (V) from reference meter, then press Enter:"));
        Serial.println(F("(or press Enter to skip)"));
    }
    lcd.setCursor(0, 3);
    lcd.print(F("Step 2: Voltage CAL "));

    inputStr    = "";
    stepStart   = millis();
    stepDone    = false;
    while (!stepDone && (millis() - stepStart) < 30000UL) {
        if (Serial.available()) {
            char ch = (char)Serial.read();
            if (ch == '\n' || ch == '\r') {
                stepDone = true;
            } else if (ch == 'X' || ch == 'x') {
                debugPrintln("Calibration aborted by user.");
                return;
            } else {
                inputStr += ch;
            }
        }
        delay(10);
    }
    if (inputStr.length() > 0) {
        float actualVoltage = inputStr.toFloat();
        if (actualVoltage > 0.1f && rawVoltage > 0.1f) {
            g_cal.voltageScale = actualVoltage / rawVoltage;
            if (DEBUG_ENABLED) {
                Serial.print(F("Voltage scale set to: "));
                Serial.println(g_cal.voltageScale, 4);
            }
        }
    }

    // ── Step 3: Temperature calibration ─────────────────────────────────────
    float rawTemp = readTemperatureC() - g_cal.tempOffset;
    if (DEBUG_ENABLED) {
        Serial.print(F("Raw temperature (uncompensated): "));
        Serial.print(rawTemp, 1);
        Serial.println(F(" °C"));
        Serial.println(F("Enter ACTUAL temperature (°C), then press Enter:"));
        Serial.println(F("(or press Enter to skip)"));
    }
    lcd.setCursor(0, 3);
    lcd.print(F("Step 3: Temp CAL    "));

    inputStr    = "";
    stepStart   = millis();
    stepDone    = false;
    while (!stepDone && (millis() - stepStart) < 30000UL) {
        if (Serial.available()) {
            char ch = (char)Serial.read();
            if (ch == '\n' || ch == '\r') {
                stepDone = true;
            } else if (ch == 'X' || ch == 'x') {
                debugPrintln("Calibration aborted by user.");
                return;
            } else {
                inputStr += ch;
            }
        }
        delay(10);
    }
    if (inputStr.length() > 0) {
        float actualTemp = inputStr.toFloat();
        g_cal.tempOffset = actualTemp - rawTemp;
        if (DEBUG_ENABLED) {
            Serial.print(F("Temperature offset set to: "));
            Serial.println(g_cal.tempOffset, 2);
        }
    }

    // ── Save / discard ───────────────────────────────────────────────────────
    if (DEBUG_ENABLED) {
        Serial.println(F("Press S to SAVE calibration, X to DISCARD:"));
    }
    lcd.setCursor(0, 3);
    lcd.print(F("S=Save  X=Discard   "));

    stepStart = millis();
    while ((millis() - stepStart) < 30000UL) {
        if (Serial.available()) {
            char ch = (char)Serial.read();
            if (ch == 'S' || ch == 's') {
                saveCalibration();
                lcd.setCursor(0, 3);
                lcd.print(F("Saved! Resuming...  "));
                delay(1000);
                return;
            } else if (ch == 'X' || ch == 'x') {
                loadCalibration();  // Reload old values
                lcd.setCursor(0, 3);
                lcd.print(F("Discarded. Resuming."));
                delay(1000);
                return;
            }
        }
        delay(10);
    }

    // Timeout — discard changes
    loadCalibration();
    debugPrintln("Calibration timeout — changes discarded.");
}
