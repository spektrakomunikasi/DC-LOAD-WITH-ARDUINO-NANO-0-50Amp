# DC LOAD WITH ARDUINO NANO — 0 to 50 A

Constant-current DC electronic load controller (0 – 50 A) powered by an Arduino Nano, 6 × MOSFET IRF540 in parallel, and a 0.1 Ω shunt resistor with Op-Amp LM358 current sensing.

---

## Features

| Feature | Detail |
|---|---|
| Current range | 0 – 50 A (set via potentiometer) |
| Voltage range | 0 – 55 V (A0 with voltage divider R1=100 kΩ / R2=10 kΩ) |
| Current resolution | ~48 mA (10-bit ADC, 8-sample averaging) |
| Control | Closed-loop PI(D) @ 100 Hz — constant current |
| PWM frequency | ~62.5 kHz (Timer2, prescaler=1) |
| Soft-start | Ramp-limited MOSFET turn-on |
| Over-current protection | Auto-shutdown if measured I > setpoint × 1.05 |
| Over-temperature protection | Shutdown at 80 °C, auto-recover at 75 °C |
| Display | I²C LCD 20×4 — I, V, P, T, setpoint, PWM%, status |
| Calibration | Interactive via Serial Monitor; coefficients stored in EEPROM |
| Debug output | CSV telemetry at 115200 baud |

---

## Hardware

- Arduino Nano (ATmega328P, 16 MHz, 5 V)
- 6 × MOSFET IRF540 — gates driven in parallel through individual 10 Ω gate resistors
- Shunt resistor 0.1 Ω / 5 W (or 2 × 0.2 Ω / 5 W in parallel)
- Op-Amp LM358 (single supply, configured as unity-gain buffer)
- LCD I²C 20×4 with PCF8574 backpack (address 0x27 or 0x3F)
- Temperature sensor LM35 on A3 (or NTC — switch via `config.h`)
- 10 kΩ linear potentiometer for current setpoint
- Resistor divider for voltage measurement: R1 = 100 kΩ, R2 = 10 kΩ

---

## Pin Configuration

| Arduino Pin | Function |
|---|---|
| **D3** | PWM output → MOSFET gate driver (~62.5 kHz, Timer2 OC2B) |
| **D4** | I²C SDA → LCD backpack (Software I²C) |
| **D5** | I²C SCL → LCD backpack (Software I²C) |
| **A0** | Voltage measurement (resistor divider Vin → A0 → GND) |
| **A1** | Current setpoint potentiometer (5V – wiper – GND) |
| **A2** | Current feedback — Op-Amp LM358 output |
| **A3** | Temperature sensor — LM35 Vout (or NTC divider midpoint) |

---

## Schematic Overview

```
                    ┌─────────────┐
    Vin+ ──────────►│             │
                    │  DUT / PSU  │
    GND  ──┬────────│             │
           │        └─────────────┘
           │
           │     ┌──── MOSFET Drain (×6 parallel)
           │     │
           │   IRF540 × 6  (sources tied together)
           │     │
           │     └──── R_shunt 0.1 Ω ────┬──── GND
           │                             │
           │                           LM358
           │                          (buffer)
           │                             │
           │                           A2 (Arduino)
           │
           │    Voltage Divider
           ├──── R1=100k ────┬──── R2=10k ──── GND
           │                 └──── A0 (Arduino)
           │
           │    Temperature
           └──── LM35 Vout ──── A3 (Arduino)

  D3 ──── 10 Ω ──── MOSFET Gate (all 6 in parallel)
  D4 ──── SDA ──── LCD PCF8574 backpack
  D5 ──── SCL ──── LCD PCF8574 backpack
  A1 ──── 10 kΩ pot wiper
```

---

## LCD Display Layout

```
┌────────────────────┐
│I: 12.50A  V: 24.0V │  Row 0: Current & Voltage
│P:  300.0W          │  Row 1: Power
│T:  45.0°C          │  Row 2: Temperature
│SP:12.50A  49% [OK] │  Row 3: Setpoint, PWM%, Status
└────────────────────┘
```

Status labels: `[OK]` normal · `[OC!]` over-current · `[OT!]` over-temperature · `[CAL]` calibration

---

## Required Libraries

Install these via **Arduino IDE → Tools → Manage Libraries**:

| Library | Author | Version |
|---|---|---|
| `LiquidCrystal_I2C` | Frank de Brabander | 1.1.2+ |
| `SoftwareWire` | Stevie Eppe / Testato | latest |

---

## Getting Started

1. Install the two libraries listed above.
2. Open `DC_Load_Controller/DC_Load_Controller.ino` in the Arduino IDE.
3. Review `DC_Load_Controller/config.h` and adjust constants if needed
   (LCD address, op-amp gain, voltage divider ratio, temperature sensor type, PID gains, protection limits).
4. Select **Board: Arduino Nano**, correct port, and **Upload**.
5. Open **Serial Monitor** at 115200 baud to view telemetry.

---

## Calibration Procedure

Calibration corrects any offset in current, voltage, and temperature readings and saves the
coefficients to EEPROM so they survive a power cycle.

**Entering calibration mode:**
- Send `C` over Serial Monitor, **or**
- Hold the setpoint potentiometer at its minimum position for 3 seconds.

**Steps (guided via Serial Monitor):**
1. **Current** — Connect a reference ammeter in series. Enter the actual reading when prompted.
2. **Voltage** — Connect a reference voltmeter across the load. Enter the actual reading.
3. **Temperature** — Allow sensor to reach known ambient temperature. Enter the actual value.
4. Press `S` to save to EEPROM or `X` to discard.

**Resetting faults:** Send `R` over Serial Monitor to clear a latched OC/OT fault.

---

## Configuration Reference (`config.h`)

| Constant | Default | Description |
|---|---|---|
| `SHUNT_RESISTANCE` | `0.1` Ω | Shunt resistor value |
| `OPAMP_GAIN` | `1.0` | Op-Amp stage gain (1 = buffer) |
| `VOLTAGE_DIV_RATIO` | `11.0` | (R1+R2)/R2 of voltage divider |
| `MAX_CURRENT_A` | `50.0` A | Hardware current limit |
| `MAX_TEMP_C` | `80.0` °C | Over-temperature shutdown |
| `PID_KP / KI / KD` | `3.0 / 0.8 / 0.05` | PI(D) gains |
| `TEMP_SENSOR_LM35` | defined | Use LM35 (comment out for NTC) |
| `LCD_I2C_ADDR` | `0x27` | PCF8574 I²C address (try `0x3F`) |
| `SERIAL_BAUD` | `115200` | Debug serial baud rate |

---

## Safety Notes

- Verify MOSFET heatsink is adequate before applying full load.
- The 0.1 Ω / 5 W shunt is rated for 50 W continuous at 50 A — ensure it is properly mounted.
- Use a gate resistor (10 Ω) on each MOSFET to prevent oscillation.
- The software protection limits are a second line of defence — always include hardware fuses.

