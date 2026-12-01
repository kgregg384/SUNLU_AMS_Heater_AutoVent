# SUNLU AMS Heater Auto-Vent Controller - Technical Specification

## 1. System Overview

The SUNLU AMS Heater Auto-Vent Controller is an intelligent automation system designed for 3D printer filament dryers. It monitors AC current consumption to detect heater and fan operation states, automatically controlling a servo-operated vent to optimize humidity removal and temperature management.

### 1.1 Key Features

- **Automatic Current Monitoring**: Real-time AC current sensing with offset compensation
- **Intelligent State Detection**: Distinguishes between heater-on, fan-only, and idle states
- **Self-Learning Calibration**: Adapts to different dryer models through automated threshold learning
- **Non-Volatile Memory**: Stores learned parameters in EEPROM for persistence across power cycles
- **Visual Feedback**: Multi-pattern LED status indication
- **User Interface**: Three-mode button control (short/long/very-long press)
- **Cooldown Management**: 3-minute delay for fan-only operation after heater shutoff

## 2. Hardware Specifications

### 2.1 Microcontroller

**Supported Models** (code automatically detects board type):

**Option 1: Seeed XIAO SAMD21**
- **Processor**: ARM Cortex-M0+ @ 48MHz (single core)
- **Operating Voltage**: 3.3V
- **Flash Memory**: 256KB
- **SRAM**: 32KB
- **I/O Voltage**: 3.3V logic levels
- **EEPROM**: FlashStorage emulation

**Option 2: Seeed XIAO RP2040**
- **Processor**: Dual ARM Cortex-M0+ @ 133MHz (dual core)
- **Operating Voltage**: 3.3V
- **Flash Memory**: 2MB
- **SRAM**: 264KB
- **I/O Voltage**: 3.3V logic levels
- **EEPROM**: EEPROM library emulation

**Note**: Both boards use identical pinouts, so hardware connections remain the same regardless of which microcontroller you choose.

### 2.2 Current Sensor

- **Model**: ACS758 LCB-050B
- **Type**: Hall-effect AC/DC current sensor
- **Measurement Range**: ±50A
- **Sensitivity**: 40mV/A @ 5V supply
- **Output Type**: Analog voltage (ratiometric)
- **Bandwidth**: DC to 100kHz

#### 2.2.1 J4 "ACS_Conn" Sensor Connector — REVERSAL HAZARD

| J4 Pin | Net | Goes to |
|--------|-----|---------|
| 1 | +5V | ACS758 VCC |
| 2 | GND | ACS758 GND |
| 3 | VOUT | R5 (1kΩ series) → ADS1115 A0, with C4 (0.1µF) to GND |

**J4 is an unkeyed 1x03 2.54mm vertical pin header — it can be seated backwards.**
Because GND is the middle pin, a reversal swaps +5V (pin 1) with VOUT (pin 3):

- The ACS758 loses its supply and is no longer powered.
- **+5V is driven directly into the ACS758's VOUT pin.** R5 limits back-feed into
  the ADS1115 to roughly 1.4 mA, so the ADC is protected — but **nothing protects
  the sensor**, and this may damage it. Unplug immediately if the self-test flags it.

The boot-time self-test (`runAcsSelfTest`, or `T` on serial) flags this as
`ACS_FAIL_HIGH` or `ACS_FAIL_BIAS` and names the flipped connector as the prime
suspect. **Detection is a backstop, not a fix** — the durable solution is to
replace J4 with a keyed/shrouded connector (e.g. JST-XH B3B-XH-A) so reversal is
physically impossible.

### 2.3 ADC Module

- **Model**: Adafruit ADS1115
- **Resolution**: 16-bit
- **Interface**: I2C (address 0x48)
- **Input Range**: ±4.096V (GAIN_ONE configuration)
- **LSB Size**: 0.125mV
- **Sample Rate**: Configurable, default 128 SPS
- **Channels Used**:
  - A0: Current sensor input
  - A1: Unused (was servo position feedback before firmware 3.0.0)

### 2.4 Servo Motor

- **Type**: Standard micro 9g hobby servo, 3-wire (signal, +5V, GND). No position feedback is used; a 4-lead feedback servo also works, with its feedback lead unconnected. J2 pin 1 (leftmost) is the feedback pin and is left empty with a 3-wire servo
- **Control**: PWM signal (standard servo protocol). The PWM output is detached after each move, so the servo is not driven while idle
- **Position Range**: 0° to 180° commanded; in operation the servo only moves between the saved CLOSED and OPEN travel limits (see Section 11.1)
- **Operating Voltage**: 5V (separate power supply recommended)

### 2.5 User Interface

The button and status LED are the two halves of a single integrated part:
the **Adafruit 3105 Mini Illuminated Momentary Pushbutton (blue power symbol)**.
It exposes two switch pins and two independent LED pins.

- **LED**: Blue status indicator (built into the Adafruit 3105)
  - Configuration: Active high (GPIO drives LED anode through R6 = 220Ω series resistor, cathode to GND; GPIO HIGH = on)
  - Pin: D10
  - Note: blue Vf (~3.0–3.4V) is close to the 3.3V GPIO, so the LED runs at only ~0.5–1.5mA and is on the dim side. This is a voltage-headroom limit, not a resistor issue — 220Ω is the right value for 3.3V (Adafruit's "~1k" rec assumes a 5V+ supply). For a brighter LED, drive it from 5V via a transistor.
  - Wiring: the LED cathode (pin nearest the "line" half of the power symbol) goes to the GND header pin; anode to the 220Ω/GPIO pin.

- **Button**: Momentary push button (built into the Adafruit 3105)
  - Type: SPST normally-open
  - Configuration: Active low; MCU internal pull-up enabled, with R1 = 10kΩ in series to the pin
  - Pin: D3
  - Note: R1 forms a divider with the internal pull-up when pressed (~0.66V at the typical ~40k pull-up = valid LOW). If the button ever reads flaky, drop R1 toward ~1k.

## 3. Pin Configuration

| Pin | Function | Direction | Configuration |
|-----|----------|-----------|---------------|
| D0 | Servo PWM | Output | Push-pull |
| D3 | Button | Input | Internal pullup + 10kΩ series (R1), active low |
| D10 | Status LED | Output | Active high, 220Ω series (R6) to GND |
| SDA | I2C Data | I/O | Open-drain with external pullup |
| SCL | I2C Clock | Output | Open-drain with external pullup |

## 4. Software Architecture

### 4.1 Operating Modes

#### 4.1.1 Normal Operation Mode
- Continuous current monitoring
- State detection (heater, fan, idle)
- Automatic vent control
- LED status indication (solid when active)

#### 4.1.2 Standby Mode
- System disabled
- LED off
- Vent remains in current position
- Triggered by 2-5 second button press

#### 4.1.3 Learning Mode
- Three-phase automatic calibration
- LED pattern guidance for user
- EEPROM storage of learned thresholds
- Triggered by 5+ second button press

### 4.2 Current Measurement Algorithm

#### 4.2.1 Offset Compensation
At startup, the system measures the zero-current baseline for 5 seconds:

```
voltageOffset = average(ADC_readings) over 5 seconds
```

#### 4.2.2 RMS Calculation
AC current is measured using Welford's online algorithm for numerical stability:

```
For each sample over 500ms:
    voltage = ADC_reading - voltageOffset
    Update running mean and variance
RMS_voltage = sqrt(variance)
RMS_current = RMS_voltage / sensitivity
```

#### 4.2.3 Rolling Average
A 30-second rolling average smooths transient variations:

```
samples[] = circular buffer of 60 samples (0.5s each)
average_current = mean(samples[])
```

### 4.3 State Detection

The system uses hysteresis-based thresholds to prevent chattering:

| State | Entry Condition | Exit Condition |
|-------|----------------|----------------|
| Heater ON | Current > HEATER_ON_THRESHOLD | Current < HEATER_OFF_THRESHOLD |
| Fan ON | Current > FAN_ON_THRESHOLD | Current < FAN_OFF_THRESHOLD |
| Idle | Current < FAN_OFF_THRESHOLD | Current > FAN_ON_THRESHOLD |

Default thresholds (before learning):
- HEATER_ON_THRESHOLD: 200mA
- HEATER_OFF_THRESHOLD: 120mA
- FAN_ON_THRESHOLD: 25mA
- FAN_OFF_THRESHOLD: 20mA

### 4.4 Vent Control Logic

```
IF (heater_detected OR fan_detected):
    OPEN vent

IF (heater_off AND fan_detected):
    Keep vent OPEN
    Start cooldown timer

IF (heater_off AND fan_off AND cooldown_expired):
    CLOSE vent after 3 minutes

IF (heater_off AND fan_off AND NOT in_cooldown):
    CLOSE vent immediately
```

### 4.5 Learning Mode Algorithm

#### Phase 1: Baseline Measurement
1. LED: SOLID (5 second prep time)
2. User ensures dryer is OFF
3. LED: FAST FLASH (10 second measurement)
4. Records: `baseline_current = avg(measurements)`
5. LED: SUCCESS BLINK

#### Phase 2: Heater + Fan Measurement
1. LED: BREATHING pattern (5 second prep time)
2. User turns dryer ON (heater + fan)
3. LED: FAST FLASH (10 second measurement)
4. Records: `heater_current = max(measurements)`
5. LED: SUCCESS BLINK

#### Phase 3: Fan-Only Measurement
1. LED: DOUBLE BLINK pattern (5 second prep time)
2. User turns heater OFF (fan continues)
3. LED: FAST FLASH (10 second measurement)
4. Records: `fan_current = avg(measurements)`
5. LED: COMPLETE BLINK (3 long flashes)

#### Threshold Calculation
```
FAN_ON_THRESHOLD = (baseline + fan_current) / 2 + 2mA margin
FAN_OFF_THRESHOLD = FAN_ON_THRESHOLD - 5mA hysteresis

HEATER_ON_THRESHOLD = (fan_current + heater_current) / 2
HEATER_OFF_THRESHOLD = (baseline + fan_current) / 2 + 5mA margin
```

Thresholds are saved to EEPROM with magic number validation.

### 4.6 EEPROM Storage

```c
struct ThresholdData {
    uint32_t magic;  // 0xABCD1234 for validation
    float fanOnThreshold;
    float fanOffThreshold;
    float heaterOnThreshold;
    float heaterOffThreshold;
};
```

**Storage Implementation** (automatically selected based on board):
- **SAMD21**: Uses FlashStorage library for EEPROM emulation
- **RP2040**: Uses EEPROM.h library with 512-byte EEPROM emulation

### 4.7 LED Patterns

| Pattern | Timing | Meaning |
|---------|--------|---------|
| SOLID | Continuous on | Normal operation / Phase 1 prep / teach-mode hold registered (OK to release) |
| OFF | Continuous off | Standby mode |
| FAST FLASH | 100ms on/off | Measuring (learning mode), jog mode in progress, teach mode with direction reversed, or teach hold rejected (OPEN too close to CLOSED, 1.5 s) |
| SLOW FLASH | 250ms on/off | Calibrating, or teach mode setting CLOSED |
| BREATHING | 2s cycle fade | Phase 2 prep (turn dryer ON) |
| DOUBLE BLINK | 2 blinks, pause, repeat | Servo not set up (no saved travel limits); vent will not move automatically. In teach mode: setting OPEN |
| SUCCESS BLINK | 2 quick flashes | Phase complete |
| COMPLETE BLINK | 3 long flashes | Learning complete |

### 4.8 Button Interface

| Press Duration | Action | Result |
|---------------|--------|--------|
| < 2 seconds | Short press | Full recalibration (Section 11.1) |
| 2-5 seconds | Long press | Toggle standby mode |
| > 5 seconds | Very long press | Enter learning mode |
| Held at power-up for 2 s | Power-up hold | Start servo teach mode (Section 11.1) |

A power-up hold is confirmed only if the button is down when it is checked (after the serial wait of up to 3 s, so up to about 5 s in total on wall power) and stays down for `BOOT_HOLD_MS` (2000 ms); the LED blinks at 250 ms while the hold is timed and stays on once it is confirmed. Teach mode then runs after the ADS1115 start-up, ACS758 self-test and threshold/limit load, and before the startup calibration; it first waits for the button to be released. If teach mode is cancelled, the previously saved limits (if any) stay in use. A button still held when setup finishes is not counted as a press.

In teach mode the button has its own gestures (tap, double-tap, hold); see Section 11.1.

## 5. Timing Specifications

| Parameter | Value | Notes |
|-----------|-------|-------|
| ADC Sample Period | 500ms | ~30 AC cycles @ 60Hz |
| Rolling Average Window | 30 seconds | 60 samples |
| Offset Measurement Time | 5 seconds | At startup |
| Learning Phase Duration | 10 seconds | Per phase |
| Learning Prep Time | 5 seconds | Between phases |
| Fan Cooldown Delay | 3 minutes | After heater turns off |
| Servo Settle Time | 1 second | After position change |
| Update Display Interval | 5 seconds | Serial output |
| Button Debounce | 50ms | Implicit in timing |

## 6. Memory Usage

- **Flash**: ~57KB / 256KB (22%)
- **SRAM**: Estimated ~4KB / 32KB (12%)
- **EEPROM**: 20 bytes (threshold storage) + 8 bytes (servo travel limits; RP2040 offset 64, SAMD21 separate FlashStorage block)

## 7. Communication Interfaces

### 7.1 I2C Bus
- **Speed**: 100kHz (standard mode)
- **Device**: ADS1115 @ 0x48

### 7.2 Serial Console (Debug)
- **Baud Rate**: 115200
- **Format**: 8N1
- **Purpose**: Debug output and manual control commands

### 7.3 Serial Commands (Debug Mode)

| Command | Action |
|---------|--------|
| `O` or `o` | Open vent |
| `C` or `c` | Close vent |
| `S` or `s` | Toggle standby mode |
| `L` or `l` | Enter learning mode |
| `0-180` | Move servo to specific angle (not limited by the travel limits) |
| `A` or `a` | Servo setup: button teach mode (refused during learning mode or standby) |
| `J` or `j` | Servo setup: jog mode |
| `?` | Show the command menu |

In jog mode: `+`/`-` step 1°, `>`/`<` step 5°, `0-180` + Enter go to an angle, `C`/`O` mark the CLOSED/OPEN limit, `W` save and exit, `Q` exit without saving, `D` delete saved limits, `H`/`?` help. Automatic vent control and the button are paused in jog mode.

In teach mode: `Q` cancels without changing the saved limits; all other input is from the button.

## 8. Power Requirements

- **Microcontroller**: 3.3V @ ~50mA (active), ~15mA (idle)
- **ADS1115**: 3.3V @ ~1mA
- **Servo**: 5V @ 100-500mA (load dependent)
- **Total System**: 5V @ 200-600mA typical

**Recommended**: Use separate 5V power supply for servo, common ground with microcontroller.

## 9. Environmental Specifications

- **Operating Temperature**: 0°C to 50°C
- **Storage Temperature**: -20°C to 70°C
- **Humidity**: 10% to 90% non-condensing
- **Altitude**: Up to 2000m

## 10. Safety Features

- **Offset Compensation**: Eliminates DC bias errors
- **Rolling Average**: Filters transient spikes
- **Hysteresis**: Prevents rapid state changes
- **Cooldown Delay**: Protects dryer fan bearing
- **Watchdog**: None (consider adding for production)
- **Overcurrent Protection**: Relies on ACS758 internal protection

## 11. Calibration Procedure

### 11.1 Servo Travel Limits and Calibration

The servo has no position feedback. It moves only between a saved CLOSED and OPEN angle set by the user (button teach mode or jog mode), stored in flash (`ServoLimitsData`, with `HARDWARE_VERSION` in its magic number so v1 limits are ignored by v2 firmware and vice versa). The PWM output is detached after every move.

**Calibration** (startup, short button press, wake from standby):
1. If no limits are saved, run teach mode (below)
2. Move to the CLOSED limit
3. Measure the current-sensor offset (Section 4.2.1)

There is no feedback measurement, so calibration no longer sweeps CLOSED → OPEN → CLOSED. If no limits are saved (teach mode cancelled), the vent is not moved automatically, `O`/`C` refuse to move it, the LED double-blinks, and the status line shows `SERVO NOT SET UP (send A, or hold button at power-up)`.

**Teach mode** (`runTeachMode`; any calibration with no saved limits, the `A` command, or holding the button at power-up for `BOOT_HOLD_MS` = 2000 ms):

| Constant | Value | Purpose |
|----------|-------|---------|
| `TEACH_STEP_DEG` | 2° | Servo step per tap |
| `TEACH_STEP_HOLD_MS` | 250 ms | Drive time per step before the servo is detached |
| `DOUBLE_TAP_MS` | 400 ms | A second press within this time after release is a double-tap |
| `TEACH_SAVE_HOLD_MS` | 2000 ms | Press held this long saves the current end |
| `MIN_LIMIT_SPAN_DEG` | 10° | Minimum distance between CLOSED and OPEN |
| `BUTTON_DEBOUNCE_MS` | 30 ms | Button debounce in teach mode |

1. Wait for the button to be released (it may still be down from a power-up hold), then move to 90° (mid-travel).
2. **Step 1 — CLOSED.** The initial direction is toward the hardware-version default CLOSED angle. Each button event is classified as:
   - **Hold**: still pressed after `TEACH_SAVE_HOLD_MS`. The LED goes solid at that moment (OK to release) and the event completes on release.
   - **Double-tap**: released, then pressed again within `DOUBLE_TAP_MS`; completes on the second release. Reverses the direction, then steps.
   - **Tap**: released with no second press within `DOUBLE_TAP_MS`. Steps `TEACH_STEP_DEG` in the current direction.
   
   Each step drives the servo for `TEACH_STEP_HOLD_MS` and then detaches it, so stepping past the vent's mechanical stop does not leave the servo stalled against it. A step that would leave 0–180° is refused. A hold saves the current angle as CLOSED.
3. **Step 2 — OPEN.** The direction resets to point away from CLOSED across 90° (if CLOSED is exactly 90°, opposite to the initial CLOSED direction). Taps and double-taps work as in step 1. On a hold, if |OPEN − CLOSED| < `MIN_LIMIT_SPAN_DEG` the hold is rejected (LED fast flash for 1.5 s) and stepping continues; otherwise both limits are saved to flash and the vent moves to CLOSED.
4. `Q` on the serial console cancels at any point; saved limits are unchanged. There is no timeout.

LED in teach mode: slow flash while setting CLOSED, double blink while setting OPEN, fast flash while the direction is reversed from the current end's starting direction, solid when a hold has registered.

**Jog mode** (`J`) lets the user set or adjust the limits from the console; see Section 7.3. It starts at 90°, each move detaches the servo afterwards, and `W` requires both limits marked and at least `MIN_LIMIT_SPAN_DEG` apart.

### 11.2 Current Threshold Learning
See Section 4.5 for detailed algorithm.

## 12. Error Handling

- **ADS1115 Not Found**: System halts with error message
- **No Servo Limits Saved** (teach mode cancelled with `Q`, or limits deleted with `D`): Vent not moved automatically, LED double-blinks until limits are set with teach mode (`A` or power-up hold) or `J`
- **EEPROM Read Invalid**: Uses default thresholds
- **Button Stuck**: No specific handling (could add timeout)

## 13. Future Enhancements

Potential improvements for future versions:

1. **Watchdog Timer**: Auto-reset on system hang
2. **Temperature Sensing**: Direct dryer temperature monitoring
3. **WiFi Connectivity**: Remote monitoring and control
4. **Data Logging**: Historical current and state data
5. **Adjustable Cooldown**: User-configurable delay time
6. **Multiple Profiles**: Store settings for different dryers
7. **OLED Display**: On-device status display
8. **Emergency Stop**: Hardware override for safety

## 14. Compliance and Standards

This device is intended for personal/hobbyist use. For commercial deployment, consider:

- FCC Part 15 (EMI/RFI emissions)
- CE marking (if selling in EU)
- UL/CSA certification (electrical safety)
- RoHS compliance (hazardous substances)

## 15. Revision History

| Version | Date | Changes |
|---------|------|---------|
| 1.0 | 2024-01-27 | Initial release with learning mode |

---

**Document Version**: 1.0
**Last Updated**: January 27, 2024
**Author**: Kevin Gregg
