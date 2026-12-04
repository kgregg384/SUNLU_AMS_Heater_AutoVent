# SUNLU AMS Heater Auto-Vent Controller - Technical Specification

## 1. System Overview

The SUNLU AMS Heater Auto-Vent Controller is an intelligent automation system designed for 3D printer filament dryers. It monitors AC current consumption to detect heater and fan operation states, automatically controlling a servo-operated vent to optimize humidity removal and temperature management.

### 1.1 Key Features

- **Automatic Current Monitoring**: Real-time AC current sensing with offset compensation
- **Intelligent State Detection**: Distinguishes between heater-on, fan-only, and idle states
- **Self-Learning Calibration**: Adapts to different dryer models through automated threshold learning
- **Non-Volatile Memory**: Stores learned parameters in EEPROM for persistence across power cycles
- **Visual Feedback**: Multi-pattern LED status indication
- **User Interface**: Three-mode button control (short press = manual vent open/close, long = standby, very long = learning)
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

Two sensor options exist. The firmware detects which one is fitted (Section 2.2.2).

| | Separate module | Integrated on the PCB |
|---|---|---|
| **Model** | ACS758 LCB-050B | ACS71240LLCBTR-010B3 |
| **Supply** | 5V | 3.3V |
| **Measurement Range** | ±50A | ±10A |
| **Sensitivity** | 40mV/A (`SENS_V_PER_A_MODULE`) | 132mV/A typical (`SENS_V_PER_A_INTEGRATED`) |
| **Idle output** | ≈2.5V | ≈1.65V |

- **Type**: Hall-effect AC/DC current sensor, bidirectional (idles at Vcc/2)
- **Output Type**: Analog voltage
- The ACS71240 figures are from the Allegro ACS71240 datasheet table for the -010B3 part.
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

#### 2.2.2 Self-Test and Supply Detection

`runAcsSelfTest` runs at boot and on the `T` serial command. It averages `ACS_TEST_SAMPLES` readings of A0 with no load current and:

1. **Picks the sensor supply.** If the idle mean is between `ACS_V_DEAD_LOW` (0.20V) and `ACS_V_RAIL_HIGH` (3.20V), it selects whichever supply's idle point (Vcc/2) is nearer: `ACS_VCC_INTEGRATED` = 3.3V (PCB with integrated ACS71240, idle ≈1.65V) or `ACS_VCC_MODULE` = 5.0V (separate ACS758 module, idle ≈2.5V). Outside that window the previous selection (default 5V) is kept.
2. **Uses that sensor's sensitivity:** 132mV/A for the integrated ACS71240LLCBTR-010B3 (3.3V), 40mV/A for the ACS758 module (5V).
3. **Judges the reading** against Vq = Vcc/2, worst fault first:

| Result | Condition |
|--------|-----------|
| `ACS_FAIL_LOW` | mean < 0.20V (no signal) |
| `ACS_FAIL_HIGH` | mean > 3.20V (pinned at the ADS 3.3V rail) |
| `ACS_FAIL_BIAS` | \|mean − Vq\| > `ACS_V_IMPOSSIBLE` (1.0V) |
| `ACS_WARN_OFF_NOMINAL` | \|mean − Vq\| > `ACS_VQ_TOL` (0.35V) |
| `ACS_WARN_NOISY` | peak-to-peak > `ACS_NOISE_MAX_V` (50mV) |
| `ACS_PASS` | otherwise |

So the expected idle bias is 1.65V ±0.35V on the integrated-sensor PCB and 2.5V ±0.35V with a separate module. The verbose output includes a line such as `Sensor supply: 3.3V (integrated ACS71240), implied …V, 132.0 mV/A`, where "implied" is twice the measured idle mean. A FAIL at boot prints a warning telling the user to fix the wiring and send `T` to retest or restart, and fast-flashes the LED for 3 s; the result is advisory and does not halt the system.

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

- **Type**: Standard **positional** micro 9g hobby servo, 180° or 270° type, 3-wire (signal, +5V, GND). **Not** a 360°/continuous-rotation servo: many 9g servos are sold in look-alike 180° and 360° versions, and a continuous-rotation servo treats the PWM signal as a speed, so the firmware cannot position it. With a 270° servo the firmware's 0–180 values are not real degrees (one firmware degree ≈ 1.5 real degrees); this doesn't matter because the ends are taught. No position feedback is used; a 4-lead feedback servo also works, with its feedback lead unconnected. J2 pin 1 (leftmost) is the feedback pin and is left empty with a 3-wire servo
- **Control**: PWM signal (standard servo protocol). The PWM output is detached after each move, so the servo is not driven while idle
- **Speed**: open/close (automatic or manual) ramps 1° per `SERVO_RAMP_MS_PER_DEG` (10 ms), about 100 firmware-degrees/s, then holds 500 ms and detaches. The first move after power-up jumps straight to the target, because the start position is unknown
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
- Vent closed on entry (if travel limits are saved)
- Short presses ignored (a message is printed)
- Triggered by 2-5 second button press; another 2-5 s press wakes it with a full calibration (Section 11.1)

#### 4.1.4 Manual Vent Mode
- Entered by a short button press or serial `O`/`C` (`setManualVent`); the vent toggles (button) or opens/closes (serial)
- Automatic vent control paused; LED blinks 1 s on / 1 s off (`LED_MANUAL`); status line shows `Vent: OPEN (MANUAL)` / `Vent: CLOSED (MANUAL)`
- Refused (message only) with no saved servo limits, in standby, or during learning mode
- Ends (`clearManualOverride`) when the heater or fan state differs from when manual mode was entered (checked each 5 s update), when the vent is put back where automatic control had it (press, press = back to automatic), or on standby, wake/calibration, learning mode, or teach mode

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

Evaluated every 5 s update, in this order:

```
IF manual_override AND (heater_on OR fan_on changed since manual was entered):
    end manual mode

IF manual_override:
    leave the vent alone
ELSE IF no servo limits saved:
    never drive the vent
ELSE IF heater_on AND vent closed:
    OPEN vent, cancel any pending close
ELSE IF heater_off AND fan_off AND vent open:
    CLOSE vent immediately
ELSE IF heater just turned off AND fan_on AND vent open:
    start 3-minute close timer

IF NOT manual_override AND close pending AND heater_off AND fan_on
   AND timer >= 3 minutes:
    CLOSE vent
```

The fan alone does not open the vent. A pending 3-minute close keeps its timer through manual mode; it is skipped while manual and acted on once manual mode ends.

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
| SOLID | Continuous on | Normal operation / Phase 1 prep / teach mode: vent moving while held, or an end just saved (1 s) |
| MANUAL | 1 s on / 1 s off | Manual vent control, automatic control paused |
| OFF | Continuous off | Standby mode |
| FAST FLASH | 100ms on/off | Measuring (learning mode), jog mode in progress, ACS758 self-test failed at boot (3 s), or teach save rejected (OPEN too close to CLOSED, 1.5 s) |
| SLOW FLASH | 250ms on/off | Calibrating, or teach mode setting CLOSED |
| BREATHING | 2s cycle fade | Phase 2 prep (turn dryer ON) |
| DOUBLE BLINK | 2 blinks, pause, repeat | Servo not set up (no saved travel limits); vent will not move automatically. In teach mode: setting OPEN |
| SUCCESS BLINK | 2 quick flashes | Phase complete |
| COMPLETE BLINK | 3 long flashes | Learning complete |

### 4.8 Button Interface

| Press Duration | Action | Result |
|---------------|--------|--------|
| < 2 seconds | Short press | Toggle the vent open/closed in manual mode (Section 4.1.4) |
| 2-5 seconds | Long press | Toggle standby mode (wake runs a full calibration) |
| > 5 seconds | Very long press | Enter learning mode |
| Held at power-up for 2 s | Power-up hold | Start servo teach mode (Section 11.1) |

A power-up hold is confirmed only if the button is down when it is checked (after the serial wait of up to 3 s, so up to about 5 s in total on wall power) and stays down for `BOOT_HOLD_MS` (2000 ms); the LED blinks at 250 ms while the hold is timed and stays on once it is confirmed. Teach mode then runs after the ADS1115 start-up, ACS758 self-test and threshold/limit load, and before the startup calibration; it first waits for the button to be released. If teach mode is cancelled, the previously saved limits (if any) stay in use. A button still held when setup finishes is not counted as a press. A short press is only acted on if it was released before `LONG_PRESS_MS` (2000 ms), so letting go after a standby/wake hold does not also trigger a short-press action.

In teach mode the button has its own gestures (hold to move, tap, double-tap); see Section 11.1.

## 5. Timing Specifications

| Parameter | Value | Notes |
|-----------|-------|-------|
| ADC Sample Period | 500ms | ~30 AC cycles @ 60Hz |
| Rolling Average Window | 30 seconds | 60 samples |
| Offset Measurement Time | 5 seconds | At startup |
| Learning Phase Duration | 10 seconds | Per phase |
| Learning Prep Time | 5 seconds | Between phases |
| Fan Cooldown Delay | 3 minutes | After heater turns off |
| Servo Ramp | 10ms per degree | `SERVO_RAMP_MS_PER_DEG`, open/close moves |
| Servo Settle Time | 500ms | After position change, then detach |
| Update Display Interval | 5 seconds | Serial output |
| Button Debounce | 50ms | Implicit in timing |
| Teach Button Debounce | 30ms | `BUTTON_DEBOUNCE_MS` |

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
| `O` or `o` | Open vent (manual mode, same as a button press; Section 4.1.4) |
| `C` or `c` | Close vent (manual mode, same as a button press; Section 4.1.4) |
| `S` or `s` | Toggle standby mode |
| `L` or `l` | Enter learning mode |
| `N` or `n` | Advance to the next learning-mode phase |
| `T` or `t` | Run the ACS758 self-test (Section 2.2.2) |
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

**Calibration** (startup and wake from standby only):
1. If no limits are saved, run teach mode (below)
2. Move to the CLOSED limit
3. Measure the current-sensor offset (Section 4.2.1)

There is no feedback measurement, so calibration no longer sweeps CLOSED → OPEN → CLOSED. Calibration also ends manual vent mode. If no limits are saved (teach mode cancelled), the vent is not moved automatically, `O`/`C` and the button refuse to move it, the LED double-blinks, and the status line shows `SERVO NOT SET UP (send A, or hold button at power-up)`.

**Teach mode** (`runTeachMode`; a calibration with no saved limits, the `A` command, or holding the button at power-up for `BOOT_HOLD_MS` = 2000 ms):

| Constant | Value | Purpose |
|----------|-------|---------|
| `TEACH_HOLD_START_MS` | 400 ms | Still pressed after this = hold (move while held) |
| `TEACH_MOVE_MS` | 40 ms | One firmware degree per this interval while held (~25°/s) |
| `TEACH_STEP_DEG` | 1° | Nudge per tap |
| `TEACH_STEP_HOLD_MS` | 250 ms | Drive time per nudge before the servo is detached |
| `DOUBLE_TAP_MS` | 500 ms | A second press within this time after a tap's release is a double-tap |
| `MIN_LIMIT_SPAN_DEG` | 10° | Minimum distance between CLOSED and OPEN |
| `BUTTON_DEBOUNCE_MS` | 30 ms | Button debounce in teach mode |
| `BOOT_HOLD_MS` | 2000 ms | Power-up hold needed to start teach mode |

1. Wait for the button to be released (it may still be down from a power-up hold), then move to 90° (mid-travel).
2. **Step 1 — CLOSED.** Each button event is classified as:
   - **Hold**: still pressed after `TEACH_HOLD_START_MS`. The servo stays attached and moves 1° every `TEACH_MOVE_MS` until release (stopping at 0° or 180°), then is detached 150 ms after release. LED solid while moving. The first hold of a step uses the step's starting direction; **each later hold reverses** the previous hold's direction (garage-door style).
   - **Tap**: released before `TEACH_HOLD_START_MS` with no second press within `DOUBLE_TAP_MS`. Nudges `TEACH_STEP_DEG` in the current direction (the last movement's direction); drives for `TEACH_STEP_HOLD_MS`, then detaches. A tap never reverses. A nudge that would leave 0–180° is skipped.
   - **Double-tap**: a tap followed by a second press within `DOUBLE_TAP_MS`; completes on the second release. Saves the current angle as this step's end; LED solid for 1 s.

   The starting direction for step 1 is toward the hardware-version default CLOSED angle (`DEFAULT_CLOSED_DEG` vs `DEFAULT_OPEN_DEG`); this is only a first guess, since servos differ.
3. **Step 2 — OPEN.** The starting direction points away from the saved CLOSED angle relative to the 90° start (CLOSED > 90° → decreasing, CLOSED < 90° → increasing; exactly 90° → opposite to the current direction). Holds, taps and double-taps work as in step 1. On a double-tap, if |OPEN − CLOSED| < `MIN_LIMIT_SPAN_DEG` the save is rejected (LED fast flash for 1.5 s) and teaching continues; otherwise both limits are saved to flash and the vent moves to CLOSED.
4. `Q` on the serial console cancels at any point; saved limits are unchanged. There is no timeout.

LED in teach mode: slow flash while setting CLOSED, double blink (then a pause) while setting OPEN, solid while moving or for 1 s after an end is saved, fast flash for 1.5 s when OPEN is too close to CLOSED.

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
