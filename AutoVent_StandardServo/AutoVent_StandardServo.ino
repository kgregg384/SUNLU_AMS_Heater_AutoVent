/*
 * SUNLU AMS Heater Auto-Vent Controller
 *
 * Automated vent control system for 3D printer filament dryers based on current monitoring.
 * Detects heater and fan operation via AC current sensing and automatically controls a
 * servo-operated vent to manage humidity and heat dissipation.
 *
 * Features:
 * - Automatic current-based heater/fan detection
 * - Servo-controlled vent (open-loop; travel limits taught with the button)
 * - Self-learning threshold calibration mode
 * - EEPROM storage for learned parameters
 * - LED status indication
 * - Button-based user interface
 * - 3-minute fan cooldown delay
 *
 * Hardware:
 * - Board: Seeed XIAO SAMD21 OR Seeed XIAO RP2040 (auto-detected)
 *   - SAMD21: 3.3V, 48MHz ARM Cortex-M0+, 256KB Flash, 32KB SRAM
 *   - RP2040: 3.3V, 133MHz Dual ARM Cortex-M0+, 2MB Flash, 264KB SRAM
 * - Current Sensor: ACS758 LCB-050B (AC current, 40mV/A sensitivity)
 * - ADC: ADS1115 16-bit I2C ADC (±4.096V range)
 * - Servo: Standard micro 9g hobby servo (3-wire; a feedback lead, if present, is unused)
 * - LED: Status indicator (active high, 220Ohm series to GND)
 * - Button: Momentary push button (active low, internal pullup)
 *
 * Pin Configuration (identical physical pins on both boards):
 * - D0: Servo PWM output
 * - D3: Button input (active low, internal pullup)
 * - D10: Status LED (active high, 220Ohm series to GND)
 * - SDA/SCL: I2C bus for ADS1115
 *
 * ADS1115 Channel Mapping:
 * - A0: ACS758 current sensor output
 * - A1: Unused (was servo position feedback before 3.0.0)
 *
 * License: MIT
 * Version: See FIRMWARE_VERSION below
 */

// Firmware Version (Semantic Versioning)
#define FIRMWARE_VERSION "3.0.0-beta.1"
#define FIRMWARE_DATE __DATE__
#define FIRMWARE_TIME __TIME__

// Hardware Version Selection
// Version 1: Servo open at 10°, closed at 170°
// Version 2: Servo open at 0°, closed at 180° (current default)
#define HARDWARE_VERSION 2

// Board detection and conditional compilation
#if defined(ARDUINO_ARCH_SAMD)
  #define BOARD_SAMD21
  #include <FlashStorage.h>  // SAMD21 EEPROM emulation
  #define MY_BOARD_NAME "SAMD21"
#elif defined(ARDUINO_ARCH_RP2040)
  #define BOARD_RP2040
  #include <EEPROM.h>  // RP2040 EEPROM emulation
  #include <hardware/gpio.h>
  #include <hardware/pwm.h>
  #define MY_BOARD_NAME "RP2040"
#else
  #error "Unsupported board! This code requires Seeed XIAO SAMD21 or RP2040"
#endif

#include <Wire.h>
#include <Adafruit_ADS1X15.h>
#include <Servo.h>
#include <math.h>

#ifdef BOARD_RP2040
  #include <Adafruit_NeoPixel.h>
#endif

// ----------------- Pin Definitions -----------------
// RP2040 requires D prefix, SAMD21 uses numeric pins
// Both boards have identical physical pinout on XIAO form factor
#ifdef BOARD_RP2040
  #define SERVO_PWM_PIN    D0   // Servo PWM output (GPIO26)
  #define LED_PIN          D10  // Status LED (GPIO3)
  #define BUTTON_PIN       D3   // Button input (GPIO29)
  // GPIO numbers for RP2040 hardware control
  #define GPIO_SERVO       26   // D0 = GPIO26
  #define GPIO_LED         3    // D10 = GPIO3
  #define GPIO_BTN         29   // D3 = GPIO29
#else  // SAMD21
  #define SERVO_PWM_PIN    0    // Servo PWM output
  #define LED_PIN          10   // Status LED
  #define BUTTON_PIN       3    // Button input
#endif

// ----------------- Constants -----------------
#define ADS_CH_CURRENT   0   // ACS758 -> ADS A0

static const float ADS_LSB_V     = 0.000125f;   // ADS1115 @ GAIN_ONE (±4.096V range)
static const float SENS_V_PER_A_MODULE     = 0.040f;  // ACS758 LCB-050B module @ 5V: 40 mV/A
static const float SENS_V_PER_A_INTEGRATED = 0.132f;  // ACS71240LLCBTR-010B3 @ 3.3V: 132 mV/A typ, +/-10A
static const uint32_t SAMPLE_MS  = 500;         // Sample for 500ms (~30 AC cycles @ 60Hz)
static const uint32_t OFFSET_MEASURE_MS = 5000; // 5 seconds to measure offset at startup
static const uint32_t ROLLING_AVG_MS = 30000;   // 30 second rolling average window
static const uint8_t MAX_SAMPLES = 60;          // Store 60 samples (30 seconds at 0.5s per sample)

// Detection thresholds - Can be learned or set manually
// These defaults will be used if no learned values are stored in EEPROM
static float HEATER_ON_THRESHOLD  = 0.200f;  // Above this = heater on (200mA)
static float HEATER_OFF_THRESHOLD = 0.120f;  // Below this = heater off (120mA)
static float FAN_ON_THRESHOLD     = 0.025f;  // Above this = fan on (25mA, above baseline ~13mA)
static float FAN_OFF_THRESHOLD    = 0.020f;  // Below this = fan off (20mA, with hysteresis)

// Simple activity detection - anything running vs completely idle
// This is what you'll likely use for actual vent control
static const float ACTIVITY_THRESHOLD    = 0.100f;  // Above this = something is running (100mA)
static const float IDLE_THRESHOLD        = 0.080f;  // Below this = completely idle (80mA)

// ----------------- ACS758 Self-Test Configuration -----------------
// The ACS758 is a ratiometric sensor: with no current flowing, a BIDIRECTIONAL
// variant parks its output at Vcc/2. At the 5V sensor supply that is ~2.500V.
// The ADS1115 runs off 3.3V, so anything it reads clamps near 3.3V regardless
// of the +/-4.096V GAIN_ONE full scale.
//
// Two boards exist: the separate ACS758 module runs on 5V (idle ~2.50V, 40 mV/A);
// the PCB with the integrated ACS71240LLCBTR-010B3 runs it on 3.3V (idle ~1.65V,
// 132 mV/A, +/-10A range). The self-test picks whichever idle point the reading
// is closer to and uses that sensor's sensitivity. Both are bidirectional, so
// they idle at Vcc/2.
//
// NOTE: if this sensor is a UNIdirectional variant the quiescent point is
// ~0.12*Vcc (~0.6V) instead, and every reading below will look like a fault.
static const float ACS_VCC_MODULE     = 5.000f;  // Separate ACS758 module
static const float ACS_VCC_INTEGRATED = 3.300f;  // ACS71240 on the main PCB
static const float ACS_VQ_TOL        = 0.350f;  // +/- window around Vq counted as healthy
static const float ACS_V_DEAD_LOW    = 0.200f;  // Below this = dead short / no signal
static const float ACS_V_RAIL_HIGH   = 3.200f;  // Above this = pinned at the ADS 3.3V rail
static const float ACS_V_IMPOSSIBLE   = 1.000f;  // |mean-Vq| beyond this cannot be a healthy sensor
static const float ACS_NOISE_MAX_V   = 0.050f;  // Idle pk-pk above this = noisy or live load
static const uint8_t ACS_TEST_SAMPLES = 64;     // Samples used for the DC/noise measurement

// Self-test verdicts, worst-first
enum AcsTestResult {
  ACS_PASS = 0,
  ACS_WARN_NOISY,
  ACS_WARN_OFF_NOMINAL,
  ACS_FAIL_BIAS,
  ACS_FAIL_LOW,
  ACS_FAIL_HIGH
};

AcsTestResult g_acsTestResult = ACS_PASS;

// Detected sensor supply and the matching sensitivity (set by the self-test)
float g_acsVcc = ACS_VCC_MODULE;
float g_sensVPerA = SENS_V_PER_A_MODULE;

// Default closed/open angles for each hardware version (full servo sweep).
// Only used for manual moves until the servo travel limits are set up.
#if HARDWARE_VERSION == 1
  static const int DEFAULT_CLOSED_DEG = 170;
  static const int DEFAULT_OPEN_DEG   = 10;
#else
  // Physical servo is reversed, so closed is the max angle
  static const int DEFAULT_CLOSED_DEG = 180;
  static const int DEFAULT_OPEN_DEG   = 0;
#endif

// Servo positions in DEGREES (hardware version dependent)
#if HARDWARE_VERSION == 1
  static int SERVO_CLOSED_DEG = 170;  // Version 1: Closed position
  static int SERVO_OPEN_DEG   = 10;   // Version 1: Open position
#else
  static int SERVO_CLOSED_DEG = 20;   // Version 2: Initial (updated during calibration)
  static int SERVO_OPEN_DEG   = 160;  // Version 2: Initial (updated during calibration)
#endif

// Last angle written to the servo (jog and teach mode start from here)
static int g_servoDeg = SERVO_CLOSED_DEG;
// False until the first move after power-up: the shaft's real position is
// unknown then, so that move can't be ramped from g_servoDeg.
static bool g_servoPosKnown = false;

// Open/close speed: one degree every SERVO_RAMP_MS_PER_DEG (10 ms = 100 deg/s)
static const uint32_t SERVO_RAMP_MS_PER_DEG = 10;

// User-set travel limits from teach or jog mode (used instead of the hardware defaults when saved)
bool g_servoLimitsSaved = false;
int g_savedClosedDeg = 0;
int g_savedOpenDeg = 0;

// Saved CLOSED and OPEN must be at least this far apart
static const int MIN_LIMIT_SPAN_DEG = 10;

// Jog mode state (serial console)
bool g_jogMode = false;
int g_jogClosedDeg = -1;   // Marked but not yet saved (-1 = not marked)
int g_jogOpenDeg = -1;

// Button teach mode settings
static const int TEACH_STEP_DEG = 1;            // One tap nudges the servo this far
static const uint32_t TEACH_STEP_HOLD_MS = 250; // Drive time per nudge before releasing the servo
static const uint32_t TEACH_HOLD_START_MS = 400;// Held longer than this = move while held
static const uint32_t TEACH_MOVE_MS = 40;       // 1 deg per 40 ms while held (~25 deg/s)
static const uint32_t DOUBLE_TAP_MS = 500;      // Second press within this = double-tap (save)
static const uint32_t BUTTON_DEBOUNCE_MS = 30;
// Declared up here so the Arduino-generated function prototypes can see them
enum WaitResult { WAIT_OK, WAIT_TIMEOUT, WAIT_CANCEL };

// ----------------- Globals -----------------
Adafruit_ADS1115 ads;
Servo servo;

// Offset tracking
float g_voltageOffset = 0.0f;

// Rolling average circular buffer
float g_currentSamples[MAX_SAMPLES];
uint8_t g_sampleIndex = 0;
uint8_t g_sampleCount = 0;
uint32_t g_lastUpdateMs = 0;
uint32_t g_lastDebugOutputMs = 0;  // Timer for debug output throttling

// Vent control state
bool g_ventOpen = false;
bool g_heaterWasOn = false;
uint32_t g_ventCloseDelayStart = 0;
bool g_ventClosePending = false;

// Manual vent control (button short press, serial O/C). Holds until the
// dryer's heater or fan state changes, then automatic control resumes.
bool g_manualOverride = false;
bool g_manualHeaterAt = false;
bool g_manualFanAt = false;
bool g_autoVentOpen = false;   // Where automatic control had the vent when manual mode began
static const uint32_t VENT_CLOSE_DELAY_MS = 180000;  // 3 minute delay before closing

// Device state detection (global so they can be reset during calibration)
bool g_fanOn = false;
bool g_heaterOn = false;
bool g_systemActive = false;

// Serial input buffer for numeric commands
char g_serialBuffer[8];
uint8_t g_serialIdx = 0;

// Calibration and LED state
bool g_calibrated = false;
uint32_t g_lastLedToggle = 0;
bool g_ledState = false;
static const uint32_t LED_FLASH_INTERVAL = 250;  // Flash every 250ms during calibration

// Built-in LED breathing effect (RP2040 only)
#ifdef BOARD_RP2040
  uint32_t g_breathingStartMs = 0;
  static const uint32_t BREATHING_PERIOD_MS = 3000;  // 3 second breathing cycle
  static const uint8_t BREATHING_MIN = 2;   // Minimum brightness (never fully off)
  static const uint8_t BREATHING_MAX = 40;  // Maximum brightness (dimmer)
  static const uint8_t NEOPIXEL_POWER_PIN = 11;  // NeoPixel power pin (must be HIGH)
  static const uint8_t NEOPIXEL_DATA_PIN = 12;   // NeoPixel data pin (GPIO12 on XIAO RP2040)
  static const uint8_t NEOPIXEL_COUNT = 1;       // One NeoPixel LED
  Adafruit_NeoPixel neopixel(NEOPIXEL_COUNT, NEOPIXEL_DATA_PIN, NEO_GRB + NEO_KHZ800);
#endif

// Button state for edge detection and long press
bool g_lastButtonState = HIGH;
uint32_t g_buttonPressStart = 0;
bool g_buttonHandled = false;
bool g_ignoreNextRelease = false;  // Flag to ignore button release after entering learning mode
static const uint32_t LONG_PRESS_MS = 2000;   // 2 second long press
static const uint32_t VLONG_PRESS_MS = 5000;  // 5 second very long press for learning mode

// System power state (standby mode)
bool g_systemOn = true;

// Learning mode state
enum LearningPhase {
  LEARN_NONE = 0,
  LEARN_BASELINE,
  LEARN_HEATER,
  LEARN_FAN_ONLY,
  LEARN_COMPLETE
};
LearningPhase g_learningPhase = LEARN_NONE;
float g_learnedBaseline = 0.0f;
float g_learnedHeater = 0.0f;
float g_learnedFanOnly = 0.0f;
uint32_t g_learningStartMs = 0;  // When measurement started (0 = in prep phase)
uint32_t g_learningPhaseEntryMs = 0;  // When phase was entered
static const uint32_t LEARNING_MEASURE_MS = 10000;  // 10 seconds per phase
static const uint32_t LEARNING_PREP_MS = 5000;  // 5 seconds prep time before auto-start

// LED patterns
enum LEDPattern {
  LED_SOLID,
  LED_FAST_FLASH,      // 100ms - learning mode active
  LED_SLOW_FLASH,      // 250ms - calibration
  LED_DOUBLE_BLINK,    // Double blink pattern
  LED_BREATHING,       // Slow breathing pattern
  LED_SUCCESS_BLINK,   // 2 quick flashes
  LED_COMPLETE_BLINK,  // 3 long flashes
  LED_MANUAL,          // 1s on / 1s off - vent under manual control
  LED_OFF
};
LEDPattern g_ledPattern = LED_SOLID;
uint32_t g_ledPatternStart = 0;

// EEPROM structure for storing learned thresholds
struct ThresholdData {
  uint32_t magic;  // Magic number to verify valid data
  float fanOnThreshold;
  float fanOffThreshold;
  float heaterOnThreshold;
  float heaterOffThreshold;
};
static const uint32_t EEPROM_MAGIC = 0xABCD1234;

// Servo travel limits, stored separately so saving them never touches the thresholds.
// HARDWARE_VERSION is part of the magic so limits saved for v1 are ignored by v2 firmware.
struct ServoLimitsData {
  uint32_t magic;
  int16_t closedDeg;
  int16_t openDeg;
};
static const uint32_t SERVO_LIMITS_MAGIC = 0x5E770000UL | HARDWARE_VERSION;
static const int SERVO_LIMITS_EEPROM_ADDR = 64;  // RP2040: after ThresholdData at 0

#ifdef BOARD_SAMD21
  FlashStorage(thresholdStorage, ThresholdData);
  FlashStorage(servoLimitsStorage, ServoLimitsData);
#endif

// ----------------- Helper Functions -----------------

#ifdef BOARD_RP2040
// Update built-in NeoPixel with smooth breathing effect (RP2040 only)
// Uses NeoPixel library for WS2812B RGB LED control
// Color changes based on heater state: RED = heater on, BLUE = heater off
void updateBuiltinLEDBreathing() {
  uint32_t now = millis();
  uint32_t elapsed = now - g_breathingStartMs;
  uint32_t phase = elapsed % BREATHING_PERIOD_MS;

  // Calculate brightness using sine wave approximation
  // Phase goes from 0 to BREATHING_PERIOD_MS
  float t = (float)phase / (float)BREATHING_PERIOD_MS;  // 0.0 to 1.0

  // Use sine wave: sin(2*PI*t) ranges from -1 to 1
  // Convert to 0 to 1: (sin(2*PI*t) + 1) / 2
  float angle = t * 2.0f * 3.14159f;
  float brightness = (sin(angle) + 1.0f) / 2.0f;

  // Map to brightness range with minimum brightness
  uint8_t brightnessValue = BREATHING_MIN + (uint8_t)(brightness * (BREATHING_MAX - BREATHING_MIN));

  // Seeed XIAO RP2040: NeoPixel on pin 12 (data), pin 11 (power)
  // Color based on heater state: RED = heater on, BLUE = heater off
  if (g_heaterOn) {
    // Red when heater is on
    neopixel.setPixelColor(0, neopixel.Color(brightnessValue, 0, 0));
  } else {
    // Blue when heater is off
    neopixel.setPixelColor(0, neopixel.Color(0, 0, brightnessValue));
  }
  neopixel.show();
}
#endif

// LED pattern handler - call this frequently from loop()
void updateLEDPattern() {
  uint32_t now = millis();
  uint32_t elapsed = now - g_ledPatternStart;

  switch (g_ledPattern) {
    case LED_SOLID:
      digitalWrite(LED_PIN, HIGH);
      #ifdef BOARD_SAMD21
        digitalWrite(LED_BUILTIN, HIGH);
      #endif
      break;

    case LED_FAST_FLASH:  // 100ms on/off for learning mode
      if (now - g_lastLedToggle >= 100) {
        g_ledState = !g_ledState;
        digitalWrite(LED_PIN, g_ledState);
        #ifdef BOARD_SAMD21
          digitalWrite(LED_BUILTIN, g_ledState);
        #endif
        g_lastLedToggle = now;
      }
      break;

    case LED_SLOW_FLASH:  // 250ms on/off for calibration
      if (now - g_lastLedToggle >= 250) {
        g_ledState = !g_ledState;
        digitalWrite(LED_PIN, g_ledState);
        #ifdef BOARD_SAMD21
          digitalWrite(LED_BUILTIN, g_ledState);
        #endif
        g_lastLedToggle = now;
      }
      break;

    case LED_DOUBLE_BLINK:  // Double blink every 2 seconds
      if (elapsed < 150) {
        digitalWrite(LED_PIN, HIGH);
        #ifdef BOARD_SAMD21
          digitalWrite(LED_BUILTIN, HIGH);
        #endif
      } else if (elapsed < 300) {
        digitalWrite(LED_PIN, LOW);
        #ifdef BOARD_SAMD21
          digitalWrite(LED_BUILTIN, LOW);
        #endif
      } else if (elapsed < 450) {
        digitalWrite(LED_PIN, HIGH);
        #ifdef BOARD_SAMD21
          digitalWrite(LED_BUILTIN, HIGH);
        #endif
      } else if (elapsed < 2000) {
        digitalWrite(LED_PIN, LOW);
        #ifdef BOARD_SAMD21
          digitalWrite(LED_BUILTIN, LOW);
        #endif
      } else {
        g_ledPatternStart = now;
      }
      break;

    case LED_MANUAL:  // 1s on / 1s off
      digitalWrite(LED_PIN, (elapsed % 2000) < 1000 ? HIGH : LOW);
      #ifdef BOARD_SAMD21
        digitalWrite(LED_BUILTIN, (elapsed % 2000) < 1000 ? HIGH : LOW);
      #endif
      break;

    case LED_BREATHING:  // Slow breathing pattern using PWM
      {
        // Simple approximation using on/off timing
        uint32_t cycle = elapsed % 2000;
        if (cycle < 1000) {
          // Fade in - use simple threshold
          digitalWrite(LED_PIN, cycle > 500 ? HIGH : (cycle % 100 < 50 ? HIGH : LOW));
          #ifdef BOARD_SAMD21
            digitalWrite(LED_BUILTIN, cycle > 500 ? HIGH : (cycle % 100 < 50 ? HIGH : LOW));
          #endif
        } else {
          // Fade out
          uint32_t fadeOut = cycle - 1000;
          digitalWrite(LED_PIN, fadeOut < 500 ? HIGH : (fadeOut % 100 < 50 ? HIGH : LOW));
          #ifdef BOARD_SAMD21
            digitalWrite(LED_BUILTIN, fadeOut < 500 ? HIGH : (fadeOut % 100 < 50 ? HIGH : LOW));
          #endif
        }
      }
      break;

    case LED_SUCCESS_BLINK:  // 2 quick flashes then return to solid
      if (elapsed < 150) {
        digitalWrite(LED_PIN, HIGH);
        #ifdef BOARD_SAMD21
          digitalWrite(LED_BUILTIN, HIGH);
        #endif
      } else if (elapsed < 300) {
        digitalWrite(LED_PIN, LOW);
        #ifdef BOARD_SAMD21
          digitalWrite(LED_BUILTIN, LOW);
        #endif
      } else if (elapsed < 450) {
        digitalWrite(LED_PIN, HIGH);
        #ifdef BOARD_SAMD21
          digitalWrite(LED_BUILTIN, HIGH);
        #endif
      } else if (elapsed < 600) {
        digitalWrite(LED_PIN, LOW);
        #ifdef BOARD_SAMD21
          digitalWrite(LED_BUILTIN, LOW);
        #endif
      } else {
        g_ledPattern = LED_SOLID;
      }
      break;

    case LED_COMPLETE_BLINK:  // 3 long flashes then return to solid
      if (elapsed < 500) {
        digitalWrite(LED_PIN, HIGH);
        #ifdef BOARD_SAMD21
          digitalWrite(LED_BUILTIN, HIGH);
        #endif
      } else if (elapsed < 1000) {
        digitalWrite(LED_PIN, LOW);
        #ifdef BOARD_SAMD21
          digitalWrite(LED_BUILTIN, LOW);
        #endif
      } else if (elapsed < 1500) {
        digitalWrite(LED_PIN, HIGH);
        #ifdef BOARD_SAMD21
          digitalWrite(LED_BUILTIN, HIGH);
        #endif
      } else if (elapsed < 2000) {
        digitalWrite(LED_PIN, LOW);
        #ifdef BOARD_SAMD21
          digitalWrite(LED_BUILTIN, LOW);
        #endif
      } else if (elapsed < 2500) {
        digitalWrite(LED_PIN, HIGH);
        #ifdef BOARD_SAMD21
          digitalWrite(LED_BUILTIN, HIGH);
        #endif
      } else if (elapsed < 3000) {
        digitalWrite(LED_PIN, LOW);
        #ifdef BOARD_SAMD21
          digitalWrite(LED_BUILTIN, LOW);
        #endif
      } else {
        g_ledPattern = LED_SOLID;
      }
      break;

    case LED_OFF:
      digitalWrite(LED_PIN, LOW);
      #ifdef BOARD_SAMD21
        digitalWrite(LED_BUILTIN, LOW);
      #endif
      break;
  }
}

// Set LED pattern
void setLEDPattern(LEDPattern pattern) {
  g_ledPattern = pattern;
  g_ledPatternStart = millis();
  g_lastLedToggle = millis();
}

// Delay while flashing LED (for calibration)
void delayWithFlashing(uint32_t ms) {
  uint32_t start = millis();
  while (millis() - start < ms) {
    if (millis() - g_lastLedToggle >= LED_FLASH_INTERVAL) {
      g_ledState = !g_ledState;
      digitalWrite(LED_PIN, g_ledState);
      g_lastLedToggle = millis();
    }
  }
}

inline float readVolts(uint8_t ch) {
  int16_t raw = ads.readADC_SingleEnded(ch);
  return raw * ADS_LSB_V;
}

// Measure RMS current over a time period using Welford's online algorithm
float measureIrmsOver(uint32_t ms) {
  uint32_t t0 = millis();
  double mean = 0.0, M2 = 0.0;
  uint32_t n = 0;

  while ((millis() - t0) < ms) {
    float v = readVolts(ADS_CH_CURRENT) - g_voltageOffset;  // Apply offset correction
    n++;
    double d  = v - mean;
    mean     += d / n;
    double d2 = v - mean;
    M2       += d * d2;
  }

  if (n < 2) return 0.0f;

  double var = M2 / (n - 1);
  double vrms_ac = sqrt(fmax(0.0, var));

  return (float)(vrms_ac / g_sensVPerA);
}

// Calculate voltage offset by averaging readings over a period
float calculateOffset(uint32_t ms) {
  uint32_t t0 = millis();
  double sum = 0.0;
  uint32_t n = 0;

  Serial.println(F("Measuring voltage offset (ensure no load on ACS758)..."));

  while ((millis() - t0) < ms) {
    float v = readVolts(ADS_CH_CURRENT);
    sum += v;
    n++;

    // Flash LED during offset measurement
    if (millis() - g_lastLedToggle >= LED_FLASH_INTERVAL) {
      g_ledState = !g_ledState;
      digitalWrite(LED_PIN, g_ledState);
      g_lastLedToggle = millis();
    }

    // Print progress every 500ms
    if (n % 50 == 0) {
      Serial.print(F("."));
    }
  }

  Serial.println();

  if (n == 0) return 0.0f;

  float offset = (float)(sum / n);
  Serial.print(F("Offset calculated: "));
  Serial.print(offset, 6);
  Serial.print(F("V from "));
  Serial.print(n);
  Serial.println(F(" samples"));

  return offset;
}

// ----------------- ACS758 / PCB Connectivity Self-Test -----------------
//
// Checks that the current sensor is actually wired to ADS1115 A0 and alive,
// without needing any load current. Two checks:
//
//   1. DC bias    - an idle bidirectional ACS758 sits at Vcc/2 (~2.5V). Near 0V
//                   means no signal (unpowered sensor, open VOUT trace, or VOUT
//                   shorted to GND). Near the 3.3V rail means VOUT is shorted
//                   high or the ADS input is clamping. With the sensor unplugged,
//                   C4 has nothing to charge it and A0 sits near 0V, tripping
//                   ACS_FAIL_LOW.
//   2. Noise floor- a healthy idle sensor is quiet (a few mV pk-pk). A large
//                   spread means either real load current (dryer powered on) or
//                   a floating/noise-coupled input.
//
// (Before 3.0.0 there was also a "mux drag" check that used the servo feedback
// on A1 as a reference voltage. A1 is unused now that the servo has no
// feedback lead, and that check could never trip on this PCB anyway because C4
// holds A0 at low impedance, so it was removed.)
//
// PCB CONTEXT (from AutoVent_KiCad/SAMD21 Schematic.kicad_sch):
//   J4 "ACS_Conn" = UNKEYED 1x03 2.54mm header - pin1 +5V, pin2 GND, pin3 VOUT
//   VOUT -> R5 (1k series) -> A0 -> C4 (.1uF to GND) -> J3 ADS1115 breakout
//   R5 limits back-drive into the ADC to ~1.4mA if J4 is reversed.
//
AcsTestResult runAcsSelfTest(bool verbose) {
  if (verbose) {
    Serial.println(F("\n--- ACS758 CONNECTIVITY SELF-TEST ---"));
  }

  // --- DC bias and noise floor on A0 ---
  double sum = 0.0;
  float vMin = 1e6f, vMax = -1e6f;
  for (uint8_t i = 0; i < ACS_TEST_SAMPLES; i++) {
    float v = readVolts(ADS_CH_CURRENT);
    sum += v;
    if (v < vMin) vMin = v;
    if (v > vMax) vMax = v;
  }
  float vMean = (float)(sum / ACS_TEST_SAMPLES);
  float vPkPk = vMax - vMin;

  // --- Which board: sensor on 3.3V or 5V? Pick the closer idle point ---
  if (vMean >= ACS_V_DEAD_LOW && vMean <= ACS_V_RAIL_HIGH) {
    g_acsVcc = (fabsf(vMean - ACS_VCC_INTEGRATED * 0.5f) < fabsf(vMean - ACS_VCC_MODULE * 0.5f))
               ? ACS_VCC_INTEGRATED : ACS_VCC_MODULE;
    g_sensVPerA = (g_acsVcc == ACS_VCC_INTEGRATED) ? SENS_V_PER_A_INTEGRATED
                                                   : SENS_V_PER_A_MODULE;
  }
  const float vq = g_acsVcc * 0.5f;  // Expected idle output (bidirectional)

  // --- Verdict, worst fault wins ---
  AcsTestResult result;
  if (vMean < ACS_V_DEAD_LOW) {
    result = ACS_FAIL_LOW;
  } else if (vMean > ACS_V_RAIL_HIGH) {
    result = ACS_FAIL_HIGH;
  } else if (fabsf(vMean - vq) > ACS_V_IMPOSSIBLE) {
    // The dryer is an AC load, so its current averages to zero over many cycles
    // and does NOT move the DC mean. A mean this far from Vq is a wiring fault,
    // not a measurement - it is safe to call this a hard failure.
    result = ACS_FAIL_BIAS;
  } else if (fabsf(vMean - vq) > ACS_VQ_TOL) {
    result = ACS_WARN_OFF_NOMINAL;
  } else if (vPkPk > ACS_NOISE_MAX_V) {
    result = ACS_WARN_NOISY;
  } else {
    result = ACS_PASS;
  }

  if (verbose) {
    Serial.print(F("  A0 idle bias : "));
    Serial.print(vMean, 4);
    Serial.print(F("V (expect "));
    Serial.print(vq, 3);
    Serial.print(F("V +/- "));
    Serial.print(ACS_VQ_TOL, 2);
    Serial.println(F("V)"));

    Serial.print(F("  Sensor supply: "));
    Serial.print(g_acsVcc, 1);
    Serial.print(g_acsVcc < 4.0f ? F("V (integrated ACS71240)") : F("V (separate ACS758 module)"));
    Serial.print(F(", implied "));
    Serial.print(vMean * 2.0f, 3);
    Serial.print(F("V, "));
    Serial.print(g_sensVPerA * 1000.0f, 1);
    Serial.println(F(" mV/A"));

    Serial.print(F("  Noise pk-pk  : "));
    Serial.print(vPkPk * 1000.0f, 1);
    Serial.print(F("mV  (min "));
    Serial.print(vMin, 4);
    Serial.print(F("V / max "));
    Serial.print(vMax, 4);
    Serial.println(F("V)"));

    Serial.print(F("  RESULT       : "));
    switch (result) {
      case ACS_PASS:
        Serial.println(F("PASS - sensor connected and idle"));
        break;
      case ACS_WARN_NOISY:
        Serial.println(F("WARN - reading is noisy"));
        Serial.println(F("    Expected if the dryer is powered ON right now."));
        Serial.println(F("    If the dryer is OFF, suspect a long/unshielded VOUT"));
        Serial.println(F("    run, a missing filter cap, or ground-loop coupling."));
        break;
      case ACS_WARN_OFF_NOMINAL:
        Serial.println(F("WARN - bias present but off-nominal"));
        Serial.println(F("    Sensor is connected, but not parked where expected."));
        Serial.println(F("    Check: sensor supply sagging, a divider on VOUT, DC"));
        Serial.println(F("    through the sense conductor, or a UNIdirectional part."));
        break;
      case ACS_FAIL_LOW:
        Serial.println(F("FAIL - A0 is at/near 0V"));
        Serial.println(F("    No signal reaching the ADC. Check: ACS758 supply,"));
        Serial.println(F("    sensor GND, VOUT shorted to GND, or a solder bridge."));
        break;
      case ACS_FAIL_BIAS:
        Serial.println(F("FAIL - bias present but impossible for a healthy sensor"));
        Serial.println(F("    An AC load cannot shift the DC mean, so this is a"));
        Serial.println(F("    wiring fault. SUSPECT #1: J4 plugged in BACKWARDS."));
        Serial.println(F("    J4 is an unkeyed 3-pin header: 1=+5V 2=GND 3=VOUT."));
        break;
      case ACS_FAIL_HIGH:
        Serial.println(F("FAIL - A0 is pinned at the 3.3V rail"));
        Serial.println(F("    SUSPECT #1: J4 plugged in BACKWARDS. Reversing an"));
        Serial.println(F("    unkeyed 3-pin header swaps +5V (pin1) with VOUT"));
        Serial.println(F("    (pin3), leaving GND on pin2. That un-powers the"));
        Serial.println(F("    ACS758 and drives +5V into its output pin, which"));
        Serial.println(F("    back-feeds A0 through the dead chip. UNPLUG NOW -"));
        Serial.println(F("    R5 protects the ADC, but nothing protects the"));
        Serial.println(F("    sensor from +5V on its VOUT pin."));
        Serial.println(F("    Otherwise: VOUT shorted to a rail, or overcurrent."));
        break;
    }
    Serial.println(F("-------------------------------------\n"));
  }

  return result;
}

// Add sample to rolling average buffer
void addSampleToRollingAvg(float current) {
  g_currentSamples[g_sampleIndex] = current;
  g_sampleIndex = (g_sampleIndex + 1) % MAX_SAMPLES;
  if (g_sampleCount < MAX_SAMPLES) {
    g_sampleCount++;
  }
}

// Calculate rolling average from buffer
float getRollingAverage() {
  if (g_sampleCount == 0) return 0.0f;

  double sum = 0.0;
  for (uint8_t i = 0; i < g_sampleCount; i++) {
    sum += g_currentSamples[i];
  }

  return (float)(sum / g_sampleCount);
}

// Move servo to position (degrees) and detach
void moveServo(int degrees) {
  if (!g_servoPosKnown) g_servoDeg = degrees;  // Unknown start: go straight there
  servo.write(g_servoDeg);  // Resume from the last position (no jump on attach)
  if (!servo.attached()) {
    servo.attach(SERVO_PWM_PIN);
    delay(50);
  }

  // Ramp one degree at a time so the vent moves slowly
  int dir = (degrees > g_servoDeg) ? 1 : -1;
  while (g_servoDeg != degrees) {
    g_servoDeg += dir;
    servo.write(g_servoDeg);
    delay(SERVO_RAMP_MS_PER_DEG);
  }
  servo.write(degrees);
  g_servoDeg = degrees;
  g_servoPosKnown = true;
  Serial.print(F("Servo moved to "));
  Serial.print(degrees);
  Serial.println(F(" degrees"));

  delay(500);  // Allow servo to reach position
  servo.detach();
  Serial.println(F("Servo detached"));
}

// Close vent
void closeVent() {
  if (!g_servoLimitsSaved) {
    printServoSetupNotice();
    return;
  }
  Serial.println(F("CLOSING VENT"));
  moveServo(SERVO_CLOSED_DEG);
}

// Open vent
void openVent() {
  if (!g_servoLimitsSaved) {
    printServoSetupNotice();
    return;
  }
  Serial.println(F("OPENING VENT"));
  moveServo(SERVO_OPEN_DEG);
}

// Set SERVO_CLOSED_DEG / SERVO_OPEN_DEG from the jog-mode limits if saved,
// otherwise from the hardware-version defaults (full sweep)
void applyServoLimits() {
  if (g_servoLimitsSaved) {
    SERVO_CLOSED_DEG = g_savedClosedDeg;
    SERVO_OPEN_DEG = g_savedOpenDeg;
    Serial.println(F("  Using saved travel limits"));
  } else {
    SERVO_CLOSED_DEG = DEFAULT_CLOSED_DEG;
    SERVO_OPEN_DEG = DEFAULT_OPEN_DEG;
    Serial.print(F("  Hardware Version "));
    Serial.print(HARDWARE_VERSION);
    Serial.println(F(" default limits"));
  }
  Serial.print(F("  CLOSED position: "));
  Serial.print(SERVO_CLOSED_DEG);
  Serial.println(F(" deg"));
  Serial.print(F("  OPEN position: "));
  Serial.print(SERVO_OPEN_DEG);
  Serial.println(F(" deg"));
}

void printServoSetupNotice() {
  Serial.println(F("\n*** SERVO NOT SET UP - vent will not move automatically ***"));
  Serial.println(F("*** Send 'A' to teach the ends with the button, or 'J' to jog ***\n"));
}

// Leave manual vent control (automatic control decides from here on)
void clearManualOverride() {
  g_manualOverride = false;
}

// Manually open or close the vent (button short press, serial O/C).
// It stays there until the dryer's heater or fan state changes.
void setManualVent(bool open) {
  if (!g_servoLimitsSaved) {
    printServoSetupNotice();
    return;
  }
  if (!g_systemOn) {
    Serial.println(F("In standby - hold the button 2 s (or send S) to wake first."));
    return;
  }
  if (g_learningPhase != LEARN_NONE) {
    Serial.println(F("Finish learning mode first."));
    return;
  }

  if (!g_manualOverride) {
    g_autoVentOpen = g_ventOpen;  // Remember where automatic control had it
  }

  if (open) openVent();
  else closeVent();
  g_ventOpen = open;

  // Putting the vent back where automatic control had it ends manual mode
  if (g_manualOverride && open == g_autoVentOpen) {
    clearManualOverride();
    setLEDPattern(LED_SOLID);
    Serial.println(F("Vent back where automatic control had it - automatic control resumed"));
    return;
  }

  // (A pending cooldown close keeps its timer; it's skipped while manual.)
  g_manualOverride = true;
  g_manualHeaterAt = g_heaterOn;
  g_manualFanAt = g_fanOn;
  setLEDPattern(LED_MANUAL);
  Serial.println(F("MANUAL - vent stays put until the dryer's heater or fan turns on or off"));
}

// Run full calibration (servo + current offset)
// Called at startup and when waking from standby
void runFullCalibration() {
  g_calibrated = false;  // Mark as not calibrated
  clearManualOverride();

  Serial.println(F("\n========================================"));
  Serial.println(F("FULL CALIBRATION STARTING"));
  Serial.println(F("========================================"));

  // === SERVO ===
  // The servo has no position feedback, so there is nothing to measure here.
  // Without saved limits, teach them with the button first.
  Serial.println(F("\n--- SERVO ---"));
  if (!g_servoLimitsSaved) {
    Serial.println(F("No saved servo limits"));
    runTeachMode();
  }
  setLEDPattern(LED_SLOW_FLASH);  // Flash LED during calibration
  applyServoLimits();
  if (g_servoLimitsSaved) {
    moveServo(SERVO_CLOSED_DEG);  // Start from a known position: closed
  } else {
    printServoSetupNotice();
  }

  // === CURRENT OFFSET CALIBRATION ===
  Serial.println(F("\n--- CURRENT OFFSET CALIBRATION ---"));
  Serial.println(F("IMPORTANT: Ensure dryer is OFF"));
  delayWithFlashing(1000);

  g_voltageOffset = calculateOffset(OFFSET_MEASURE_MS);

  // Clear rolling average buffer to remove any stale data
  g_sampleIndex = 0;
  g_sampleCount = 0;
  for (uint8_t i = 0; i < MAX_SAMPLES; i++) {
    g_currentSamples[i] = 0.0f;
  }

  // Mark calibration complete - LED stays solid, vent is closed
  g_calibrated = true;
  g_ventOpen = false;
  g_ventClosePending = false;
  g_heaterWasOn = false;  // Reset heater state tracking
  g_systemOn = true;

  // Reset all device state detection flags (assume everything OFF after calibration)
  g_fanOn = false;
  g_heaterOn = false;
  g_systemActive = false;

  // Solid when ready; double blink means the servo still needs setting up
  setLEDPattern(g_servoLimitsSaved ? LED_SOLID : LED_DOUBLE_BLINK);

  // Allow sensor to settle after calibration
  Serial.println(F("\nAllowing sensor to settle (3 seconds)..."));
  delay(3000);

  Serial.println(F("\n========================================"));
  Serial.println(F("CALIBRATION COMPLETE - System Ready"));
  Serial.println(F("========================================\n"));
}

// Enter standby mode - close vent, turn off LED, stop monitoring
void enterStandbyMode() {
  clearManualOverride();
  Serial.println(F("\n========================================"));
  Serial.println(F("ENTERING STANDBY MODE"));
  Serial.println(F("========================================"));

  // Close the vent (only if set up - an unset servo is never driven)
  if (g_servoLimitsSaved) {
    closeVent();
  }
  g_ventOpen = false;
  g_ventClosePending = false;

  // Turn off LED
  setLEDPattern(LED_OFF);

  // Set system off
  g_systemOn = false;

  Serial.println(F("System is now in STANDBY"));
  Serial.println(F("Long press button to wake up"));
  Serial.println(F("========================================\n"));
}

// Load thresholds from EEPROM
bool loadThresholdsFromEEPROM() {
  ThresholdData data;

  #ifdef BOARD_SAMD21
    data = thresholdStorage.read();
  #else  // RP2040
    EEPROM.begin(512);  // Initialize EEPROM with 512 bytes
    EEPROM.get(0, data);
  #endif

  if (data.magic == EEPROM_MAGIC) {
    FAN_ON_THRESHOLD = data.fanOnThreshold;
    FAN_OFF_THRESHOLD = data.fanOffThreshold;
    HEATER_ON_THRESHOLD = data.heaterOnThreshold;
    HEATER_OFF_THRESHOLD = data.heaterOffThreshold;

    Serial.println(F("\n=== Loaded thresholds from EEPROM ==="));
    Serial.print(F("  Fan ON:  ")); Serial.print(FAN_ON_THRESHOLD, 4); Serial.println(F("A"));
    Serial.print(F("  Fan OFF: ")); Serial.print(FAN_OFF_THRESHOLD, 4); Serial.println(F("A"));
    Serial.print(F("  Heat ON: ")); Serial.print(HEATER_ON_THRESHOLD, 4); Serial.println(F("A"));
    Serial.print(F("  Heat OFF:")); Serial.print(HEATER_OFF_THRESHOLD, 4); Serial.println(F("A"));
    Serial.println(F("=======================================\n"));
    return true;
  }

  Serial.println(F("No learned thresholds found, using defaults"));
  return false;
}

// Save thresholds to EEPROM
void saveThresholdsToEEPROM() {
  ThresholdData data;
  data.magic = EEPROM_MAGIC;
  data.fanOnThreshold = FAN_ON_THRESHOLD;
  data.fanOffThreshold = FAN_OFF_THRESHOLD;
  data.heaterOnThreshold = HEATER_ON_THRESHOLD;
  data.heaterOffThreshold = HEATER_OFF_THRESHOLD;

  #ifdef BOARD_SAMD21
    thresholdStorage.write(data);
  #else  // RP2040
    EEPROM.put(0, data);
    EEPROM.commit();  // RP2040 requires explicit commit
  #endif

  Serial.println(F("\n=== Saved thresholds to EEPROM ==="));
  Serial.print(F("  Fan ON:  ")); Serial.print(FAN_ON_THRESHOLD, 4); Serial.println(F("A"));
  Serial.print(F("  Fan OFF: ")); Serial.print(FAN_OFF_THRESHOLD, 4); Serial.println(F("A"));
  Serial.print(F("  Heat ON: ")); Serial.print(HEATER_ON_THRESHOLD, 4); Serial.println(F("A"));
  Serial.print(F("  Heat OFF:")); Serial.print(HEATER_OFF_THRESHOLD, 4); Serial.println(F("A"));
  Serial.println(F("===================================\n"));
}

// Load servo travel limits saved from jog mode
bool loadServoLimitsFromEEPROM() {
  ServoLimitsData data;

  #ifdef BOARD_SAMD21
    data = servoLimitsStorage.read();
  #else  // RP2040
    EEPROM.begin(512);  // Safe to call again; re-reads the same flash sector
    EEPROM.get(SERVO_LIMITS_EEPROM_ADDR, data);
  #endif

  if (data.magic == SERVO_LIMITS_MAGIC &&
      data.closedDeg >= 0 && data.closedDeg <= 180 &&
      data.openDeg >= 0 && data.openDeg <= 180 &&
      data.closedDeg != data.openDeg) {
    g_servoLimitsSaved = true;
    g_savedClosedDeg = data.closedDeg;
    g_savedOpenDeg = data.openDeg;
    Serial.print(F("Loaded servo limits: CLOSED "));
    Serial.print(g_savedClosedDeg);
    Serial.print(F(" deg, OPEN "));
    Serial.print(g_savedOpenDeg);
    Serial.println(F(" deg"));
    return true;
  }

  g_servoLimitsSaved = false;
  Serial.println(F("No saved servo limits, using hardware defaults"));
  return false;
}

// Save servo travel limits (or clear them when valid == false)
void saveServoLimitsToEEPROM(bool valid) {
  ServoLimitsData data;
  data.magic = valid ? SERVO_LIMITS_MAGIC : 0;
  data.closedDeg = valid ? g_savedClosedDeg : 0;
  data.openDeg = valid ? g_savedOpenDeg : 0;

  #ifdef BOARD_SAMD21
    servoLimitsStorage.write(data);
  #else  // RP2040
    EEPROM.begin(512);
    EEPROM.put(SERVO_LIMITS_EEPROM_ADDR, data);
    EEPROM.commit();
  #endif

  g_servoLimitsSaved = valid;
}

// ----------------- Servo Stepping -----------------

// Step-move the servo to an angle, hold it there for holdMs, then release it.
// Releasing (no more pulses) means a step past the vent's stop does not leave
// the servo pushing against it - on typical analog servos, which stop driving
// when the pulses stop. Some digital servos hold their last position instead.
void stepServoTo(int deg, uint32_t holdMs) {
  if (deg < 0) deg = 0;
  if (deg > 180) deg = 180;
  // Both Servo libraries (RP2040 and SAMD) keep the last written value and
  // output it on attach, so writing first avoids a pulse at the old angle.
  servo.write(deg);
  if (!servo.attached()) {
    servo.attach(SERVO_PWM_PIN);
  }
  servo.write(deg);
  g_servoDeg = deg;
  g_servoPosKnown = true;
  delay(holdMs);
  servo.detach();
}

// ----------------- Jog Mode -----------------
// Lets the user step the servo from the serial console and mark each end
// of the vent's travel. Same result as button teach mode.

void printJogHelp() {
  Serial.println(F("Jog commands:"));
  Serial.println(F("  + / -    Step 1 degree"));
  Serial.println(F("  > / <    Step 5 degrees"));
  Serial.println(F("  0-180    Go to angle (then Enter)"));
  Serial.println(F("  C        Mark current angle as CLOSED limit"));
  Serial.println(F("  O        Mark current angle as OPEN limit"));
  Serial.println(F("  W        Write (save) marked limits and exit"));
  Serial.println(F("  Q        Quit without saving"));
  Serial.println(F("  D        Delete saved limits and exit"));
  Serial.println(F("  H        Show this help"));
  Serial.println(F("Step toward each end until the vent is where you want it, then mark it."));
  Serial.println(F("If the vent stops moving, you are at its stop - step back until it moves again."));
}

void enterJogMode() {
  if (g_learningPhase != LEARN_NONE) {
    Serial.println(F("Finish learning mode before jogging."));
    return;
  }
  if (!g_systemOn) {
    Serial.println(F("Wake from standby before jogging."));
    return;
  }

  g_jogMode = true;
  g_jogClosedDeg = -1;
  g_jogOpenDeg = -1;
  setLEDPattern(LED_FAST_FLASH);

  Serial.println(F("\n========================================"));
  Serial.println(F("JOG MODE - automatic vent control paused"));
  Serial.println(F("========================================"));
  Serial.print(F("Current limits: CLOSED "));
  Serial.print(SERVO_CLOSED_DEG);
  Serial.print(F(" deg, OPEN "));
  Serial.print(SERVO_OPEN_DEG);
  Serial.println(g_servoLimitsSaved ? F(" deg (saved)") : F(" deg (defaults)"));
  printJogHelp();

  // Start from mid-travel, which is inside the vent's travel on every unit so far
  Serial.println(F("Moving to 90 deg (mid-travel) to start..."));
  stepServoTo(90, 800);
  Serial.println(F("Jog: 90 deg"));
}

// Move to an absolute angle in jog mode
void jogTo(int deg) {
  if (deg < 0) deg = 0;
  if (deg > 180) deg = 180;
  int delta = deg - g_servoDeg;
  if (delta == 0) {
    Serial.println(F("Jog: already at end of servo range"));
    return;
  }

  stepServoTo(deg, min(150 + 8 * abs(delta), 1500));  // Small steps settle quickly
  Serial.print(F("Jog: "));
  Serial.print(deg);
  Serial.println(F(" deg"));
}

void markJogLimit(bool closed) {
  if (closed) g_jogClosedDeg = g_servoDeg;
  else g_jogOpenDeg = g_servoDeg;
  Serial.print(closed ? F("CLOSED") : F("OPEN"));
  Serial.print(F(" limit marked at "));
  Serial.print(g_servoDeg);
  Serial.println(F(" deg (not saved yet - W to save)"));
}

// Leave jog mode and park the vent at whichever closed limit is now active
void exitJogMode() {
  g_jogMode = false;
  applyServoLimits();
  if (g_servoLimitsSaved) {
    moveServo(SERVO_CLOSED_DEG);
  } else {
    servo.detach();
    printServoSetupNotice();
  }
  g_ventOpen = false;
  g_ventClosePending = false;
  setLEDPattern(g_servoLimitsSaved ? LED_SOLID : LED_DOUBLE_BLINK);
  Serial.println(F("Jog mode ended - automatic vent control resumed\n"));
}

void saveJogLimitsAndExit() {
  if (g_jogClosedDeg < 0 || g_jogOpenDeg < 0) {
    Serial.println(F("Mark both CLOSED (C) and OPEN (O) before saving."));
    return;
  }
  if (abs(g_jogOpenDeg - g_jogClosedDeg) < MIN_LIMIT_SPAN_DEG) {
    Serial.println(F("CLOSED and OPEN must be at least 10 degrees apart."));
    return;
  }

  g_savedClosedDeg = g_jogClosedDeg;
  g_savedOpenDeg = g_jogOpenDeg;
  saveServoLimitsToEEPROM(true);
  Serial.print(F("\nSaved servo limits: CLOSED "));
  Serial.print(g_savedClosedDeg);
  Serial.print(F(" deg, OPEN "));
  Serial.print(g_savedOpenDeg);
  Serial.println(F(" deg"));
  exitJogMode();
}

void handleJogCommand(char ch) {
  switch (ch) {
    case '+': case '=': jogTo(g_servoDeg + 1); break;
    case '-': case '_': jogTo(g_servoDeg - 1); break;
    case '>': case '.': jogTo(g_servoDeg + 5); break;
    case '<': case ',': jogTo(g_servoDeg - 5); break;
    case 'C': case 'c': markJogLimit(true); break;
    case 'O': case 'o': markJogLimit(false); break;
    case 'W': case 'w': saveJogLimitsAndExit(); break;
    case 'Q': case 'q':
      Serial.println(F("\nJog cancelled - limits unchanged"));
      exitJogMode();
      break;
    case 'D': case 'd':
      saveServoLimitsToEEPROM(false);
      Serial.println(F("\nSaved limits deleted - using hardware defaults"));
      exitJogMode();
      break;
    case 'H': case 'h': case '?': printJogHelp(); break;
    default: break;  // Ignore stray characters (spaces, etc.)
  }
}

// ----------------- Button Teach Mode -----------------
// Sets the vent's CLOSED and OPEN ends with the button, no console needed.
//   Hold        - the vent moves while the button is held and stops on release.
//                 The first hold in a step goes the expected way; each later
//                 hold reverses (like a garage door), so a wrong direction is
//                 fixed by letting go and holding again.
//   Tap         - nudge TEACH_STEP_DEG the same way as the last movement
//   Double-tap  - save this end (CLOSED first, then OPEN)
// The OPEN step's first hold heads away from where CLOSED was saved
// (relative to the 90 deg start point). Sending Q on the serial console cancels without changing the
// saved limits.
//
// LED while teaching:
//   Slow flash   - setting the CLOSED end
//   Double blink - setting the OPEN end
//   Solid        - vent moving, or an end was just saved
//   Fast flash   - OPEN too close to CLOSED, not saved

// Wait until the button has settled in the wanted state (pressed or released).
// Keeps the LED pattern running. timeoutMs = 0 waits forever.
static WaitResult waitForButton(bool pressed, uint32_t timeoutMs) {
  uint32_t start = millis();
  bool last = (digitalRead(BUTTON_PIN) == LOW);
  uint32_t stableSince = millis();
  while (true) {
    updateLEDPattern();

    while (Serial.available()) {
      char ch = Serial.read();
      if (ch == 'Q' || ch == 'q') return WAIT_CANCEL;
    }

    bool down = (digitalRead(BUTTON_PIN) == LOW);
    if (down != last) {
      last = down;
      stableSince = millis();
    }
    if (last == pressed && millis() - stableSince >= BUTTON_DEBOUNCE_MS) return WAIT_OK;
    if (timeoutMs > 0 && millis() - start >= timeoutMs) return WAIT_TIMEOUT;
    delay(1);
  }
}

static void setTeachLED(bool settingOpen) {
  setLEDPattern(settingOpen ? LED_DOUBLE_BLINK : LED_SLOW_FLASH);
}

static void printTeachPosition(bool settingOpen) {
  Serial.print(F("Teach "));
  Serial.print(settingOpen ? F("OPEN") : F("CLOSED"));
  Serial.print(F(": "));
  Serial.print(g_servoDeg);
  Serial.println(F(" deg"));
}

// Show a solid LED for ms (confirmation)
static void teachConfirmLED(uint32_t ms) {
  setLEDPattern(LED_SOLID);
  uint32_t t = millis();
  while (millis() - t < ms) updateLEDPattern();
}

// Move in dir while the button stays down. Returns false if cancelled.
static bool teachMoveWhileHeld(int dir) {
  Serial.print(F("Moving "));
  Serial.println(dir > 0 ? '+' : '-');
  setLEDPattern(LED_SOLID);
  servo.write(g_servoDeg);
  if (!servo.attached()) servo.attach(SERVO_PWM_PIN);
  servo.write(g_servoDeg);

  while (true) {
    WaitResult r = waitForButton(false, TEACH_MOVE_MS);
    if (r == WAIT_CANCEL) {
      servo.detach();
      return false;
    }
    if (r == WAIT_OK) break;  // Released
    int target = g_servoDeg + dir;
    if (target < 0 || target > 180) continue;  // End of servo range - wait for release
    g_servoDeg = target;
    servo.write(target);
  }

  delay(150);  // Let the servo finish the last step
  servo.detach();
  return true;
}

// Returns true if new limits were saved. Blocks until done or cancelled.
bool runTeachMode() {
  // Direction that usually leads toward CLOSED. Servos differ, so this is only
  // the first guess: holding again reverses.
  const int closedDir = (DEFAULT_CLOSED_DEG > DEFAULT_OPEN_DEG) ? 1 : -1;

  Serial.println(F("\n========================================"));
  Serial.println(F("SERVO TEACH MODE"));
  Serial.println(F("========================================"));
  Serial.println(F("  Hold       - move the vent (let go to stop; hold again to reverse)"));
  Serial.println(F("  Tap        - nudge 1 deg the same way"));
  Serial.println(F("  Double-tap - save this end"));
  Serial.println(F("  Q (serial) - cancel"));
  Serial.println(F("Step 1: move the vent until it is fully CLOSED, then double-tap."));

  // If the button is still down (held at power-up), wait for it to be let go
  if (waitForButton(false, 0) == WAIT_CANCEL) {
    Serial.println(F("Teach cancelled - limits unchanged\n"));
    return false;
  }

  bool settingOpen = false;
  int dir = closedDir;          // Direction of the next hold / tap
  bool heldThisStep = false;    // First hold in a step keeps dir; later holds reverse
  int closedDeg = -1;

  stepServoTo(90, 800);  // Start mid-travel
  setTeachLED(settingOpen);
  printTeachPosition(settingOpen);

  while (true) {
    if (waitForButton(true, 0) == WAIT_CANCEL) break;

    // Still down after TEACH_HOLD_START_MS = hold to move
    WaitResult r = waitForButton(false, TEACH_HOLD_START_MS);
    if (r == WAIT_CANCEL) break;
    if (r == WAIT_TIMEOUT) {
      if (heldThisStep) dir = -dir;
      heldThisStep = true;
      if (!teachMoveWhileHeld(dir)) break;
      setTeachLED(settingOpen);
      printTeachPosition(settingOpen);
      continue;
    }

    // Short press: a second press soon after makes it a double-tap (save)
    r = waitForButton(true, DOUBLE_TAP_MS);
    if (r == WAIT_CANCEL) break;
    if (r == WAIT_TIMEOUT) {
      // Single tap: nudge
      int target = g_servoDeg + dir * TEACH_STEP_DEG;
      if (target >= 0 && target <= 180) stepServoTo(target, TEACH_STEP_HOLD_MS);
      printTeachPosition(settingOpen);
      continue;
    }
    if (waitForButton(false, 0) == WAIT_CANCEL) break;

    // Double-tap: save this end
    if (!settingOpen) {
      closedDeg = g_servoDeg;
      teachConfirmLED(1000);
      Serial.print(F("CLOSED set at "));
      Serial.print(closedDeg);
      Serial.println(F(" deg"));
      Serial.println(F("Step 2: move the vent until it is fully OPEN, then double-tap."));
      settingOpen = true;
      // Head away from CLOSED, judged from the 90 deg start point. (The last
      // move is no guide: people often back off the stop before saving.)
      if (closedDeg > 90) dir = -1;
      else if (closedDeg < 90) dir = 1;
      else dir = -dir;
      heldThisStep = false;
      setTeachLED(settingOpen);
      printTeachPosition(settingOpen);
      continue;
    }

    int openDeg = g_servoDeg;
    if (abs(openDeg - closedDeg) < MIN_LIMIT_SPAN_DEG) {
      Serial.println(F("OPEN must be at least 10 deg from CLOSED - keep moving, then double-tap"));
      setLEDPattern(LED_FAST_FLASH);
      uint32_t errStart = millis();
      while (millis() - errStart < 1500) updateLEDPattern();
      setTeachLED(settingOpen);
      continue;
    }

    teachConfirmLED(1000);
    g_savedClosedDeg = closedDeg;
    g_savedOpenDeg = openDeg;
    saveServoLimitsToEEPROM(true);
    Serial.print(F("OPEN set at "));
    Serial.print(openDeg);
    Serial.println(F(" deg"));
    Serial.print(F("Saved servo limits: CLOSED "));
    Serial.print(g_savedClosedDeg);
    Serial.print(F(" deg, OPEN "));
    Serial.print(g_savedOpenDeg);
    Serial.println(F(" deg\n"));
    applyServoLimits();
    moveServo(SERVO_CLOSED_DEG);
    return true;
  }

  servo.detach();
  Serial.println(F("\nTeach cancelled - limits unchanged\n"));
  return false;
}

// Serial 'A': run teach mode, then resume automatic control from a closed vent
void startTeachFromSerial() {
  if (g_learningPhase != LEARN_NONE) {
    Serial.println(F("Finish learning mode before teaching the servo."));
    return;
  }
  if (!g_systemOn) {
    Serial.println(F("Wake from standby before teaching the servo."));
    return;
  }
  clearManualOverride();
  runTeachMode();
  applyServoLimits();
  if (g_servoLimitsSaved) moveServo(SERVO_CLOSED_DEG);
  g_ventOpen = false;
  g_ventClosePending = false;
  setLEDPattern(g_servoLimitsSaved ? LED_SOLID : LED_DOUBLE_BLINK);
  Serial.println(F("Automatic vent control resumed\n"));
}

// Start learning mode
void startLearningMode() {
  clearManualOverride();
  Serial.println(F("\n========================================"));
  Serial.println(F("ENTERING LEARNING MODE"));
  Serial.println(F("========================================"));
  Serial.println(F("This will learn optimal thresholds"));
  Serial.println(F(""));
  Serial.println(F("LED patterns:"));
  Serial.println(F("  FLASHING = Measuring now (don't touch)"));
  Serial.println(F("  SOLID = Waiting - make change, press button"));
  Serial.println(F("  3 LONG BLINKS = All done!"));
  Serial.println(F(""));
  Serial.println(F("PHASE 1: Ensure dryer is completely OFF"));
  Serial.println(F("Press button when ready..."));
  Serial.println(F("========================================\n"));

  g_learningPhase = LEARN_BASELINE;
  g_learnedBaseline = 0.0f;
  g_learnedHeater = 0.0f;
  g_learnedFanOnly = 0.0f;
  g_learningStartMs = 0;  // Not measuring yet
  g_learningPhaseEntryMs = millis();

  // Start with solid LED - waiting for user to press button
  setLEDPattern(LED_SOLID);
}

// Process learning phase
void processLearningPhase() {
  uint32_t now = millis();

  // Check if we're in learning mode
  if (g_learningPhase != LEARN_NONE) {
    // Update LED pattern
    updateLEDPattern();

    // Check if measurement period started
    if (g_learningStartMs > 0) {
      if (now - g_learningStartMs >= LEARNING_MEASURE_MS) {
        // Measurement complete - stop measuring and wait for user
        g_learningStartMs = 0;

        // Move to next phase
        switch (g_learningPhase) {
          case LEARN_BASELINE:
            Serial.print(F("Baseline learned: "));
            Serial.print(g_learnedBaseline, 4);
            Serial.println(F("A\n"));

            g_learningPhase = LEARN_HEATER;
            setLEDPattern(LED_SOLID);
            Serial.println(F("PHASE 2: Turn dryer ON (heater + fan)"));
            Serial.println(F("Press button when ready..."));
            break;

          case LEARN_HEATER:
            Serial.print(F("Heater+Fan learned: "));
            Serial.print(g_learnedHeater, 4);
            Serial.println(F("A\n"));

            g_learningPhase = LEARN_FAN_ONLY;
            setLEDPattern(LED_SOLID);
            Serial.println(F("PHASE 3: Turn heater OFF (fan only)"));
            Serial.println(F("Press button when ready..."));
            break;

          case LEARN_FAN_ONLY:
            Serial.print(F("Fan only learned: "));
            Serial.print(g_learnedFanOnly, 4);
            Serial.println(F("A\n"));

            // Calculate optimal thresholds
            Serial.println(F("Calculating thresholds..."));

            // Fan threshold = halfway between baseline and fan-only
            FAN_ON_THRESHOLD = (g_learnedBaseline + g_learnedFanOnly) / 2.0f + 0.002f;  // Add 2mA margin
            FAN_OFF_THRESHOLD = FAN_ON_THRESHOLD - 0.005f;  // 5mA hysteresis

            // Heater threshold = halfway between fan-only and heater
            // Heat OFF must sit ABOVE fan-only current so it trips when heater stops but fan continues
            HEATER_ON_THRESHOLD = (g_learnedFanOnly + g_learnedHeater) / 2.0f;
            HEATER_OFF_THRESHOLD = g_learnedFanOnly + (g_learnedHeater - g_learnedFanOnly) * 0.25f;

            // Save to EEPROM
            saveThresholdsToEEPROM();

            // Show completion blink
            g_learningPhase = LEARN_COMPLETE;
            setLEDPattern(LED_COMPLETE_BLINK);
            Serial.println(F("========================================"));
            Serial.println(F("LEARNING COMPLETE!"));
            Serial.println(F("Thresholds saved to EEPROM"));
            Serial.println(F("========================================\n"));

            delay(3500);  // Wait for complete blink

            // Return to normal operation
            g_learningPhase = LEARN_NONE;
            setLEDPattern(LED_SOLID);
            break;

          default:
            break;
        }
      } else {
        // Still measuring - accumulate current reading
        float Irms = measureIrmsOver(SAMPLE_MS);

        switch (g_learningPhase) {
          case LEARN_BASELINE:
            // Running average
            if (g_learnedBaseline == 0.0f) {
              g_learnedBaseline = Irms;
            } else {
              g_learnedBaseline = g_learnedBaseline * 0.9f + Irms * 0.1f;
            }
            break;

          case LEARN_HEATER:
            // Take maximum reading (heater may cycle)
            if (Irms > g_learnedHeater) {
              g_learnedHeater = Irms;
            }
            break;

          case LEARN_FAN_ONLY:
            // Running average
            if (g_learnedFanOnly == 0.0f) {
              g_learnedFanOnly = Irms;
            } else {
              g_learnedFanOnly = g_learnedFanOnly * 0.9f + Irms * 0.1f;
            }
            break;

          default:
            break;
        }

        // Print progress every second
        static uint32_t lastProgress = 0;
        if (now - lastProgress >= 1000) {
          uint32_t remaining = (LEARNING_MEASURE_MS - (now - g_learningStartMs)) / 1000;
          Serial.print(F("  Measuring... "));
          Serial.print(remaining);
          Serial.print(F("s remaining ("));
          Serial.print(Irms, 4);
          Serial.println(F("A)"));
          lastProgress = now;
        }
      }
    }
  }
}

// Handle learning mode button press
void handleLearningButtonPress() {
  if (g_learningPhase != LEARN_NONE && g_learningPhase != LEARN_COMPLETE) {
    if (g_learningStartMs == 0) {
      // Start measurement - switch to flashing LED
      Serial.println(F("Starting measurement..."));
      g_learningStartMs = millis();
      setLEDPattern(LED_FAST_FLASH);
    }
  }
}

// Print the serial command menu (at startup and on '?')
void printCommandMenu() {
  Serial.println(F("Serial Commands:"));
  Serial.println(F("  O or o - Open vent (manual, until the dryer changes state)"));
  Serial.println(F("  C or c - Close vent (manual, until the dryer changes state)"));
  Serial.println(F("  S or s - Toggle standby mode"));
  Serial.println(F("  L or l - Enter learning mode"));
  Serial.println(F("  N or n - Next (advance learning mode phase)"));
  Serial.println(F("  T or t - Run ACS758 connectivity self-test"));
  Serial.println(F("  0-180  - Move servo to specified degrees"));
  Serial.println(F("  A or a - Servo setup: teach the ends with the button"));
  Serial.println(F("  J or j - Servo setup: jog from the console"));
  Serial.println(F("  ?      - Show this menu"));
  Serial.println(F("Button:"));
  Serial.println(F("  Short press       - Open/close vent (manual)"));
  Serial.println(F("  Long press 2s     - Toggle standby/wake"));
  Serial.println(F("  Very long press 5s - Enter learning mode"));
  Serial.println(F("  Hold at power-up  - Re-teach the servo ends"));
  Serial.println(F("========================================\n"));
}

// Holding the button while the controller powers up starts servo teach mode.
// It has to stay down for BOOT_HOLD_MS so a glitch at power-up can't trigger it.
static const uint32_t BOOT_HOLD_MS = 2000;

bool buttonHeldAtPowerUp() {
  if (digitalRead(BUTTON_PIN) != LOW) return false;
  Serial.println(F("Button held at power-up - keep holding to re-teach the servo ends..."));
  uint32_t start = millis();
  while (millis() - start < BOOT_HOLD_MS) {
    if (digitalRead(BUTTON_PIN) != LOW) {
      Serial.println(F("Button released early - normal startup\n"));
      return false;
    }
    delayWithFlashing(20);  // LED blinks while the hold is being timed
  }
  g_ledState = true;
  digitalWrite(LED_PIN, HIGH);  // LED stays on: hold confirmed, OK to let go
  Serial.println(F("Confirmed - let go; teach mode starts after start-up checks\n"));
  return true;
}

// ----------------- Setup -----------------
void setup() {
  // Initialize LED and button pins first
  #ifdef BOARD_RP2040
    // CRITICAL: RP2040 requires explicit GPIO function setup
    // GPIO3 (D10) defaults to SPI MOSI, must set to GPIO mode
    // GPIO26 (D0) needs PWM function for servo
    // GPIO29 (D3) needs GPIO mode for button
    gpio_set_function(GPIO_LED, GPIO_FUNC_SIO);    // D10/GPIO3 to GPIO mode
    gpio_set_function(GPIO_SERVO, GPIO_FUNC_PWM);  // D0/GPIO26 to PWM mode
    gpio_set_function(GPIO_BTN, GPIO_FUNC_SIO);    // D3/GPIO29 to GPIO mode

    // Set maximum drive strength for LED (makes it brighter)
    gpio_set_drive_strength(GPIO_LED, GPIO_DRIVE_STRENGTH_12MA);
    gpio_set_slew_rate(GPIO_LED, GPIO_SLEW_RATE_FAST);
  #endif

  pinMode(LED_PIN, OUTPUT);
  pinMode(BUTTON_PIN, INPUT_PULLUP);
  #ifdef BOARD_SAMD21
    pinMode(LED_BUILTIN, OUTPUT);
  #endif
  digitalWrite(LED_PIN, LOW);  // LED off initially

  #ifdef BOARD_RP2040
    // Initialize NeoPixel power and breathing effect
    pinMode(NEOPIXEL_POWER_PIN, OUTPUT);
    digitalWrite(NEOPIXEL_POWER_PIN, HIGH);  // Power on the NeoPixel
    neopixel.begin();
    neopixel.setBrightness(255);  // Full brightness control in code
    neopixel.show(); // Initialize all pixels to 'off'
    g_breathingStartMs = millis();
  #else
    digitalWrite(LED_BUILTIN, LOW);  // LED off Initially (SAMD21)
  #endif

  Serial.begin(115200);

  // Wait for Serial with timeout
  uint32_t serialTimeout = millis();
  while (!Serial && (millis() - serialTimeout < 3000)) { }

  Serial.println(F("\n\n========================================"));
  Serial.println(F("SUNLU AMS Heater Auto-Vent Controller"));
  Serial.print(F("Firmware Version: "));
  Serial.println(F(FIRMWARE_VERSION));
  Serial.print(F("Build Date: "));
  Serial.print(F(FIRMWARE_DATE));
  Serial.print(F(" "));
  Serial.println(F(FIRMWARE_TIME));
  Serial.print(F("Hardware Version: "));
  Serial.println(HARDWARE_VERSION);
  Serial.print(F("Board: Seeed XIAO "));
  Serial.println(F(MY_BOARD_NAME));
  Serial.println(F("ADS1115 + ACS758 + Servo"));
  Serial.println(F("========================================\n"));

  bool refindStops = buttonHeldAtPowerUp();

  Serial.println(F("Initializing ADS1115..."));
  if (!ads.begin()) {
    Serial.println(F("ERROR: ADS1115 not found! Check I2C wiring."));
    while(1) {
      delay(1000);
      Serial.println(F("ERROR: ADS1115 not found!"));
    }
  }

  ads.setGain(GAIN_ONE);  // ±4.096V range
  ads.setDataRate(RATE_ADS1115_128SPS);  // 128 samples per second
  Serial.println(F("ADS1115 initialized successfully\n"));

  // Verify the ACS758 is actually wired to the ADC before we trust any reading.
  // This is advisory: a bad verdict is reported but does not halt the system,
  // so a false positive can never brick a working dryer.
  g_acsTestResult = runAcsSelfTest(true);
  if (g_acsTestResult >= ACS_FAIL_BIAS) {
    Serial.println(F("*** ACS758 SELF-TEST FAILED - current readings are NOT trustworthy ***"));
    Serial.println(F("*** Fix the wiring, then send 'T' to retest or restart.          ***\n"));
    setLEDPattern(LED_FAST_FLASH);
    delayWithFlashing(3000);
  }

  // Load learned thresholds from EEPROM (if available)
  loadThresholdsFromEEPROM();

  // Load servo travel limits set in teach or jog mode (if available)
  loadServoLimitsFromEEPROM();

  // Button held at power-up: teach the vent's ends again.
  // Cancelling keeps the previously saved limits (if any).
  if (refindStops) {
    Serial.println(F("\n*** BUTTON HELD AT POWER-UP - RE-TEACHING SERVO ENDS ***"));
    runTeachMode();
  }

  // Run full calibration (servo + current offset).
  // With no saved limits this starts teach mode first.
  runFullCalibration();

  printCommandMenu();

  // If the button is still down from power-up, don't treat it as a press
  if (digitalRead(BUTTON_PIN) == LOW) {
    g_lastButtonState = LOW;
    g_buttonPressStart = millis();
    g_buttonHandled = true;
  }

  g_lastUpdateMs = millis();
  setLEDPattern(g_servoLimitsSaved ? LED_SOLID : LED_DOUBLE_BLINK);
}

// ----------------- Loop -----------------
void loop() {
  static bool longPressExecuted = false;  // Declare at function scope
  uint32_t now = millis();

  // Check for button press FIRST (before learning mode processing)
  bool currentButtonState = digitalRead(BUTTON_PIN);
  if (g_jogMode) currentButtonState = g_lastButtonState;  // Button is ignored while jogging

  // Button just pressed - start timing
  if (currentButtonState == LOW && g_lastButtonState == HIGH) {
    g_buttonPressStart = now;
    g_buttonHandled = false;
  }

  // Button is being held - check for very long press first, then long press
  // Skip long/very long press detection if already in learning mode
  if (currentButtonState == LOW && g_learningPhase == LEARN_NONE) {
    uint32_t pressDuration = now - g_buttonPressStart;

    // Check for very long press (>5s) - takes priority, overrides long press
    if (pressDuration >= VLONG_PRESS_MS) {
      if (!g_buttonHandled) {
        g_buttonHandled = true;  // Prevent repeated triggers
        Serial.println(F("\n*** VERY LONG PRESS DETECTED ***"));

        // Cancel standby if it was triggered
        if (!g_systemOn) {
          g_systemOn = true;
          setLEDPattern(LED_FAST_FLASH);
        }

        startLearningMode();
        g_ignoreNextRelease = true;  // Ignore the button release after entering learning mode
      }
    }
    // Check for long press (2s) - but only if very long press hasn't been handled yet
    else if (pressDuration >= LONG_PRESS_MS && !g_buttonHandled) {
      // Don't mark as handled yet - allow very long press to override
      // Just execute the long press action once
      if (!longPressExecuted) {
        longPressExecuted = true;

        if (g_systemOn) {
          // System is ON - enter standby mode
          Serial.println(F("\n*** LONG PRESS DETECTED ***"));
          enterStandbyMode();
        } else {
          // System is OFF - wake up with full calibration
          Serial.println(F("\n*** LONG PRESS DETECTED ***"));
          Serial.println(F("Waking up from standby..."));
          runFullCalibration();
        }
      }
    }
  }

  // Reset long press executed flag when button is released
  if (currentButtonState == HIGH && g_lastButtonState == LOW) {
    longPressExecuted = false;
  }

  // Button just released - check for short press
  if (currentButtonState == HIGH && g_lastButtonState == LOW) {
    // Check if we're in learning mode waiting for button press
    if (g_learningPhase != LEARN_NONE) {
      // Ignore the first button release after entering learning mode
      if (g_ignoreNextRelease) {
        Serial.println(F("Ignoring button release from learning mode entry"));
        g_ignoreNextRelease = false;
      } else {
        Serial.println(F("Button released during learning mode"));
        handleLearningButtonPress();
      }
    } else if (!g_buttonHandled && now - g_buttonPressStart < LONG_PRESS_MS) {
      // Short press detected (released before long press threshold).
      // The duration check matters: a long press doesn't set g_buttonHandled
      // (so a very long press can still follow), and without it, letting go
      // after a 2s standby press ran a recalibration that woke the system again.
      Serial.println(F("\n*** SHORT PRESS DETECTED ***"));
      setManualVent(!g_ventOpen);
    }
  }

  g_lastButtonState = currentButtonState;

  // Check for serial commands (MUST be before learning mode processing to allow 'N' command)
  while (Serial.available()) {
    char ch = Serial.read();

    // Handle newline - process buffered command
    if (ch == '\n' || ch == '\r') {
      if (g_serialIdx > 0) {
        g_serialBuffer[g_serialIdx] = '\0';  // Null terminate

        // Check if it's a number
        bool isNumber = true;
        for (uint8_t i = 0; i < g_serialIdx; i++) {
          if (!isdigit(g_serialBuffer[i])) {
            isNumber = false;
            break;
          }
        }

        if (isNumber) {
          int degrees = atoi(g_serialBuffer);
          if (degrees >= 0 && degrees <= 180) {
            if (g_jogMode) {
              jogTo(degrees);
            } else {
              Serial.print(F("Moving to "));
              Serial.print(degrees);
              Serial.println(F(" degrees..."));
              moveServo(degrees);
            }
          } else {
            Serial.println(F("Invalid degrees (use 0-180)"));
          }
        }
        g_serialIdx = 0;  // Reset buffer
      }
    }
    // Handle single character commands immediately
    else if (g_serialIdx == 0 && !isdigit(ch)) {
      if (g_jogMode) {
        handleJogCommand(ch);
      } else if (ch == '?') {
        printCommandMenu();
      } else if (ch == 'J' || ch == 'j') {
        enterJogMode();
      } else if (ch == 'A' || ch == 'a') {
        startTeachFromSerial();
      } else if (ch == 'O' || ch == 'o') {
        setManualVent(true);
      } else if (ch == 'C' || ch == 'c') {
        setManualVent(false);
      } else if (ch == 'S' || ch == 's') {
        // Toggle standby mode
        if (g_systemOn) {
          enterStandbyMode();
        } else {
          Serial.println(F("\nWaking up from standby..."));
          runFullCalibration();
        }
      } else if (ch == 'L' || ch == 'l') {
        // Enter learning mode
        startLearningMode();
      } else if (ch == 'N' || ch == 'n') {
        // Next/advance learning mode (simulate button press)
        if (g_learningPhase != LEARN_NONE && g_learningPhase != LEARN_COMPLETE) {
          Serial.println(F("\n*** SERIAL COMMAND: Advancing learning phase ***"));
          handleLearningButtonPress();
        } else if (g_learningPhase == LEARN_NONE) {
          Serial.println(F("Not in learning mode. Send 'L' first."));
        } else {
          Serial.println(F("Learning already complete."));
        }
      } else if (ch == 'T' || ch == 't') {
        g_acsTestResult = runAcsSelfTest(true);
      }
    }
    // Buffer digits for numeric input
    else if (isdigit(ch) && g_serialIdx < sizeof(g_serialBuffer) - 1) {
      g_serialBuffer[g_serialIdx++] = ch;
    }
  }

  // Jog mode pauses all automatic control
  if (g_jogMode) {
    updateLEDPattern();
    return;
  }

  // Handle learning mode processing (if active)
  if (g_learningPhase != LEARN_NONE) {
    processLearningPhase();
    return;  // Skip normal operation when in learning mode
  }

  // Update LED pattern (handles all LED states now)
  updateLEDPattern();

  // Update built-in LED breathing effect (RP2040 only)
  #ifdef BOARD_RP2040
    if (g_systemOn) {  // Only breathe when system is active
      updateBuiltinLEDBreathing();
    } else {
      neopixel.setPixelColor(0, 0);  // Turn off in standby
      neopixel.show();
    }
  #endif

  // Skip all monitoring when in standby mode
  if (!g_systemOn) {
    delay(100);
    return;
  }

  // Only update and display every 5 seconds
  if (now - g_lastUpdateMs >= 5000) {
    g_lastUpdateMs = now;

    // Measure current
    float Irms = measureIrmsOver(SAMPLE_MS);

    // Add to rolling average buffer
    addSampleToRollingAvg(Irms);

    // Calculate rolling average
    float rollingAvgIrms = getRollingAverage();

    // Determine fan state (informational only - may not be accurate)
    // Uses global g_fanOn variable with hysteresis
    if (Irms >= FAN_ON_THRESHOLD) {
      g_fanOn = true;
    } else if (Irms <= FAN_OFF_THRESHOLD) {
      g_fanOn = false;
    }

    // Determine heater state (informational only - may not distinguish low heat from fan)
    // Uses global g_heaterOn variable with hysteresis
    if (Irms >= HEATER_ON_THRESHOLD) {
      g_heaterOn = true;
    } else if (Irms <= HEATER_OFF_THRESHOLD) {
      g_heaterOn = false;
    }

    // Simple activity detection (use this for vent control)
    // Uses global g_systemActive variable with hysteresis
    if (Irms >= ACTIVITY_THRESHOLD) {
      g_systemActive = true;
    } else if (Irms <= IDLE_THRESHOLD) {
      g_systemActive = false;
    }

    // Vent control logic based on heater and fan state
    // Debug: show state before decision
    Serial.print(F("DEBUG: heaterOn="));
    Serial.print(g_heaterOn);
    Serial.print(F(" fanOn="));
    Serial.print(g_fanOn);
    Serial.print(F(" g_ventOpen="));
    Serial.print(g_ventOpen);
    Serial.print(F(" Irms="));
    Serial.println(Irms, 4);

    // Manual control holds until the heater or fan state changes
    if (g_manualOverride &&
        (g_heaterOn != g_manualHeaterAt || g_fanOn != g_manualFanAt)) {
      clearManualOverride();
      setLEDPattern(LED_SOLID);
      Serial.println(F(">>> Dryer state changed - automatic vent control resumed"));
    }

    if (g_manualOverride) {
      // Manual control - leave the vent where the user put it
    } else if (!g_servoLimitsSaved) {
      // Servo travel limits not set up yet - never drive the vent automatically
    } else if (g_heaterOn && !g_ventOpen) {
      // Heater is ON and vent is closed - open it, cancel any pending close
      g_ventClosePending = false;
      Serial.println(F(">>> HEATER ON - Opening vent"));
      openVent();
      g_ventOpen = true;
    } else if (!g_heaterOn && !g_fanOn && g_ventOpen) {
      // Both heater AND fan are OFF - close immediately
      Serial.println(F(">>> HEATER & FAN OFF - Closing vent immediately"));
      closeVent();
      g_ventOpen = false;
      g_ventClosePending = false;
    } else if (!g_heaterOn && g_heaterWasOn && g_fanOn && g_ventOpen) {
      // Heater just turned OFF but fan still running - start delay timer
      g_ventCloseDelayStart = now;
      g_ventClosePending = true;
      Serial.println(F(">>> HEATER OFF, FAN ON - Vent close in 3min"));
    }
    g_heaterWasOn = g_heaterOn;

    // Check if pending close delay has expired (fan still running case)
    if (!g_manualOverride && g_ventClosePending && !g_heaterOn && g_fanOn) {
      uint32_t elapsed = now - g_ventCloseDelayStart;
      if (elapsed >= VENT_CLOSE_DELAY_MS) {
        Serial.println(F("DELAY EXPIRED - Closing vent"));
        closeVent();
        g_ventOpen = false;
        g_ventClosePending = false;
      }
    }

    // Display debug information - throttled to once every 5 seconds
    if (now - g_lastDebugOutputMs >= 5000) {
      g_lastDebugOutputMs = now;

      float rawV = readVolts(ADS_CH_CURRENT);
      Serial.print(now / 1000);
      Serial.print(F("s | Offset: "));
      Serial.print(g_voltageOffset, 4);
      Serial.print(F("V | Raw: "));
      Serial.print(rawV, 4);
      Serial.print(F("V | Irms: "));
      Serial.print(Irms, 4);
      Serial.print(F("A | Avg: "));
      Serial.print(rollingAvgIrms, 4);
      Serial.print(F("A ("));
      Serial.print(g_sampleCount);
      Serial.print(F("/"));
      Serial.print(MAX_SAMPLES);
      Serial.print(F(") | Fan: "));
      Serial.print(g_fanOn ? F("ON ") : F("OFF"));
      Serial.print(F(" | Heat: "));
      Serial.print(g_heaterOn ? F("ON ") : F("OFF"));
      Serial.print(F(" | Vent: "));
      Serial.print(g_ventOpen ? F("OPEN") : F("CLOSED"));
      if (g_manualOverride) Serial.print(F(" (MANUAL)"));
      if (!g_servoLimitsSaved) {
        Serial.print(F(" | SERVO NOT SET UP (send A, or hold button at power-up)"));
      }
      if (g_ventClosePending) {
        uint32_t remaining = (VENT_CLOSE_DELAY_MS - (now - g_ventCloseDelayStart)) / 1000;
        Serial.print(F(" ("));
        Serial.print(remaining);
        Serial.print(F("s)"));
      }
      Serial.println();
      Serial.flush();  // Ensure serial buffer is emptied to prevent overflow
    }
  }

  // Small delay to prevent tight looping
  delay(100);
}