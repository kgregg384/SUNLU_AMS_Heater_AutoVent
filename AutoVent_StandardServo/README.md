# SUNLU AMS Heater Auto-Vent Controller — Standard Servo Firmware (3.0)

> **Which firmware?** This folder is the firmware for units with a **standard positional micro servo** (no feedback wire). It works with the PCB that has the integrated ACS71240 current sensor and with the separate ACS758 module; it detects which one is fitted. Units with the original **4-wire feedback servo** use the firmware and docs in the [repository root](../README.md).

An intelligent, automatic vent controller for SUNLU AMS 3D printer filament dryers. It monitors AC current draw to detect heater and fan states, then drives a servo-operated vent to manage moisture removal, temperature, and energy consumption — all without any manual intervention.

## How It Works

The controller uses a hall-effect current sensor (an ACS758 module, or an ACS71240 on the PCB with the integrated sensor) to non-invasively monitor your dryer's power consumption. A 16-bit ADC (ADS1115) provides precise current measurements, allowing the system to distinguish between three states:

- **Heater + Fan running** — vent opens immediately
- **Fan only** (after the heater stops) — vent stays open for a 3-minute cooldown, then closes
- **Idle** — vent closes immediately

A self-learning calibration mode lets the controller adapt to your specific dryer model by measuring the actual current signatures.

## Features

- **Automatic operation** — no manual vent management needed
- **Self-learning calibration** — adapts to any compatible dryer
- **Non-volatile storage** — learned thresholds survive power cycles
- **Button-taught vent travel limits** — set the vent's closed and open ends with the button, no computer needed
- **Dual board support** — works with Seeed XIAO SAMD21 or RP2040
- **Single-button interface** — short/long/very-long press for different functions, including manual vent open/close
- **LED status indication** — see what the controller is doing at a glance
- **Serial debug console** — full diagnostic output and manual control commands
- **Serial Monitor app** — GUI tool with color-coded output, quick command buttons, and remote learning mode
- **Pre-built UF2 firmware** — flash without compiling using drag-and-drop

## Hardware

### Components

| Component | Model | Purpose |
|-----------|-------|---------|
| Microcontroller | Seeed XIAO SAMD21 **or** RP2040 | Main controller (identical pinout) |
| Current Sensor | ACS758 LCB-050B module (5V, ±50A), or ACS71240LLCBTR-010B3 on the integrated-sensor PCB (3.3V, ±10A) | AC current measurement; the firmware detects which is fitted |
| ADC | ADS1115 | 16-bit I2C analog-to-digital converter |
| Servo | Standard positional micro 9g servo (3-wire), 180° or 270° type | Vent actuation. **Not** a 360°/continuous-rotation servo — many 9g servos are sold in look-alike 180° and 360° versions, and a continuous one only spins and cannot be positioned |
| Button + LED | Mini illuminated pushbutton (Adafruit 3104 or 3105) | Button and status LED in one part; series resistors are on the PCB |
| PCB | Custom (from [3dcreator.shop](https://3dcreator.shop)) | Bare board or kit with components |

You'll also need a 5V power source rated over 1A (barrel jack, or a quality 2A USB-C adapter into the XIAO). The full parts list is in the [Build Guide](BUILD_GUIDE.md).

### Pin Configuration

| Pin | Function | Notes |
|-----|----------|-------|
| D0 | Servo PWM | Output |
| D3 | Button | Input, active low, internal pullup |
| D10 | Status LED | Active low |
| SDA/SCL | I2C | ADS1115 @ address 0x48 |

ADS1115 channels: A0 = current sensor, A1 = unused.

### 3D Printed Parts

STL files for the vent mechanism and mounting hardware are available at MakerWorld. Approximate print time: ~4 hours.
  - V1: https://makerworld.com/en/models/2038244-sunlu-ams-heater-autovent#profileId-2198796
  - V2: https://makerworld.com/en/models/2344707-autovent-2-0-for-sunlu-ams-heater#profileId-2563439

## Getting Started

### Prerequisites

- [Arduino IDE](https://www.arduino.cc/ide) or [PlatformIO](https://platformio.org/)
- Board package for your XIAO variant:
  - **SAMD21**: Seeed SAMD Boards
  - **RP2040**: Seeed RP2040 Boards (via [Earle Philhower's core](https://github.com/earlephilhower/arduino-pico))
- Required libraries:
  - `Adafruit ADS1X15`
  - `Servo`
  - `Wire`
  - `FlashStorage` (SAMD21) or `EEPROM` (RP2040)

### Upload Firmware

**Option A: Pre-built UF2 (RP2040, beta)**

1. Hold the **BOOT** button on the XIAO RP2040 while connecting USB-C. A drive named `RPI-RP2` appears.
2. Drag `AutoVent_StandardServo_3.0.0-beta.1_RP2040.uf2` (in this folder) onto the drive. The board reboots and starts running.

One file covers both the v1 and v2 printed designs: the vent's direction is set when you teach the closed and open ends. There is no pre-built SAMD21 file yet; compile from source (Option B). The `.uf2` files in the repository root are the **feedback-servo** firmware and won't work with a standard servo.

**Option B: Compile from source (SAMD21 or RP2040)**

1. Install the [Arduino IDE](https://www.arduino.cc/ide)
2. Add the Seeed board package:
   - Go to **File > Preferences**
   - Add this URL to **Additional Board Manager URLs**:
     - SAMD21: `https://files.seeedstudio.com/arduino/package_seeeduino_boards_index.json`
     - RP2040: `https://github.com/earlephilhower/arduino-pico/releases/download/global/package_rp2040_index.json`
   - Go to **Tools > Board > Board Manager**, search for "Seeed" or "RP2040", and install
3. Install required libraries via **Tools > Manage Libraries**:
   - `Adafruit ADS1X15`
   - `FlashStorage` (SAMD21 only)
   - `Adafruit NeoPixel` (RP2040 only)
4. Connect your XIAO board via USB-C
5. Select the correct board under **Tools > Board**:
   - SAMD21: **Seeeduino XIAO**
   - RP2040: **Seeed XIAO RP2040**
6. Select the correct port under **Tools > Port**
7. Open `AutoVent_StandardServo/AutoVent_StandardServo.ino` and click **Upload**

The firmware automatically detects which board it's running on at compile time — no configuration needed.

### First-Time Setup

1. Assemble the PCB and 3D printed parts, mount onto your dryer
2. Connect AC power to the AutoVent and USB-C power to the controller
3. Wait for the LED to go solid. Normal startup calibration takes about 10 seconds. On the very first startup the controller first waits for you to set the vent's closed and open ends with the button (see [Servo Setup](#servo-setup))
4. Run **Learning Mode** to teach the controller your dryer's current signature:
   - Ensure dryer is OFF
   - Hold the button for 6–7 seconds to enter learning mode
   - Follow the LED prompts through 3 measurement phases (~45 seconds total)
   - Settings are saved automatically

See the [User Guide](USER_GUIDE.md) for detailed step-by-step instructions.

## Button Controls

| Press Duration | Action |
|---------------|--------|
| < 2 seconds | Open/close the vent manually (see [Manual Vent Control](#manual-vent-control)) |
| 2–5 seconds | Toggle standby mode (waking recalibrates: vent to closed, current-sensor zero re-measured) |
| > 5 seconds | Enter learning mode |
| Hold while plugging in | Re-teach the vent's closed and open ends |

## LED Patterns

| Pattern | Meaning |
|---------|---------|
| Solid | Normal operation / waiting for input; in teach mode: vent moving or an end just saved |
| 1 s on / 1 s off | Manual vent control — automatic control paused |
| Off | Standby mode |
| Slow flash | Calibrating, or teach mode: setting CLOSED |
| Fast flash | Measuring (learning mode), jog mode in progress, current-sensor self-test failed at startup (3 s), or teach mode: OPEN too close to CLOSED (~1.5 s) |
| Double blink | Servo not set up — vent won't move until limits are set; in teach mode: setting OPEN (double blink, then a pause) |
| 3 long blinks | Learning complete |

## Serial Monitor App

A dedicated GUI serial monitor is included in the `SerialMonitor/` folder. It provides color-coded output, quick command buttons, auto-detection of the board, and the ability to run the full learning mode remotely without pressing the physical button.

See the **[Serial Monitor Setup Guide](../SerialMonitor/README.md)** for installation and usage instructions. The app is shared with the feedback-servo firmware, so with this firmware: **Auto Find** (`A`) starts button teach mode, **Open Vent** / **Close Vent** enter manual mode, and the **Feedback** (`F`) and **Recalibrate** (`R`) buttons do nothing.

## Serial Debug

You can also use any serial terminal at 115200 baud. Available commands:

| Command | Action |
|---------|--------|
| `O` / `o` | Open vent (manual, same as a button press) |
| `C` / `c` | Close vent (manual, same as a button press) |
| `S` / `s` | Toggle standby |
| `L` / `l` | Enter learning mode |
| `N` / `n` | Next learning-mode phase |
| `T` / `t` | Run the current-sensor self-test |
| `0`–`180` | Move servo to angle |
| `A` / `a` | Servo setup — teach the ends with the button |
| `?` | Show the command menu |
| `J` / `j` | Servo setup — jog from the console |

### Manual Vent Control

A single short press opens the vent if it is closed, or closes it if it is open (`O` / `C` on the serial console do the same). This puts the controller in **manual** mode: automatic vent control is paused, the LED blinks 1 s on / 1 s off, and the serial status line shows `Vent: OPEN (MANUAL)` or `Vent: CLOSED (MANUAL)`.

Manual mode ends, and automatic control takes over again, when:

- the dryer's heater or fan turns on or off;
- you press again so the vent goes back to where automatic control had it (press, press = back to automatic);
- the controller goes into or wakes from standby, enters learning mode, or the servo ends are re-taught.

A pending 3-minute fan-cooldown close keeps its timer through manual mode: it is skipped while manual and resumes afterwards. In standby a short press does nothing (hold 2 s to wake first). If no servo limits are saved, a press just prints the servo setup notice.

Open and close (automatic or manual) ramp the vent at 1° every 10 ms (about 100°/s); the first move after power-up goes at full speed because the servo's position isn't known yet. Recalibration (current-sensor zero point and moving the vent to closed) happens only at power-up and when waking from standby.

### Servo Setup

The servo has no position feedback, so the controller needs to be told where the vent's CLOSED and OPEN ends are. These travel limits are stored in flash and survive power cycles. After they are set, the vent only moves between them. If no limits are saved, the LED double-blinks, the status line shows `SERVO NOT SET UP (send A, or hold button at power-up)`, and the vent won't move automatically.

Use a standard **positional** micro 9g servo (180° or 270° type), not a 360°/continuous-rotation one. With a 270° servo the firmware's angles aren't real degrees (one firmware degree is about 1.5 real degrees); that doesn't matter because the ends are taught.

**With the button (teach mode):** starts by itself at power-up (or when waking from standby) when no limits are saved. To redo the limits, hold the button while you plug the controller in — the LED blinks while the hold is timed and stays on once it is confirmed after 2 seconds (the controller first waits up to 3 s for a serial connection, so this can take up to about 5 s in total) — then let go; or send `A` (the **Auto Find** button in the Serial Monitor app, which starts teach mode on this firmware). The vent moves to mid-travel (90°), then:

1. **Set CLOSED** (LED slow flash): hold the button to move the vent; it moves while you hold (about 25°/s) and stops when you let go. If it went the wrong way, hold again — each new hold reverses direction, like a garage door. Tap to nudge 1° in the same direction as the last movement. When the vent is fully closed, **double-tap** (second press within 0.5 s) to save. The LED stays solid for 1 s to confirm.
2. **Set OPEN** (LED double blink, then a pause): the first hold heads away from where CLOSED was saved. Hold, tap and reverse the same way until the vent is fully open, then double-tap to save.

A tap never reverses — only a new hold does. If the vent doesn't move while you hold, it is probably already at its stop in that direction: let go and hold again. The first hold in step 1 goes the default way for your hardware version, which may be wrong for your servo — just hold again. OPEN must be at least 10° from CLOSED; otherwise the save is rejected (LED fast-flashes for about 1.5 s) and you keep going. Once OPEN is saved the limits are stored in flash, the vent moves to closed and startup carries on. There is no timeout. `Q` on the serial console cancels and leaves the saved limits unchanged.

**From the console (jog mode):** send `J`, step with `+`/`-` (1°) or `>`/`<` (5°), or type an angle and press Enter, until the vent is fully closed, and send `C` to mark CLOSED. If the vent stops moving you are at its stop — step back until it moves again. Repeat at the other end with `O`, then send `W` to save. `Q` exits without saving, `D` deletes the saved limits (teach mode starts at the next power-up or wake from standby), and `H` shows help. Automatic vent control and the button are paused during jog mode.

## Documentation

- **[Build Guide](BUILD_GUIDE.md)** — Photo-illustrated assembly and installation, step by step
- **[User Guide](USER_GUIDE.md)** — Setup, operation, troubleshooting, and maintenance
- **[Technical Specification](TECHNICAL_SPECIFICATION.md)** — Algorithms, timing, hardware details, and architecture

## Project Structure

```
AutoVent_StandardServo/                    # This firmware (standard servo, 3.0)
  AutoVent_StandardServo.ino               #   Firmware (SAMD21 + RP2040)
  AutoVent_StandardServo_3.0.0-beta.1_RP2040.uf2  # Pre-built UF2, RP2040 (beta)
  README.md, USER_GUIDE.md, BUILD_GUIDE.md, TECHNICAL_SPECIFICATION.md
  cards/                                   #   Printable 4x6 box cards (HTML + PDF)
SUNLU_AMS_Heater_AutoVent.ino              # Feedback-servo firmware (2.x) and its docs, in the repo root
SerialMonitor/                             # GUI serial monitor app (Python/tkinter), shared
  serial_monitor.py                        #   Main application
  requirements.txt                         #   Python dependencies
  install_dependencies.bat                 #   Windows dependency installer
  build_windows_exe.bat                    #   Build standalone .exe
  test_imports.py                          #   Dependency verification script
```

## PCBs and Kits

Custom PCBs (bare boards and assembled kits) are available from **[3dcreator.shop](https://3dcreator.shop)**.

## License

MIT

## Contributing

Issues and pull requests are welcome. If you've adapted this for a different dryer model, feel free to share your experience.
