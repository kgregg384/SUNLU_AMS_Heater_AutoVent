# SUNLU AMS Heater Auto-Vent Controller - User Guide

## Table of Contents

1. [Introduction](#1-introduction)
2. [Quick Start](#2-quick-start)
3. [LED Status Indicators](#3-led-status-indicators)
4. [Button Controls](#4-button-controls)
5. [Learning Mode](#5-learning-mode)
6. [Normal Operation](#6-normal-operation)
7. [Troubleshooting](#7-troubleshooting)
8. [Maintenance](#8-maintenance)
9. [Safety Information](#9-safety-information)

---

## 1. Introduction

The SUNLU AMS Heater Auto-Vent Controller is an intelligent automation system for your 3D printer filament dryer. It automatically opens and closes a vent based on the dryer's operating state, helping to:

- Remove excess moisture during drying cycles
- Manage temperature buildup
- Prevent moisture build-up inside the unit due to heating with the vent closed
- Extend the life of your dryer's heating element
- Reduce energy consumption

The system works by monitoring the electrical current drawn by your dryer and learning to recognize when the heater and fan are operating.

### What You'll Need to Build This Project

**Purchased from [3dcreator.shop](https://3dcreator.shop):**
- Custom PCB (bare board or kit with components)

**You Will Need to Provide:**
- 3D printed parts (STL files available in repository)
- Seeed XIAO SAMD21 **OR** Seeed XIAO RP2040 microcontroller (code supports both!)
- ADS1115 ADC module
- Current sensor: ACS758 LCB-050B module, or ACS71240 on the PCB with the integrated sensor
- 5V micro 9g servo: a standard **positional** 3-wire hobby servo (180° or 270° type) that fits the mount. **Not** a 360°/continuous-rotation servo — many 9g servos are sold in look-alike 180° and 360° versions, and a continuous one only spins and can't hold a vent position
- Illuminated momentary pushbutton (button + status LED in one part — Adafruit 3105); series resistors are on the PCB
- USB-C cable for power
- 5V USB power source (1A minimum)
- Wire for connections
- Basic soldering equipment
- Your SUNLU AMS dryer (or compatible unit)

**Assembly Time:**
- PCB assembly (if not pre-assembled): 1-2 hours
- 3D printing parts: 4 hours print time
- Final assembly and installation: 30-60 minutes
- Initial calibration: 5 minutes (includes setting the vent's closed and open ends with the button on first startup)

---

## 2. Quick Start

### First-Time Setup

**Prerequisites:**
- PCB assembled with all components soldered
- 3D printed parts installed on your dryer
- Firmware uploaded to XIAO SAMD21 microcontroller

**Installation Steps:**

1. **Install the Controller**
   - Mount the assembled AutoVent onto the top of the sunlu case and plug the cable into the dryer
   - Connect the AC power to the AutoVent
   - Connect USB-C power to the controller

**Important**: If you need assembly instructions for the PCB or 3D printed parts, refer to the build guide included with your PCB kit or visit [3dcreator.shop](https://3dcreator.shop) for detailed assembly tutorials.

2. **Power On**
   - On the very first startup, the vent moves to mid-travel and the controller waits for you to set the vent's closed and open ends with the button (teach mode — see [Servo Setup](#servo-setup)). It waits as long as needed
   - The LED then flashes slowly while the system calibrates
   - After that, the LED will turn solid and the system is ready (later startups take about 10 seconds)
   - If the LED double-blinks instead, the servo travel limits aren't set and the vent won't move; see [Servo Setup](#servo-setup)

3. **Run Learning Mode** (May be required if vent does not immediately open and close as expected)
   - Make sure your dryer is OFF
   - Press and hold the button for 6-7 seconds
   - Follow the LED patterns (see Section 5)
   - Learning takes about 45 seconds total
   - Your settings are automatically saved

4. **Test Operation**
   - Turn on your dryer
   - The vent should open when the heater activates
   - Turn off the heater (fan continues)
   - The vent should stay open, then close after 3 minutes if the fan is still running
   - Turn the dryer fully off (heater and fan)
   - The vent should close right away

**That's it!** Your Auto-Vent Controller is now ready for normal use.

---

## 3. LED Status Indicators

The status LED tells you what the controller is doing:

### Normal Operation

| LED Pattern | Meaning | What's Happening |
|-------------|---------|------------------|
| **SOLID ON** | Active | System is operating normally, monitoring your dryer |
| **OFF** | Standby | System is disabled (press button 2-5s to wake) |
| **1 s ON / 1 s OFF** | Manual vent control | You opened or closed the vent with the button; automatic control is paused (see [Manual Vent Control](#manual-vent-control)) |

### Learning Mode

| LED Pattern | Meaning | What to Do |
|-------------|---------|-----------|
| **SOLID ON** | Ready and Waiting | Make dryer change, then press button when ready |
| **FAST FLASH** | Measuring | Don't touch! Measurement in progress (10 seconds) |
| **3 LONG BLINKS** | Learning Complete | All done! Settings saved, back to normal |

### Calibration

| LED Pattern | Meaning |
|-------------|---------|
| **SLOW FLASH** | Calibrating |
| **FAST FLASH** | Jog Mode in progress |
| **DOUBLE BLINK** | Servo not set up — the vent won't move until the limits are set (see [Servo Setup](#servo-setup)) |

### Servo Teach Mode

| LED Pattern | Meaning |
|-------------|---------|
| **SLOW FLASH** | Step 1: setting the CLOSED end |
| **DOUBLE BLINK** (then a pause) | Step 2: setting the OPEN end |
| **SOLID ON** | Vent moving (button held), or an end was just saved (1 s) |
| **FAST FLASH** | OPEN was too close to CLOSED and the save was rejected (about 1.5 s) |

---

## 4. Button Controls

The single button provides three different functions based on how long you press it, plus a fourth if you hold it while plugging the controller in:

### Short Press (< 2 seconds)

**Function**: Open or close the vent by hand (manual vent control)

**When to Use**:
- To open the vent yourself (for example to let moisture out) or close it, regardless of what the dryer is doing

**What Happens**:
- The vent opens if it was closed, or closes if it was open
- The LED blinks 1 second on / 1 second off while the vent is under manual control
- Automatic vent control is paused until manual mode ends (see [Manual Vent Control](#manual-vent-control))

**Notes**:
- In standby a short press does nothing; hold 2 seconds to wake first
- If the servo's travel limits aren't set yet, a short press doesn't move the vent (see [Servo Setup](#servo-setup))
- A short press no longer recalibrates. The current sensor's zero point is re-measured and the vent moved to closed only at power-up and when waking from standby

### Long Press (2-5 seconds)

**Function**: Enter/Exit Standby Mode

**When to Use**:
- When you want to temporarily disable the controller
- During maintenance or cleaning
- To recalibrate: go into standby, then hold again to wake (make sure the dryer is off)

**What Happens**:
- Entering standby: the vent closes and the LED turns OFF
- Waking: the controller recalibrates (vent moves to its closed position, the current sensor's zero point is re-measured — LED flashes slowly for about 10 seconds), then the LED turns back ON

**Note**: The LED will turn off after 2 seconds. This is normal - keep holding until 5 seconds to avoid accidentally entering learning mode.

### Very Long Press (> 5 seconds)

**Function**: Enter Learning Mode

**When to Use**:
- First-time setup
- Moving to a different dryer
- If vent control becomes unreliable
- After changing the current sensor installation

**What Happens**:
- LED turns off at 2 seconds (keep holding!)
- LED turns back on at 5 seconds
- Learning mode begins (see Section 5)

**Tip**: Count slowly to 7 to be sure you've held long enough.

### Hold While Plugging In

**Function**: Re-teach the Vent's Closed and Open Ends (Teach Mode)

**When to Use**:
- After remounting the servo or the vent gear
- After replacing the servo
- If the vent strains at either end, or doesn't fully open or close

**What Happens**:
- Hold the button down, plug the controller in, and keep holding while the LED blinks until it stays on (the hold is confirmed after 2 seconds; it can take up to about 5 seconds from plugging in), then let go
- After the normal start-up checks, teach mode starts: set the CLOSED end, then the OPEN end, with the button (see [Servo Setup](#servo-setup))
- The new limits are saved, the vent closes, then the normal calibration runs

**Tip**: Letting go while the LED is still blinking just starts up normally.

---

## 5. Learning Mode

Learning Mode teaches the controller to recognize your specific dryer's electrical signature. This should be done once per dryer.

### When to Run Learning Mode

- **Required**: First-time installation
- **Recommended**: After moving to a different dryer
- **Optional**: If you notice the vent not responding correctly

### How to Run Learning Mode

#### Preparation

- Ensure your dryer is completely OFF (heater and fan)
- Clear any obstructions from the vent
- Have your dryer controls within reach
- Budget 2 minutes of your time

#### Step-by-Step Instructions

**PHASE 1: Baseline Measurement**

1. **Start Learning Mode**
   - Press and hold button for 6-7 seconds
   - LED turns off at 2 seconds → **Keep holding!**
   - LED turns back on at 5 seconds → Release button
   - Learning mode begins

2. **LED: SOLID** → Waiting for you
   - **Ensure dryer is completely OFF** (heater and fan)
   - When ready, **press button once**

3. **LED: FAST FLASH** → Measuring baseline
   - System is measuring (10 seconds)
   - **Do not touch anything**
   - LED will automatically go solid when done

---

**PHASE 2: Heater + Fan Measurement**

4. **LED: SOLID** → Waiting for you
   - **Turn your dryer ON** (heater + fan both running)
   - When dryer is running, **press button once**

5. **LED: FAST FLASH** → Measuring heater + fan
   - System is measuring (10 seconds)
   - **Leave dryer running, don't touch**
   - LED will automatically go solid when done

---

**PHASE 3: Fan-Only Measurement**

6. **LED: SOLID** → Waiting for you
   - **Turn heater OFF** (keep fan running)
   - On most dryers: press heat button twice quickly
   - When fan is running alone, **press button once**

7. **LED: FAST FLASH** → Measuring fan only
   - System is measuring (10 seconds)
   - **Leave fan running, don't touch**
   - Wait for completion

---

**COMPLETE!**

8. **LED: 3 LONG BLINKS** → All done!
   - Settings automatically saved to memory
   - System returns to normal operation
   - You can now use your dryer normally

---

### Learning Mode Tips

**Do's:**
- ✅ Follow the LED patterns carefully
- ✅ Let measurements complete (don't interrupt)
- ✅ Make sure your dryer controls work properly
- ✅ Perform learning when dryer is at room temperature

**Don'ts:**
- ❌ Don't rush between phases
- ❌ Don't touch the dryer during FAST FLASH measurements
- ❌ Don't turn off power during learning
- ❌ Don't worry if the vent doesn't move during learning (this is normal)

### If Learning Fails

If learning mode doesn't complete properly:

1. Turn everything off and wait 10 seconds
2. Start over from Phase 1
3. Pay close attention to the LED patterns
4. Ensure your dryer switches modes correctly

---

## 6. Normal Operation

Once learning is complete, the controller works automatically. Here's what to expect:

### Automatic Vent Control

**When Dryer Starts:**
- Heater turns on → Vent opens immediately
- Fan alone does not open the vent

**During Drying Cycle:**
- Vent stays open while the heater is running
- No manual intervention needed

**When Heater Turns Off (fan continues):**
- Vent stays open for 3 more minutes (cooldown delay)
- Then vent automatically closes, even if the fan is still running
- This lets the fan clear warm, moist air before the vent closes

**When Everything Turns Off:**
- Vent closes immediately

### What You Should See

**Normal Behavior:**
- LED is solid ON during operation
- Vent opens when the heater comes on
- Vent stays open while the heater runs
- Vent closes 3 minutes after the heater stops if the fan keeps running, or right away if the dryer turns fully off

**Expected Delays:**
- Vent may take 1-2 seconds to fully open/close
- 3-minute cooldown delay after the heater stops (fan still running) is intentional

### Manual Control (if needed)

While the system is designed for fully automatic operation, you can:

- **Open or close the vent by hand**: Short press (see [Manual Vent Control](#manual-vent-control) below)
- **Disable temporarily**: Press button for 2-5 seconds (standby mode)
- **Recalibrate**: Hold 2 seconds to go into standby, then hold 2 seconds again to wake (or unplug and plug back in)
- **Relearn**: Very long press (5+ seconds) if behavior changes
- **Set servo travel limits**: Hold the button while plugging in to start teach mode, or use **Auto Find** (starts teach mode on this firmware) or **Jog Mode** from the Serial Monitor app (below)

### Manual Vent Control

A short press opens the vent if it is closed, or closes it if it is open. (The **Open Vent** / **Close Vent** buttons in the Serial Monitor app, and `O` / `C` on the serial console, do the same.) The controller is then in **manual** mode:

- Automatic vent control is paused and the vent stays where you put it
- The LED blinks 1 second on / 1 second off
- The serial status line shows `Vent: OPEN (MANUAL)` or `Vent: CLOSED (MANUAL)`

Manual mode ends, and automatic control takes over again, when:

- The dryer's heater or fan turns on or off
- You press again so the vent goes back to where automatic control had it (press, press = back to automatic)
- The controller goes into or wakes from standby, enters learning mode, or the servo ends are re-taught

If the 3-minute cooldown close was counting down when you pressed, it keeps its timer; the close is skipped while you're in manual mode and happens once manual mode ends (if the fan is still running alone).

The vent opens and closes at about 100° per second, whether automatic or manual. The very first move after power-up goes at full speed, because the controller doesn't know where the servo is yet.

### Servo Setup

The servo has no position feedback, so you tell the controller where the vent's closed and open ends are. At power-up (or when waking from standby) with no limits saved, the controller starts teach mode by itself and waits for you. Use this section to set the limits the first time, or to redo them. If no limits are saved, the LED double-blinks and the vent won't move automatically. Saved limits survive power loss.

The servo must be a standard **positional** servo (180° or 270° type), not a 360°/continuous-rotation one. A 270° servo works fine; the angles the controller shows then aren't real degrees (one of its degrees is about 1.5 real degrees), which doesn't matter because you teach the ends.

**With the button (teach mode):**

Teach mode starts by itself when no limits are saved. To redo the limits, unplug the controller, then hold the button down while you plug it back in. Keep holding while the LED blinks until it stays on (confirmed after 2 seconds; it can take up to about 5 seconds from plugging in), then let go. (You can also click **Auto Find** in the Serial Monitor app, or send `A`; on this firmware it starts teach mode.) The vent moves to mid-travel, then:

1. **Set CLOSED** (LED flashes slowly): **hold** the button to move the vent. It moves while you hold (about 25° per second) and stops when you let go. When the vent is fully closed, **double-tap** (press twice quickly, within 0.5 seconds) to save. The LED stays solid for 1 second to confirm.
2. **Set OPEN** (LED double-blinks, then pauses): hold to move the vent until it is fully open, then double-tap to save.

- **Vent moving the wrong way, or went too far?** Let go and hold again. Each new hold reverses direction, like a garage door. (The first hold in step 1 goes the usual way for your hardware version, which may be wrong for your servo — just hold again. The first hold in step 2 heads away from where you saved CLOSED.)
- **Fine adjustment?** Tap (a quick press) to nudge the vent 1° in the same direction as the last movement. A tap never reverses — hold again for that.
- **Vent doesn't move while you hold?** It's probably already at its stop in that direction. Let go and hold again to go the other way.
- **LED flashed fast for a moment after a double-tap?** OPEN was less than 10° from CLOSED and wasn't saved. Keep moving, then double-tap again.

When OPEN is saved, the limits are stored, the vent moves to closed and the controller carries on starting up. There is no time limit — take as long as you need. Sending `Q` from the serial console cancels without changing the saved limits.

**With the Serial Monitor app (Jog Mode):**

1. Click **Jog Mode**. The vent moves to the middle.
2. Use **+1° / -1°** (or **+5° / -5°**) to move toward the closed end until the vent is fully closed. If it stops moving, you're at its stop — step back until it moves again. Click **Set Closed**.
3. Do the same at the open end and click **Set Open**.
4. Click **Save**. The controller saves the new limits and returns to automatic control.

You can also type an angle in the Send box and press Enter to move straight to it. Click **Cancel** to leave without changing anything, or **Defaults** to delete saved limits (teach mode then starts at the next power-up or wake from standby).

---

## 7. Troubleshooting

### Problem: Vent doesn't open when dryer starts

**Possible Causes & Solutions:**

1. **System in standby mode**
   - Check: LED is off
   - Solution: Press button for 2-5 seconds to wake

2. **Learning not performed**
   - Check: First time use or new dryer
   - Solution: Run learning mode (Section 5)

3. **Servo not moving**
   - Check: Listen for servo motor sound
   - Check: If the LED double-blinks, the servo travel limits aren't set — see [Servo Setup](#servo-setup)
   - Check: If the LED blinks 1 s on / 1 s off, the vent is under manual control — press the button again, or wait for the dryer's heater or fan to change state
   - Check: The servo must be a positional (180° or 270°) type; a 360°/continuous-rotation servo can't position the vent
   - Solution: Recalibrate — hold the button 2 seconds to go into standby, then 2 seconds again to wake (or unplug and plug the controller back in)
   - If still stuck: Check servo power connection

4. **Current sensor not reading**
   - Check: With the dryer unplugged, verify one AC conductor runs through the ACS758's IP+ and IP− screw terminals and both screws are tight
   - Check: Verify the sensor cable is plugged into the main board's 3-pin header the right way round (5V to 5V, GND to GND, signal to signal)
   - Check: If the LED flashed fast for about 3 seconds at startup, the current-sensor self-test failed; the Serial Monitor shows why. Send `T` to re-run the test after fixing the wiring
   - Solution: Reconnect sensor, restart controller

### Problem: Vent doesn't close after dryer stops

**Possible Causes & Solutions:**

1. **Vent under manual control**
   - Check: LED blinks 1 s on / 1 s off
   - Solution: Press the button again so the vent goes back to where automatic control had it, or wait for the dryer's heater or fan to change state

2. **Cooldown delay active**
   - If the fan is still running after the heater stopped, this is normal! Wait the full 3 minutes
   - Small parasitic loads can make the controller think the fan is still running

3. **Dryer still drawing current**
   - Check: Does the dryer have a display or light still on?
   - Solution: This is normal if dryer has standby power draw

4. **Thresholds too sensitive**
   - Solution: Run learning mode again

### Problem: Vent opens and closes repeatedly

**Possible Causes & Solutions:**

1. **Threshold too close to actual current**
   - Solution: Run learning mode again
   - Make sure dryer is at stable temperature during learning

2. **Heater cycling on/off**
   - This may be normal dryer behavior
   - Solution: Wait for system to stabilize (30-60 seconds)

3. **Loose sensor connection**
   - Check: With the dryer unplugged, ensure the IP+ / IP− terminal screws are tight and the sensor cable is fully seated
   - Solution: Retighten the terminals and reseat the cable

### Problem: LED flashing patterns don't match guide

**Possible Causes & Solutions:**

1. **Interrupted learning mode**
   - Solution: Press button 2-5 seconds to exit, try again

2. **Low power supply**
   - Check: Using adequate 5V 1A+ power supply
   - Solution: Try different USB power adapter

3. **Firmware issue**
   - Contact support for firmware update

### Problem: Button doesn't respond

**Possible Causes & Solutions:**

1. **Button stuck or damaged**
   - Check: Press firmly and listen for click
   - Solution: May need button replacement

2. **Holding wrong duration**
   - Very long press requires 6+ seconds
   - Count slowly and deliberately

3. **During learning mode**
   - Button doesn't respond during measurements
   - Wait for current phase to complete

4. **During servo setup**
   - In teach mode the button only moves the vent and saves its ends (see [Servo Setup](#servo-setup))
   - In standby a short press does nothing; hold 2 seconds to wake
   - In Jog Mode the button is ignored; click **Save** or **Cancel** in the Serial Monitor app to leave

---

## 8. Maintenance

### Regular Maintenance (Monthly)

1. **Visual Inspection**
   - Check for loose wires or connections
   - Ensure servo arm hasn't come loose
   - Verify vent mechanism moves freely

2. **Clean Sensors**
   - Wipe dust off current sensor

3. **Test Operation**
   - Run a short drying cycle
   - Verify vent opens and closes properly

### Deep Maintenance (Every 6 Months)

1. **Recalibrate**
   - Run learning mode to refresh thresholds
   - Useful if behavior has changed over time

2. **Clean Vent Mechanism**
   - Remove dust and debris from vent
   - Ensure smooth movement
   - Lubricate vent hinges if needed (dry lube only)
   - A light coat of PTFE spray on the gaskets keeps the vent sliding smoothly

3. **Check Connections**
   - Verify all wires secure
   - Tighten any loose screws
   - Inspect for signs of wear

### When to Rerun Learning Mode

- Moved controller to a different dryer
- Significant change in vent behavior
- After replacing current sensor
- After major dryer maintenance
- Every 6-12 months as preventive measure

---

## 9. Safety Information

### General Safety

⚠️ **ELECTRICAL SAFETY**
- This device monitors AC mains voltage (120V or 240V)
- Ensure current sensor is properly rated for your voltage
- Never touch exposed current sensor connections while powered
- Disconnect dryer from power before working on connections

⚠️ **FIRE SAFETY**
- Controller does not prevent dryer malfunction
- Never leave dryer unattended for extended periods
- Ensure proper ventilation around dryer and controller
- Keep controller away from heat sources

⚠️ **MECHANICAL SAFETY**
- Servo motor can pinch fingers
- Keep clear of moving vent mechanism
- Ensure vent can move freely (no obstructions)

### Proper Use

✅ **Do:**
- Use controller within specified temperature range (0°C to 50°C)
- Provide adequate ventilation
- Use specified 5V power supply
- Follow learning mode instructions carefully
- Check connections regularly

❌ **Don't:**
- Don't expose to moisture or liquids
- Don't block vent mechanism
- Don't modify electrical connections without proper knowledge
- Don't use with dryers exceeding 50A current draw
- Don't bypass safety features

### Limitations

This controller is designed to:
- ✅ Automatically control vent based on dryer operation
- ✅ Improve energy efficiency
- ✅ Extend dryer component life

This controller does NOT:
- ❌ Replace dryer safety features (thermostats, fuses)
- ❌ Prevent dryer malfunction
- ❌ Monitor dryer temperature
- ❌ Provide fire detection or suppression

### Environmental Considerations

- **Operating Temperature**: 0°C to 50°C (32°F to 122°F)
- **Storage Temperature**: -20°C to 70°C (-4°F to 158°F)
- **Humidity**: 10% to 90% non-condensing
- **Altitude**: Up to 2000m (6500ft)

### In Case of Emergency

If you smell burning, see smoke, or suspect malfunction:

1. **Immediately unplug the dryer** from wall power
2. **Disconnect controller power**
3. **Do not attempt to use** until inspected
4. **Contact qualified technician** for inspection

### Disposal

When disposing of this device:
- Follow local e-waste regulations
- Do not throw in regular trash
- Remove any batteries (if applicable)
- Consider recycling electronics at designated facility

---

## Support and Contact

### Need Help?

If this guide doesn't solve your problem:

1. Check the Technical Specification document for advanced details
2. Review the troubleshooting section again
3. Visit the [3dcreator.shop](https://3dcreator.shop) support page
4. Check the GitHub repository for community support and discussions

### Firmware and Hardware Updates

**Purchase PCBs and Components:**
- Visit [3dcreator.shop](https://3dcreator.shop) for the latest PCB versions
- Choose between bare PCBs or assembled kits with components

**Download Design Files:**
Check the GitHub repository for:
- Latest firmware versions
- 3D printable STL files
- Schematic and PCB design files
- Bug fixes and new features
- Community support and build guides

**Repository**: [github.com/kgregg384/SUNLU_AMS_Heater_AutoVent](https://github.com/kgregg384/SUNLU_AMS_Heater_AutoVent)

---

## Appendix: Quick Reference

### Button Press Summary

| Duration | Function | LED Response |
|----------|----------|--------------|
| < 2 sec | Open/close vent (manual) | 1 s on / 1 s off while manual |
| 2-5 sec | Standby toggle (waking recalibrates) | OFF → ON or ON → OFF |
| > 5 sec | Learning mode | OFF (2s) → ON (5s) → Learning sequence |
| Hold while plugging in | Teach servo ends | Blinks → ON (let go) → teach mode |

### LED Pattern Quick Reference

| Pattern | Common Meaning |
|---------|----------------|
| Solid | Normal operation, waiting for button press (learning), or teach mode: vent moving / end saved |
| 1 s on / 1 s off | Manual vent control |
| Off | Standby mode |
| Slow flash | Calibrating, or teach mode: setting CLOSED |
| Fast flash | Measuring (learning), Jog Mode, current-sensor self-test failed (3 s at startup), or teach mode: OPEN too close to CLOSED |
| Double blink | Servo not set up (see Servo Setup), or teach mode: setting OPEN |
| 3 long blinks | Learning complete! |

### Learning Mode Quick Steps

1. **Dryer OFF** → Hold button 6s → **SOLID** (press button) → **FAST FLASH** (10s)
2. **Turn dryer ON** → **SOLID** (press button) → **FAST FLASH** (10s)
3. **Turn heater OFF** (fan only) → **SOLID** (press button) → **FAST FLASH** (10s)
4. **3 LONG BLINKS** → Done!

---

**Document Version**: 1.0
**Last Updated**: January 27, 2024
**For Hardware Version**: 1.0
**Firmware Version**: 3.0.0

---

**PCBs and Kits Available**: [3dcreator.shop](https://3dcreator.shop)
**Open Source Repository**: [github.com/kgregg384/SUNLU_AMS_Heater_AutoVent](https://github.com/kgregg384/SUNLU_AMS_Heater_AutoVent)

This is an open-source hardware project. PCBs and component kits available from 3dcreator.shop
