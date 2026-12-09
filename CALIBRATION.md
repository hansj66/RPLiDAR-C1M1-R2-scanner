# IMU calibration (BNO055)

The BNO055 has three sensors that each need calibration: gyroscope, magnetometer and accelerometer. The ESP32 firmware stores the calibration in its flash and loads it again on every boot, so you normally only need to do this once. You only need to redo it if you move the rig to a very different magnetic environment, or if heading or tilt start drifting.

## Current state (2026-12-09)

A full calibration is stored in flash: gyro, mag and accelerometer. Bosch's routine did eventually reach accel = 3 and the firmware saved it automatically. The stored accelerometer offsets are X −0.45, Y −2.29, Z +0.15 m/s². With them, |a| reads about 9.7 m/s² at rest. Use the procedure below to redo the calibration, or if |a| drifts away from about 9.8.

## Why there is our own accelerometer calibration

Bosch's built-in accelerometer calibration is hard to complete on this sensor: the status often climbs to 1 and drops back to 0. Raw measurements show why. The accelerometer's **Y axis has an offset of about −2.3 m/s² (≈0.24 g)**, about three times the datasheet's typical ±80 mg. Standing upright, the sensor reads |a| ≈ 11.9 m/s² instead of 9.81. The X axis is fine (offset ≈ 0.13 m/s²).

| Face pointing up | acc X | acc Y | acc Z |
|---|---|---|---|
| Y down (rig standing normally) | 0.42 | −11.92 | 0.30 |
| Y up | −0.26 | +7.27 | 0.10 |
| X down | −9.89 | −1.16 | 0.90 |
| X up | 9.62 | −2.12 | −0.60 |
| Z down | 0.07 | −2.17 | −9.72 |

The firmware therefore also has its own 6-position accelerometer calibration, which doesn't rely on Bosch's routine converging. It writes the offsets it measures straight into the BNO055 and stores them in flash. Our accelerometer offsets always take precedence over anything the BNO055 estimates in the background.

## Before you start

1. Make sure the current firmware is on the ESP32. Close the `lidarmap` app first, because it holds the serial port:
   ```
   cd firmware
   ~/.platformio/penv/bin/pio run -t upload
   ```
   Flashing does not erase stored calibration.
2. Start the app:
   ```
   go run ./cmd/lidarmap
   ```
   The window shows the calibration status (0–3 per sensor) and the measured acceleration |a|. Firmware messages (lines starting with `#`) appear at the bottom of the window and in the terminal.

## Procedure

Do the steps in this order. The gyroscope and magnetometer are calibrated by the BNO055 itself while it runs. The accelerometer uses our own routine.

### 1. Gyroscope

Leave the rig completely still on the table for a few seconds. **gyro** goes to 3.

### 2. Magnetometer

Pick the rig up and move it slowly in a figure-8 in the air, turning it through all orientations, until **mag** reaches 3. Keep it away from laptops, speakers, steel table legs and other magnetic objects, because they distort the field and give a wrong north.

### 3. Accelerometer (our own routine)

1. Press **C** in the app window. The firmware switches to raw mode and prints `acccal: started` and a list of the faces it still needs. A face is named after the axis that points **up**: `X+`, `X-`, `Y+`, `Y-`, `Z+`, `Z-`.
2. Rest the rig on one of its sides on the table and **leave it completely still for about 2 seconds**. Resting it against something is better than holding it by hand. The firmware prints `acccal: <face> recorded`.
3. Move it to the next side. It has to move between recordings, so a single position is never recorded twice by accident.
4. Repeat until all six faces are recorded. In sensor terms, for this mounting:

   | Face | Rig position |
   |---|---|
   | `Y-` | standing normally on its base |
   | `Y+` | upside down, on top of the lidar |
   | `Z+` | lying on its back (IMU board facing the ceiling) |
   | `Z-` | lying on its front (IMU board facing the table) |
   | `X+` | lying on its left side (the right side faces up) |
   | `X-` | lying on its right side (the left side faces up) |

   The firmware works out which face is up from the readings, so the order doesn't matter, and you don't need to get the names right. Each side just needs to be within roughly ±25° of flat. If it isn't, you'll see `acccal: sensor is tilted, rest it flat on one face`.

5. When all six are in, the firmware prints the result for each axis, for example:
   ```
   acccal: axis Y  up 7.27  down -11.92  ->  offset -2.33 m/s^2, 1 g reads 9.60 m/s^2
   acccal: done, accel offsets saved
   ```
   It rejects results with an offset above 5 m/s² or with 1 g reading outside 8–11.5 m/s², and then saves nothing.

Press **Esc** at any time to cancel; the previous calibration is restored. The routine also cancels itself after 5 minutes.

### 4. Check the result

- **|a|** in the app should read about **9.8 m/s²** in any position while the rig is still. The red dot next to it lights up when it is off by more than 0.5. Before calibration it reads about 11.9 standing upright.
- The **accel** status shown by the BNO055 may stay at 0–1 even after our calibration. That is expected and harmless: it reflects Bosch's own routine, which doesn't affect the offsets we wrote.

### 5. Saving and reloading

- Our accelerometer offsets are saved as soon as the routine completes.
- The full set (gyro and mag included) is saved automatically the first time **gyro = 3 and mag = 3** after a boot. The firmware prints `saved calibration offsets: …`.
- On every boot the firmware prints `restored calibration offsets from flash` and `restored accel offsets …`. Right after a boot the status numbers can show 0 for a while, even though the offsets are already in use. A little movement brings gyro and mag back to 3.

## Serial commands (for reference)

The app sends these for you, but you can also type them in a serial terminal at 115200 baud:

| Key | Action |
|---|---|
| `a` | start the 6-position accelerometer calibration |
| `x` | cancel it |
| `s` | save the current offsets to flash now |
| `c` | clear all stored offsets (gyro, mag and accel) |
| `r` | print raw accel/mag/gyro readings and BNO055 status registers |
