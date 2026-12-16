# IMU Glider Orientation & Tailfin Pitch Demo

Live orientation-tracking and tailfin actuation demo for the research presentation. A BNO085 9-DoF IMU and a Futaba RS304MD servo motor are connected to a Raspberry Pi 4B. Sensor orientation and servo state are streamed over a dedicated network to a laptop.

The laptop renders a split-screen display:
- **Left 2/3:** 3D procedural glider tracking real-world orientation in place, including synchronous tailfin pitching.
- **Right 1/3:** 2D close-up of the tailfin pitching mechanism with real-time degree readout, visual exaggeration, and mode indicator.

```
BNO085 (SPI)   \
                 --> Raspberry Pi 4B (C backend) --> TCP (Wi-Fi / Ethernet) --> Laptop (Python + tkinter)
RS304MD (PWM0) /
```

This directory is independent of `integrate/`. It does not access the MS5837 pressure sensor.

## Controls

All controls are captured directly by the laptop display window. **Click the window first to ensure keyboard focus.**

| Key | Action |
|---|---|
| `t` | Temporary hardware Z-tare on the BNO085, then reset the display reference pose |
| `,` | Decrease tailfin angle by 1° (clamped to −15°) |
| `.` | Increase tailfin angle by 1° (clamped to +15°) |
| `r` | Reset tailfin angle to 0° (neutral) |
| `d` | Toggle automated sinusoidal demo sweep (frequency modulates smoothly between 3.5 s and 1.5 s periods) |
| `x` | Request graceful shutdown of both the Pi demo application and the laptop viewer |

Closing the window triggers the same clean exit path as `x`. Neither command powers off or halts the Raspberry Pi OS.

## Directory Layout

| Path | Purpose |
|---|---|
| `demo/rpi/main.c` | Application lifecycle, 1 ms real-time owner loop, tare & servo command dispatch, clean exit |
| `demo/rpi/demo_imu.c`, `.h` | BNO085 session wrapper, quaternion acquisition, temporary Z-tare sequence |
| `demo/rpi/demo_servo.c`, `.h` | Linux hardware PWM driver (`/sys/class/pwm`), ±15° clamping, and sinusoidal demo sweep |
| `demo/rpi/demo_link.c`, `.h` | TCP server, non-blocking telemetry publisher, incoming command parser |
| `demo/rpi/Makefile` | Builds `demo/rpi/bin/imu_demo` |
| `demo/motor_test/motor_test.c` | Standalone CLI test utility for the Futaba RS304MD servo |
| `demo/laptop/main.py` | Network thread, split tkinter window (2/3 3D + 1/3 2D), reference capture, hotkeys |
| `demo/laptop/glider.py` | Procedural 3D glider mesh, quaternion rotation, and 2D tailfin close-up renderer |

## Requirements

### Raspberry Pi 4B

- **BNO085 IMU Wiring (PCB revision):**
  - SPI: SCK (GPIO 11 / Pin 23), MISO (GPIO 9 / Pin 21), MOSI (GPIO 10 / Pin 19)
  - CS: GPIO 17 (Pin 11)
  - INT: GPIO 4 (Pin 7)
  - RST: GPIO 27 (Pin 13)
  - WAKE: GPIO 22 (Pin 15)
- **Futaba RS304MD Servo Wiring:**
  - Signal (White): GPIO 12 (PWM0 / Physical Pin 32)
  - Power (Red) & Ground (Black): External 5.0 V – 7.4 V power supply (common GND with Pi)
- Linux hardware PWM overlay enabled in `/boot/firmware/config.txt` (or `/boot/config.txt`):
  ```ini
  dtoverlay=pwm,pin=12,func=4
  ```
  *(Requires a reboot after adding).*
- Build dependencies: `gcc`, `make`, `libgpiod-dev`, `pthreads`, `librt`.
- SH-2 submodule initialized.

### Laptop

- Python 3.x with tkinter (included by default in official python.org Windows releases).
- No external Python packages required (uses standard library `math`, `socket`, `threading`, `tkinter`).
- Dedicated Wi-Fi or Ethernet connection sharing a subnet with the Pi.

## Build and Run

### 1. Build on the Raspberry Pi

From the repository root:

```bash
git submodule update --init --recursive
make -C demo/rpi clean && make -C demo/rpi
```

### 2. Launch the Pi Backend

```bash
sudo ./demo/rpi/bin/imu_demo
```

Optional real-time scheduling:
```bash
sudo ./demo/rpi/bin/imu_demo --rt
```

Wait until the console displays:
```
Listening on TCP port 8765.
```

### 3. Hold Glider in Reference Pose

Position the physical glider in the **reference pose**:
- Nose pointing to the audience's screen-left
- Wings horizontal / parallel to the screen
- Dorsal / top facing upward

The software assumes this reference pose upon connection; no hardware tare occurs at startup.

### 4. Launch the Laptop Viewer

From `demo/laptop` on the presentation laptop (replace `10.0.1.6` with your Pi's actual IP):

```powershell
python main.py 10.0.1.6 --axes=-x,y,-z --inverse-quaternion
```

To run fullscreen for the presentation:
```powershell
python main.py 10.0.1.6 --axes=-x,y,-z --inverse-quaternion --fullscreen
```

## Presentation Tuning

At the top of `demo/laptop/main.py`:

```python
TAIL_DISPLAY_SCALE = 1.5   # Exaggeration factor on screen (readout still shows true degrees)
TAIL_DISPLAY_SIGN  = 1     # Set to -1 to invert the visual tailfin pitch direction
```

At the top of `demo/rpi/demo_servo.c`:

```c
#define DEMO_PERIOD_SLOW_SEC 3.5    /* Slowest period during demo sweep */
#define DEMO_PERIOD_FAST_SEC 1.5    /* Fastest period during demo sweep */
#define DEMO_RAMP_SEC        10.0   /* Ramp duration between periods */
```

## What `t` Does

Pressing `t` executes a temporary hardware Z-tare on the BNO085:
1. Puts the BNO085 session into configuration mode and allows it to settle for 2.0 s.
2. Sends the tare command targeting only the Z axis (`IMU_SESSION_TARE_AXES_Z`), re-referencing heading without altering pitch/roll gravity vectors.
3. Does **not** write to non-volatile flash (no persistence requested).
4. Restores 100 Hz production sampling and increments the reference counter.
5. The laptop viewer captures the first fresh post-tare quaternion as its display baseline.

## Network Protocol Reference

Single TCP stream carrying newline-delimited ASCII strings on port `8765`.

### Pi to Laptop

| Format | Description |
|---|---|
| `H 1 <session_id>` | Initial connection handshake |
| `D 1 <serial> <reference> <epoch> <seq> <age_ms> <valid> <phase> <tare_id> <tare_result> <error> <acc> <qw> <qx> <qy> <qz> <servo_angle> <servo_demo>` | 50 Hz telemetry frame |
| `E <tare_id>` | Tare request rejected (sensor busy) |
| `BYE` | Clean backend shutdown acknowledgment |

### Laptop to Pi

| Command | Action |
|---|---|
| `T <id>` | Trigger temporary Z-tare with sequence ID `<id>` |
| `M -` | Step servo −1° |
| `M +` | Step servo +1° |
| `M R` | Reset servo to 0° |
| `M D` | Toggle automated demo sweep |
| `X` | Request application termination |

## Pre-Presentation Checklist

- [ ] Confirm common ground between the external servo power supply and the Raspberry Pi header.
- [ ] Ensure the router / Wi-Fi access point has client isolation turned off.
- [ ] Verify `Test-NetConnection 10.0.1.6 -Port 8765` connects cleanly from the laptop.
- [ ] Test `t` (tare) with the glider held parallel to the screen.
- [ ] Test `.` and `,` to confirm tailfin actuation through its full range.
- [ ] Test `d` to confirm the frequency-modulated sweep runs smoothly.
- [ ] Press `x` to verify both the viewer closes and the Pi backend exits cleanly.
