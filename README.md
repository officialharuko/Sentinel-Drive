# Sentinel-Drive

**Dual-Rail Autonomous & Teleoperated Rover Controller (Embedded Capstone Prototype)**

**Sentinel-Drive** is an embedded motor-control capstone prototype built and verified in Autodesk Tinkercad Circuits. It eliminates common embedded robotics failures—single-supply brownouts, hardware timer IRQ collisions, L293D H-bridge shoot-through, noisy ultrasonic false triggers, and stalled-motor thermal overcurrent—using strict `+5V` / `+6V` rail isolation, non-blocking `millis()` scheduling, soft-ramp PWM, median-filtered radar avoidance, and latched safety interlocks.

> **Interactive Tinkercad Circuit:** [Sentinel-Drive on Tinkercad](https://www.tinkercad.com/things/b23IrwLP4y2)  
> **Showcase Video & Captions:** [Sentinel-Drive_Showcase.mp4](./Sentinel-Drive_Showcase.mp4) | [Sentinel-Drive_Showcase.srt](./Sentinel-Drive_Showcase.srt)

---

## Visual Overview

| Breadboard & Orthogonal Wiring | Schematic View (ERC Verified) |
|---|---|
| ![Sentinel-Drive Breadboard Wiring](./assets/sentinel_wiring.png) | ![Sentinel-Drive Schematic View](./assets/sentinel_schematic.png) |

| Live Simulation & Serial Monitor | Arduino C++ Firmware Architecture |
|---|---|
| ![Sentinel-Drive Live Simulation](./assets/sentinel_simulation.png) | ![Sentinel-Drive Firmware Slides](./assets/sentinel_firmware.png) |

---

## Architecture & Core Capabilities

- **Isolated Dual Power Rails:** Top breadboard rail carries regulated `+5V` Uno logic power (`Red`); bottom rail carries dedicated `4×1.5V AA` (`+6V`) motor power (`Orange`), joined exclusively through a single outer-left common `GND` loop (`Black`) with zero `5V`/`6V` bridges.
- **Conflict-Free ATmega328P Timer Allocation:**
  - `Timer0`: Left/Right `L293D` enable PWM (`D5`, `D6`)
  - `Timer1`: Micro-servo radar turret (`D9`, `Servo.h`)
  - `Timer2`: Passive piezo audible alerts (`D12`, `tone()`)
- **Non-Blocking 7-State FSM & Soft-Ramp Drive:** Zero `delay()` loops inside `loop()`. Motor PWM ramps by `+15` every `20 ms` (`CRUISE_SPEED = 210`) with `PWM_DEADBAND = 25` coast protection (pulling `IN1`/`IN2` low before reversing).
- **3-Sample Median Radar Obstacle Avoidance:** `HC-SR04` (`TRIG D10`, `ECHO D11`) with a `25 ms` timeout guard (`400 cm` fallback) triggers when filtered distance `< 40 cm`, dwelling at `150°` (left) and `30°` (right) before centering at `90°`, reversing `800 ms` (`-160 PWM`) if both sides are blocked, or pivoting clear.
- **Multi-Layer Active Safety Interlocks:**
  - **Overcurrent Watchdog:** Analog load potentiometer (`A0`) `>= 85%` for `250 ms` trips `STATE_FAULT` with `cutMotorsImmediate()` (`0 RPM` bypass) and pulsed `1000 Hz` piezo alarm.
  - **Reset Hysteresis:** Tactile pushbutton (`D3`, `INPUT_PULLUP`) rejects resets with a `300 Hz` tone until simulated load drops `<= 75%`, confirming clearance at `1800 Hz`.
  - **Hardware E-Stop & Manual Guard:** Pressing `D3` while driving latches an immediate fault (clearable cleanly when safe via button or Serial `'R'`). In `STATE_MANUAL` (`A4 = HIGH`, `W/A/S/D/X` serial teleop), obstacles `< 15 cm` trigger a `1500 Hz` collision override locking forward `'W'` while preserving reverse `'S'`.

---

## Repository Contents

| File | Purpose |
|---|---|
| [`sentinel_drive.ino`](./sentinel_drive.ino) | Complete non-blocking ATmega328P Arduino C++ firmware (`691` lines) |
| [`wiring_and_bom.md`](./wiring_and_bom.md) | Component BOM, breadboard column map, wire color standard & pin-by-pin netlist |
| [`Sentinel-Drive_Showcase.mp4`](./Sentinel-Drive_Showcase.mp4) | `1080p` light-mode walkthrough video (architecture, code slides, live simulation, SFX & subtitles) |
| [`Sentinel-Drive_Showcase.srt`](./Sentinel-Drive_Showcase.srt) | Time-synced closed captions (`103` cues) |
| [`assets/`](./assets) | Wiring, schematic ERC, live serial simulation, and 4-panel firmware walkthrough screenshots |

---

## Tech Stack Used

- **Hardware & Electronics:** Arduino Uno R3 (`ATmega328P`), `L293D` Dual H-Bridge, Dual Hobby Gearmotors, `HC-SR04` Ultrasonic Distance Sensor, Micro Servo, `10 kΩ` Load Potentiometer, Tactile Pushbutton, SPDT Slideswitch, Piezo Buzzer, Common-Cathode RGB LED (`3× 220 Ω`)
- **Firmware & Simulation:** Arduino C++ (`sentinel_drive.ino`), Autodesk Tinkercad Circuits & Schematic View ERC
- **Media, Subtitles & Voice Pipeline:** Python (`Pillow`, `OpenCV`, `NumPy`), `FFmpeg` (`libx264`/`AAC`, `-14 LUFS` loudness normalization, `sidechaincompress` audio ducking), styled `.ass` / `.srt` subtitles, and offline CPU `Chatterbox-Turbo ONNX` voice synthesis
- **AI Tool Assisted:** **Gemini 4 Hydrogen** — assisted with electrical-engineering orthogonal wiring & inspection, live Tinkercad simulation validation, Python/FFmpeg frame-synced video editing & code callouts, and an offline `Chatterbox-Turbo ONNX` voice-cloning workflow.

---

## Verified Simulation Test Scenarios

1. **Startup & Cruise (`AUTO`):** Load `16%`, green RGB LED, servo locked at `90°`, smooth ramp to `PWM 210/210` (`~123 RPM`).
2. **Obstacle Scan & Recovery:** Target placed at `25 cm` (`< 40 cm`) triggers yellow `STATE_SCAN`, `1200 Hz` chirp, `150°` / `30°` / `90°` sweep, `800 ms` magenta reverse, cyan pivot, and resumption of green cruise.
3. **Overcurrent Fault & Hysteresis:** Potentiometer `>= 85%` triggers instant `0 RPM` cutoff; reset at `100%` rejected (`[WARN]`); reset at `12%` (`<= 75%`) clears cleanly (`[INFO]`); `D3` E-stop verified + Serial `'R'` reset.
4. **Manual Teleop & Near-Field Override:** Slideswitch `HIGH` (`STATE_MANUAL`, blue RGB), `W`/`A`/`S`/`D`/`X` response verified, and `< 15 cm` forward collision override blocks `'W'` while allowing reverse `'S'`.
