# Sentinel-Drive — Electrical Engineering Wiring, Layout & BOM Reference

## 1. Bill of Materials (Native Tinkercad Components)

| Designator | Qty | Tinkercad Component Name | Value / Inspector Setting | Role |
|---|---|---|---|---|
| U1 | 1 | Arduino Uno R3 | Default (5V logic) | Main microcontroller |
| BB1 | 1 | Breadboard Small | 30-col dual-rail | Prototyping & rail isolation |
| U2 | 1 | H-bridge Motor Driver (L293D) | DIP-16 | Dual DC motor H-bridge |
| M1, M2 | 2 | Hobby Gearmotor | Default | Left (M1) & Right (M2) drive |
| BT1 | 1 | 1.5V Battery | `Count = 4` (6.0V) | Dedicated motor power rail |
| US1 | 1 | Ultrasonic Distance Sensor (HC-SR04) | 4-pin | Forward obstacle ranging |
| SV1 | 1 | Micro Servo | Default | Radar turret (30°/90°/150°) |
| RV1 | 1 | Potentiometer | `10 kΩ` | Simulated current-sense load |
| SW1 | 1 | Pushbutton | Normally-open tactile | E-Stop & Fault Reset |
| SW2 | 1 | Slideswitch | SPDT | Auto (`GND`) / Manual (`HIGH`) |
| D1 | 1 | LED RGB | `Common Cathode` | State status indicator |
| R1–R3 | 3 | Resistor | `220 Ω` | RGB current-limiting resistors |
| BZ1 | 1 | Piezo | Passive buzzer | Audible chirp & fault alarm |

## 2. Compact Breadboard Layout & Rail Isolation
- **Top Rails (`+` / `-`):** `+5V` Logic Rail (**Red**) from Uno `5V`, `GND` (**Black**) from Uno `GND`.
- **Bottom Rails (`+` / `-`):** `+6V` Motor Power Rail (**Orange**) from `4×1.5V` Battery `+`, `GND` (**Black**) from Battery `-`.
- **Common GND Tie:** Crisp 90° **Black** jumper along the outside left edge of the breadboard tying Bottom `-` (col 2 rail hole) to Top `-` (col 3 rail hole). **Never bridge Top `+` (`5V`) to Bottom `+` (`6V`).**
- **Breadboard Column Grouping (Left-to-Right):**
  - `Cols 2–4`: `Potentiometer` (`10 kΩ`, `Term 1` routed `f2 -> col 1 -> Top -` col 2 rail hole, `Term 2` routed `f4 -> f5 -> Top +` col 4 rail hole)
  - `Cols 6–8`: `Slideswitch` (`Left = AUTO`, `Right = MANUAL`)
  - `Cols 10–12`: `Pushbutton` (`E-Stop` / `Fault Reset`, centered across ravine `e/f` beside `L293D` with `col 13` empty space)
  - `Cols 14–21`: `L293D` Dual H-Bridge (straddling center ravine `e/f`, notch LEFT)
  - `Cols 25–28`: `LED RGB` (`Common Cathode`) + 3× `220 Ω` resistors (`cols 25, 27, 28`)

## 3. Pin-by-Pin Wiring Table & Wire Color Standard

| Component | Pin | Target | Wire Color | Notes |
|---|---|---|---|---|
| Power | Uno `5V` | Top `+` rail | Red | Logic rail (`+5V`) |
| Power | Uno `GND` | Bottom `-` rail | Black | Logic & common ground |
| Power | Battery `+` (6V) | Bottom `+` rail | Orange | Motor power rail (`+6V`) |
| Power | Battery `-` | Bottom `-` rail | Black | Tied to Top `-` rail via outer left loop |
| L293D (U2) | Pin 1 (`EN1,2`, `a14`) | Arduino `D5` | Green | Left PWM (Timer0) |
| L293D (U2) | Pin 2 (`IN1`, `a15`) | Arduino `D2` | Blue | Left direction A |
| L293D (U2) | Pin 3 (`OUT1`, `a16`) | Left Gearmotor `M2+` | Brown | Positive RPM in forward cruise |
| L293D (U2) | Pins 4, 5 (`GND`, `a17/a18`) | Bottom `-` rail | Black | Direct vertical drop |
| L293D (U2) | Pin 6 (`OUT2`, `a19`) | Left Gearmotor `M2-` | White | Left motor return |
| L293D (U2) | Pin 7 (`IN2`, `a20`) | Arduino `D4` | Turquoise | Left direction B |
| L293D (U2) | Pin 8 (`VCC2`, `a21`) | Bottom `+` rail (`6V`) | Orange | Direct vertical drop |
| L293D (U2) | Pin 9 (`EN3,4`, `j21`) | Arduino `D6` | Green | Right PWM (Timer0) |
| L293D (U2) | Pin 10 (`IN3`, `j20`) | Arduino `D7` | Blue | Right direction A |
| L293D (U2) | Pin 11 (`OUT3`, `j19`) | Right Gearmotor `M1+` | Brown | Positive RPM in forward cruise |
| L293D (U2) | Pins 12, 13 (`GND`, `j17/j18`) | Top `-` rail | Black | Direct vertical drop |
| L293D (U2) | Pin 14 (`OUT4`, `j16`) | Right Gearmotor `M1-` | White | Right motor return |
| L293D (U2) | Pin 15 (`IN4`, `j15`) | Arduino `D8` | Turquoise | Right direction B |
| L293D (U2) | Pin 16 (`VCC1`, `j14`) | Top `+` rail (`5V`) | Red | Direct vertical drop |
| Micro Servo | `Power` / `GND` / `Signal` | Top `+5V` / Top `-` / `D9` | Red / Black / Orange | Timer1 `Servo.h` |
| HC-SR04 | `VCC` / `TRIG` / `ECHO` / `GND` | Top `+5V` / `D10` / `D11` / Top `-` | Red / Purple / Pink / Black | Digital I/O |
| Piezo | `Positive (+)` / `Negative (-)` | Arduino `D12` / Top `-` | Yellow / Black | Timer2 `tone()` |
| Pushbutton | `1b` (`j10`) / `2b` (`j12`) | Arduino `D3` / Top `-` | Gray / Black | Internal `INPUT_PULLUP` |
| Slideswitch | `Term 1` (`j6`) / `Common` (`f7`) | Top `-` / Arduino `A4` | Black / Purple | `LOW` = Auto, `HIGH` = Manual |
| Potentiometer | `Term 1` (`f2`) / `Wiper` (`f3`) / `Term 2` (`f4`) | Top `-` / `A0` / Top `+5V` | Black / Yellow / Red | 0–100% simulated load |
| RGB LED | `Red` (`25`) / `Cathode` (`26`) / `Blue` (`27`) / `Green` (`28`) | `A1` (`220 Ω`) / Top `-` / `A3` (`220 Ω`) / `A2` (`220 Ω`) | Red / Black / Blue / Green | Pin order verified via tooltip |
