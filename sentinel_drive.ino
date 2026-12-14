#include <Servo.h>

// ================= PIN ASSIGNMENTS =================
// L293D Left Motor
const uint8_t PIN_L_EN   = 5;   // PWM (Timer0)
const uint8_t PIN_L_IN1  = 2;
const uint8_t PIN_L_IN2  = 4;

// L293D Right Motor
const uint8_t PIN_R_EN   = 6;   // PWM (Timer0)
const uint8_t PIN_R_IN1  = 7;
const uint8_t PIN_R_IN2  = 8;

// Sensors & Actuators
const uint8_t PIN_SERVO  = 9;   // Servo (Timer1)
const uint8_t PIN_TRIG   = 10;
const uint8_t PIN_ECHO   = 11;
const uint8_t PIN_BUZZER = 12;  // tone() (Timer2)

// Safety & UI
const uint8_t PIN_ESTOP  = 3;   // Pushbutton (INPUT_PULLUP)
const uint8_t PIN_LOAD   = A0;  // Potentiometer (Simulated Current Sense)
const uint8_t PIN_LED_R  = A1;
const uint8_t PIN_LED_G  = A2;
const uint8_t PIN_LED_B  = A3;
const uint8_t PIN_MODE   = A4;  // Slide switch: LOW = AUTO, HIGH = MANUAL

// ================= TUNING PARAMETERS =================
const int CRUISE_SPEED        = 210;  // Target forward PWM (0..255)
const int TURN_SPEED          = 180;  // Pivot PWM
const int REVERSE_SPEED       = 160;  // Backup PWM
const int PWM_DEADBAND        = 25;   // Minimum PWM before motor cuts to 0
const int RAMP_STEP           = 15;   // PWM change per 20 ms tick (~0.28s ramp)

const int OBSTACLE_DIST_CM    = 40;   // Obstacle trigger distance
const int NEAR_FIELD_CM       = 15;   // Manual-mode forward collision limit
const int OVERLOAD_TRIP_PCT   = 85;   // Current-sense fault threshold (%)
const int OVERLOAD_CLEAR_PCT  = 75;   // Hysteresis threshold to allow reset (%)
const unsigned long OVERLOAD_DEBOUNCE_MS = 250;

const unsigned long RAMP_INTERVAL_MS      = 20;
const unsigned long SONAR_INTERVAL_MS     = 65;
const unsigned long TELEMETRY_INTERVAL_MS = 300;
const unsigned long REVERSE_TIME_MS       = 800;
const unsigned long TURN_TIME_MS          = 700;

const unsigned long BUTTON_DEBOUNCE_MS    = 50;
const unsigned long MODE_DEBOUNCE_MS      = 40;
const unsigned long SCAN_WAIT_LEFT_MS     = 900;
const unsigned long SCAN_WAIT_RIGHT_MS    = 1050;
const unsigned long SCAN_CENTER_MS        = 250;
const unsigned long FAULT_LED_BLINK_MS    = 250;
const unsigned long FAULT_BEEP_MS         = 500;
const unsigned long SONAR_TIMEOUT_US      = 25000UL;
const int SONAR_MAX_CM                    = 400;

// ================= STATE MACHINE =================
enum RoverState {
  STATE_CRUISE,
  STATE_SCAN,
  STATE_REVERSE,
  STATE_TURN_LEFT,
  STATE_TURN_RIGHT,
  STATE_MANUAL,
  STATE_FAULT
};

const __FlashStringHelper* stateName(RoverState s);
void enterState(RoverState next, unsigned long now);

enum ScanPhase {
  SCAN_IDLE,
  SCAN_WAIT_LEFT,
  SCAN_READ_LEFT,
  SCAN_WAIT_RIGHT,
  SCAN_READ_RIGHT,
  SCAN_CENTER
};

RoverState state = STATE_CRUISE;
ScanPhase scanPhase = SCAN_IDLE;

Servo radarServo;

// Motor ramp state (signed: -255..+255)
int currentLeftPwm  = 0;
int currentRightPwm = 0;
int targetLeftPwm   = 0;
int targetRightPwm  = 0;

// Sensor & servo telemetry state
int currentServoDeg = 90;
int sonarBuf[3]     = {100, 100, 100};
uint8_t sonarIdx    = 0;
uint8_t cruiseWarmup = 0;
int filteredDistCm  = 100;
int loadPct         = 0;

// Radar scan scratchpad
int scanSamples[3]  = {100, 100, 100};
uint8_t scanSampleIdx = 0;
int scanLeftCm      = 100;
int scanRightCm     = 100;

// Manual teleop state
char manualCmd = 'X';
bool nearFieldWarned = false;

// Timing trackers
unsigned long stateEnterMs     = 0;
unsigned long scanPhaseMs      = 0;
unsigned long lastRampMs       = 0;
unsigned long lastSonarMs      = 0;
unsigned long lastTelemetryMs  = 0;
unsigned long overloadStartMs  = 0;
unsigned long lastFaultLedMs   = 0;
unsigned long lastFaultBeepMs  = 0;
bool faultLedOn                = false;

// Debounced inputs
int estopLastRead              = HIGH;
int estopStable                = HIGH;
unsigned long estopDebounceMs  = 0;

int modeLastRead               = LOW;
int modeStable                 = LOW;
unsigned long modeDebounceMs   = 0;

// ================= HELPER FUNCTIONS =================

int median3(int a, int b, int c) {
  if ((a <= b && b <= c) || (c <= b && b <= a)) return b;
  if ((b <= a && a <= c) || (c <= a && a <= b)) return a;
  return c;
}

void setServoAngle(int deg) {
  if (deg < 0) deg = 0;
  if (deg > 180) deg = 180;
  currentServoDeg = deg;
  radarServo.write(deg);
}

void setRgb(bool r, bool g, bool b) {
  digitalWrite(PIN_LED_R, r ? HIGH : LOW);
  digitalWrite(PIN_LED_G, g ? HIGH : LOW);
  digitalWrite(PIN_LED_B, b ? HIGH : LOW);
}

void applyMotorChannel(uint8_t pinEn, uint8_t pinIn1, uint8_t pinIn2, int pwm) {
  int mag = pwm < 0 ? -pwm : pwm;
  if (mag < PWM_DEADBAND) {
    digitalWrite(pinIn1, LOW);
    digitalWrite(pinIn2, LOW);
    analogWrite(pinEn, 0);
    return;
  }
  if (mag > 255) mag = 255;

  if (pwm > 0) {
    digitalWrite(pinIn1, HIGH);
    digitalWrite(pinIn2, LOW);
  } else {
    digitalWrite(pinIn1, LOW);
    digitalWrite(pinIn2, HIGH);
  }
  analogWrite(pinEn, mag);
}

void applyMotors() {
  applyMotorChannel(PIN_L_EN, PIN_L_IN1, PIN_L_IN2, currentLeftPwm);
  applyMotorChannel(PIN_R_EN, PIN_R_IN1, PIN_R_IN2, currentRightPwm);
}

void cutMotorsImmediate() {
  targetLeftPwm   = 0;
  targetRightPwm  = 0;
  currentLeftPwm  = 0;
  currentRightPwm = 0;
  applyMotors();
}

int stepToward(int current, int target) {
  if (current < target) {
    current += RAMP_STEP;
    if (current > target) current = target;
  } else if (current > target) {
    current -= RAMP_STEP;
    if (current < target) current = target;
  }
  if (target == 0 && (current > -PWM_DEADBAND && current < PWM_DEADBAND)) {
    current = 0;
  }
  return current;
}

void rampMotors(unsigned long now) {
  if (state == STATE_FAULT) return;
  if (now - lastRampMs < RAMP_INTERVAL_MS) return;
  lastRampMs = now;

  currentLeftPwm  = stepToward(currentLeftPwm, targetLeftPwm);
  currentRightPwm = stepToward(currentRightPwm, targetRightPwm);
  applyMotors();
}

int readRawSonarCm() {
  digitalWrite(PIN_TRIG, LOW);
  delayMicroseconds(2);
  digitalWrite(PIN_TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(PIN_TRIG, LOW);

  unsigned long duration = pulseIn(PIN_ECHO, HIGH, SONAR_TIMEOUT_US);
  if (duration == 0) return SONAR_MAX_CM;
  int cm = (int)(duration / 58UL);
  if (cm <= 0) cm = 1;
  if (cm > SONAR_MAX_CM) cm = SONAR_MAX_CM;
  return cm;
}

void pushSonarSample(int cm) {
  sonarBuf[sonarIdx] = cm;
  sonarIdx = (sonarIdx + 1) % 3;
  filteredDistCm = median3(sonarBuf[0], sonarBuf[1], sonarBuf[2]);
}

void primeSonarBuffer() {
  int first = readRawSonarCm();
  sonarBuf[0] = first;
  sonarBuf[1] = first;
  sonarBuf[2] = first;
  sonarIdx = 0;
  filteredDistCm = first;
}

int readLoadPercent() {
  int raw = analogRead(PIN_LOAD);
  long pct = (raw * 100L + 511L) / 1023L;
  if (pct < 0) pct = 0;
  if (pct > 100) pct = 100;
  return (int)pct;
}

const __FlashStringHelper* stateName(RoverState s) {
  switch (s) {
    case STATE_CRUISE:     return F("CRUISE");
    case STATE_SCAN:       return F("SCAN");
    case STATE_REVERSE:    return F("REVERSE");
    case STATE_TURN_LEFT:  return F("TURN_LEFT");
    case STATE_TURN_RIGHT: return F("TURN_RIGHT");
    case STATE_MANUAL:     return F("MANUAL");
    case STATE_FAULT:      return F("FAULT");
    default:               return F("UNKNOWN");
  }
}

void applyManualTargets() {
  switch (manualCmd) {
    case 'W':
      if (filteredDistCm < NEAR_FIELD_CM) {
        targetLeftPwm  = 0;
        targetRightPwm = 0;
      } else {
        targetLeftPwm  = CRUISE_SPEED;
        targetRightPwm = CRUISE_SPEED;
      }
      break;
    case 'A':
      targetLeftPwm  = -TURN_SPEED;
      targetRightPwm = TURN_SPEED;
      break;
    case 'D':
      targetLeftPwm  = TURN_SPEED;
      targetRightPwm = -TURN_SPEED;
      break;
    case 'S':
      targetLeftPwm  = -REVERSE_SPEED;
      targetRightPwm = -REVERSE_SPEED;
      break;
    case 'X':
    default:
      targetLeftPwm  = 0;
      targetRightPwm = 0;
      break;
  }
}

void enterState(RoverState next, unsigned long now) {
  state = next;
  stateEnterMs = now;

  switch (next) {
    case STATE_CRUISE:
      setRgb(false, true, false);  // Green
      setServoAngle(90);
      targetLeftPwm  = CRUISE_SPEED;
      targetRightPwm = CRUISE_SPEED;
      cruiseWarmup   = 3;          // Require 3 fresh forward sonar reads at 90 deg
      scanPhase      = SCAN_IDLE;
      break;

    case STATE_SCAN:
      setRgb(true, true, false);   // Yellow
      targetLeftPwm  = 0;
      targetRightPwm = 0;
      tone(PIN_BUZZER, 1200, 100);
      setServoAngle(150);
      scanPhase   = SCAN_WAIT_LEFT;
      scanPhaseMs = now;
      break;

    case STATE_REVERSE:
      setRgb(true, false, true);   // Magenta
      setServoAngle(90);
      targetLeftPwm  = -REVERSE_SPEED;
      targetRightPwm = -REVERSE_SPEED;
      break;

    case STATE_TURN_LEFT:
      setRgb(false, true, true);   // Cyan
      setServoAngle(90);
      targetLeftPwm  = -TURN_SPEED;
      targetRightPwm = TURN_SPEED;
      break;

    case STATE_TURN_RIGHT:
      setRgb(false, true, true);   // Cyan
      setServoAngle(90);
      targetLeftPwm  = TURN_SPEED;
      targetRightPwm = -TURN_SPEED;
      break;

    case STATE_MANUAL:
      setRgb(false, false, true);  // Blue
      setServoAngle(90);
      manualCmd       = 'X';
      nearFieldWarned = false;
      targetLeftPwm   = 0;
      targetRightPwm  = 0;
      scanPhase       = SCAN_IDLE;
      break;

    case STATE_FAULT:
      cutMotorsImmediate();
      noTone(PIN_BUZZER);
      faultLedOn     = true;
      setRgb(true, false, false);  // Red
      tone(PIN_BUZZER, 1000, 200);
      lastFaultLedMs  = now;
      lastFaultBeepMs = now;
      scanPhase       = SCAN_IDLE;
      break;
  }
}

void triggerFault(const __FlashStringHelper* reason, unsigned long now) {
  if (state == STATE_FAULT) return;
  enterState(STATE_FAULT, now);
  Serial.print(F("[FAULT] "));
  Serial.println(reason);
}

void attemptFaultReset(unsigned long now) {
  if (state != STATE_FAULT) return;
  loadPct = readLoadPercent();
  if (loadPct > OVERLOAD_CLEAR_PCT) {
    Serial.println(F("[WARN] Cannot reset: Load still above 75%!"));
    tone(PIN_BUZZER, 300, 160);
    return;
  }
  noTone(PIN_BUZZER);
  tone(PIN_BUZZER, 1800, 180);
  overloadStartMs = 0;
  Serial.println(F("[INFO] Fault cleared. Resuming operation."));
  if (modeStable == HIGH) {
    enterState(STATE_MANUAL, now);
  } else {
    enterState(STATE_CRUISE, now);
  }
}

void pollEstopButton(unsigned long now) {
  int reading = digitalRead(PIN_ESTOP);
  if (reading != estopLastRead) {
    estopDebounceMs = now;
    estopLastRead = reading;
  }
  if ((now - estopDebounceMs) >= BUTTON_DEBOUNCE_MS && reading != estopStable) {
    int prev = estopStable;
    estopStable = reading;
    if (prev == HIGH && estopStable == LOW) {
      if (state == STATE_FAULT) {
        attemptFaultReset(now);
      } else {
        triggerFault(F("ESTOP_BUTTON_PRESSED"), now);
      }
    }
  }
}

void pollModeSwitch(unsigned long now) {
  int reading = digitalRead(PIN_MODE);
  if (reading != modeLastRead) {
    modeDebounceMs = now;
    modeLastRead = reading;
  }
  if ((now - modeDebounceMs) >= MODE_DEBOUNCE_MS && reading != modeStable) {
    modeStable = reading;
    if (state != STATE_FAULT) {
      if (modeStable == HIGH) {
        Serial.println(F("[MODE] MANUAL (Serial W/A/S/D/X)"));
        enterState(STATE_MANUAL, now);
      } else {
        Serial.println(F("[MODE] AUTO (Autonomous Radar)"));
        enterState(STATE_CRUISE, now);
      }
    }
  }
}

void pollOvercurrentWatchdog(unsigned long now) {
  loadPct = readLoadPercent();
  if (state == STATE_FAULT) {
    overloadStartMs = 0;
    return;
  }
  if (loadPct >= OVERLOAD_TRIP_PCT) {
    if (overloadStartMs == 0) {
      overloadStartMs = now;
    } else if ((now - overloadStartMs) >= OVERLOAD_DEBOUNCE_MS) {
      triggerFault(F("OVERCURRENT_LOAD_EXCEEDED"), now);
    }
  } else {
    overloadStartMs = 0;
  }
}

void pollSerialCommands(unsigned long now) {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\r' || c == '\n' || c == ' ' || c == '\t') continue;
    if (c >= 'a' && c <= 'z') c -= 32;

    if (c == 'R') {
      if (state == STATE_FAULT) {
        attemptFaultReset(now);
      } else {
        Serial.println(F("[INFO] Not in FAULT state."));
      }
      continue;
    }

    if (state == STATE_MANUAL) {
      if (c == 'W' || c == 'A' || c == 'S' || c == 'D' || c == 'X') {
        if (c == 'W' && filteredDistCm < NEAR_FIELD_CM) {
          manualCmd = 'X';
          applyManualTargets();
          tone(PIN_BUZZER, 1500, 140);
          Serial.println(F("[WARN] Near-field obstacle (<15cm)! Forward blocked."));
        } else {
          manualCmd = c;
          nearFieldWarned = false;
          applyManualTargets();
          Serial.print(F("[CMD] "));
          Serial.println(manualCmd);
        }
      }
    }
  }
}

void updateScanState(unsigned long now) {
  switch (scanPhase) {
    case SCAN_WAIT_LEFT:
      if (now - scanPhaseMs >= SCAN_WAIT_LEFT_MS) {
        scanSampleIdx = 0;
        scanPhase     = SCAN_READ_LEFT;
        lastSonarMs   = now - SONAR_INTERVAL_MS;
      }
      break;

    case SCAN_READ_LEFT:
      if (now - lastSonarMs >= SONAR_INTERVAL_MS) {
        lastSonarMs = now;
        int d = readRawSonarCm();
        scanSamples[scanSampleIdx++] = d;
        filteredDistCm = d;
        if (scanSampleIdx >= 3) {
          scanLeftCm = median3(scanSamples[0], scanSamples[1], scanSamples[2]);
          setServoAngle(30);
          scanPhase   = SCAN_WAIT_RIGHT;
          scanPhaseMs = now;
        }
      }
      break;

    case SCAN_WAIT_RIGHT:
      if (now - scanPhaseMs >= SCAN_WAIT_RIGHT_MS) {
        scanSampleIdx = 0;
        scanPhase     = SCAN_READ_RIGHT;
        lastSonarMs   = now - SONAR_INTERVAL_MS;
      }
      break;

    case SCAN_READ_RIGHT:
      if (now - lastSonarMs >= SONAR_INTERVAL_MS) {
        lastSonarMs = now;
        int d = readRawSonarCm();
        scanSamples[scanSampleIdx++] = d;
        filteredDistCm = d;
        if (scanSampleIdx >= 3) {
          scanRightCm = median3(scanSamples[0], scanSamples[1], scanSamples[2]);
          setServoAngle(90);
          Serial.print(F("[SCAN] Left="));
          Serial.print(scanLeftCm);
          Serial.print(F("cm | Right="));
          Serial.print(scanRightCm);
          Serial.println(F("cm"));
          scanPhase   = SCAN_CENTER;
          scanPhaseMs = now;
        }
      }
      break;

    case SCAN_CENTER:
      if (now - scanPhaseMs >= SCAN_CENTER_MS) {
        if (scanLeftCm < OBSTACLE_DIST_CM && scanRightCm < OBSTACLE_DIST_CM) {
          enterState(STATE_REVERSE, now);
        } else if (scanLeftCm >= scanRightCm) {
          enterState(STATE_TURN_LEFT, now);
        } else {
          enterState(STATE_TURN_RIGHT, now);
        }
      }
      break;

    case SCAN_IDLE:
    default:
      break;
  }
}

void updateStateMachine(unsigned long now) {
  // Periodic sonar update outside SCAN (SCAN manages its own 3-sample bursts)
  if (state != STATE_SCAN && state != STATE_FAULT) {
    if (now - lastSonarMs >= SONAR_INTERVAL_MS) {
      lastSonarMs = now;
      int rawCm = readRawSonarCm();
      pushSonarSample(rawCm);
      if (cruiseWarmup > 0) {
        if (cruiseWarmup == 3) {
          sonarBuf[0] = rawCm;
          sonarBuf[1] = rawCm;
          sonarBuf[2] = rawCm;
          filteredDistCm = rawCm;
        }
        cruiseWarmup--;
      }
    }
  }

  switch (state) {
    case STATE_CRUISE:
      if (cruiseWarmup == 0 && filteredDistCm < OBSTACLE_DIST_CM) {
        enterState(STATE_SCAN, now);
      }
      break;

    case STATE_SCAN:
      updateScanState(now);
      break;

    case STATE_REVERSE:
      if (now - stateEnterMs >= REVERSE_TIME_MS) {
        enterState(STATE_TURN_RIGHT, now);
      }
      break;

    case STATE_TURN_LEFT:
    case STATE_TURN_RIGHT:
      if (now - stateEnterMs >= TURN_TIME_MS) {
        enterState(STATE_CRUISE, now);
      }
      break;

    case STATE_MANUAL:
      if (manualCmd == 'W' && filteredDistCm < NEAR_FIELD_CM) {
        manualCmd = 'X';
        applyManualTargets();
        if (!nearFieldWarned) {
          nearFieldWarned = true;
          tone(PIN_BUZZER, 1500, 160);
          Serial.println(F("[WARN] Near-field collision override (<15cm)!"));
        }
      } else if (filteredDistCm >= NEAR_FIELD_CM) {
        nearFieldWarned = false;
      }
      break;

    case STATE_FAULT:
      if (now - lastFaultLedMs >= FAULT_LED_BLINK_MS) {
        lastFaultLedMs = now;
        faultLedOn = !faultLedOn;
        setRgb(faultLedOn, false, false);
      }
      if (now - lastFaultBeepMs >= FAULT_BEEP_MS) {
        lastFaultBeepMs = now;
        tone(PIN_BUZZER, 1000, 180);
      }
      break;
  }
}

void publishTelemetry(unsigned long now) {
  if (now - lastTelemetryMs < TELEMETRY_INTERVAL_MS) return;
  lastTelemetryMs = now;

  Serial.print(F("[STATE] "));
  Serial.print(stateName(state));
  Serial.print(F(" | Dist: "));
  Serial.print(filteredDistCm);
  Serial.print(F("cm | PWM(L/R): "));
  Serial.print(currentLeftPwm);
  Serial.print('/');
  Serial.print(currentRightPwm);
  Serial.print(F(" | Load: "));
  Serial.print(loadPct);
  Serial.print(F("% | Servo: "));
  Serial.print(currentServoDeg);
  Serial.println(F(" deg"));
}

// ================= ARDUINO ENTRY POINTS =================

void setup() {
  pinMode(PIN_L_EN,   OUTPUT);
  pinMode(PIN_L_IN1,  OUTPUT);
  pinMode(PIN_L_IN2,  OUTPUT);
  pinMode(PIN_R_EN,   OUTPUT);
  pinMode(PIN_R_IN1,  OUTPUT);
  pinMode(PIN_R_IN2,  OUTPUT);

  pinMode(PIN_TRIG,   OUTPUT);
  pinMode(PIN_ECHO,   INPUT);
  pinMode(PIN_BUZZER, OUTPUT);

  pinMode(PIN_ESTOP,  INPUT_PULLUP);
  pinMode(PIN_LOAD,   INPUT);
  pinMode(PIN_LED_R,  OUTPUT);
  pinMode(PIN_LED_G,  OUTPUT);
  pinMode(PIN_LED_B,  OUTPUT);
  pinMode(PIN_MODE,   INPUT_PULLUP);

  cutMotorsImmediate();
  setRgb(false, false, false);

  Serial.begin(9600);
  radarServo.attach(PIN_SERVO);
  setServoAngle(90);
  delay(50);
  primeSonarBuffer();

  unsigned long now = millis();
  modeStable   = digitalRead(PIN_MODE);
  modeLastRead = modeStable;
  estopStable  = digitalRead(PIN_ESTOP);
  estopLastRead = estopStable;
  loadPct      = readLoadPercent();

  Serial.println(F("=== Sentinel-Drive Controller Online ==="));
  if (modeStable == HIGH) {
    Serial.println(F("[MODE] MANUAL (Serial W/A/S/D/X)"));
    enterState(STATE_MANUAL, now);
  } else {
    Serial.println(F("[MODE] AUTO (Autonomous Radar)"));
    enterState(STATE_CRUISE, now);
  }
}

void loop() {
  unsigned long now = millis();

  pollEstopButton(now);
  pollModeSwitch(now);
  pollOvercurrentWatchdog(now);
  pollSerialCommands(now);
  updateStateMachine(now);
  rampMotors(now);
  publishTelemetry(now);
}
