/*
 * PID line follower - 5 IR sensors (A0..A4, left -> right)
 * Differential drive: 2 driven front wheels + rear caster.
 * Black line on a white surface.
 *
 * Wiring (L298N-style driver):
 *   Right motor: OUT1 (red) / OUT2 (black)  -> ENA=D10, IN1=D9, IN2=D8
 *   Left  motor: OUT3 (red) / OUT4 (black)  -> ENB=D5,  IN3=D7, IN4=D6
 *   Sensors left -> right: A0, A1, A2, A3, A4
 *
 * Start-up sequence:
 *   1. Place the robot with the MIDDLE sensor (A2) over the black line.
 *   2. Power on. LED blinks slowly for 1.5 s -> hands off.
 *   3. The robot swings left/right to calibrate every sensor (LED blinks fast).
 *   4. It re-centres on the line, pauses 0.5 s, then starts following.
 *
 * Stability features:
 *   - Per-sensor min/max calibration (works with any IR module, any lighting)
 *   - Automatic detection of whether the sensors read HIGH or LOW on black
 *   - Fixed 250 Hz control loop (constant dt -> predictable PID)
 *   - Low-pass filtered derivative (no jitter from sensor noise)
 *   - Integral anti-windup clamp
 *   - Slows down automatically in curves, speeds up gently on straights
 *   - Motor slew-rate limit (no sudden jerks that make the caster skid)
 *   - Motor dead-band compensation (small corrections actually move the wheel)
 *   - Line-loss handling: drives straight over short gaps, spins toward the
 *     side where the line was last seen in sharp turns, stops if lost too long
 */

// ======================= USER SETTINGS =======================

#define DEBUG 0            // 1 = print sensor values / PID output to Serial (115200)

// ---- Pins ----
const uint8_t R_ENA = 10, R_IN1 = 9, R_IN2 = 8;   // right motor
const uint8_t L_ENB = 5,  L_IN3 = 7, L_IN4 = 6;   // left motor

const uint8_t NUM_SENSORS = 5;
const uint8_t SENSOR_PIN[NUM_SENSORS] = {A0, A1, A2, A3, A4};

// ---- Motor direction ----
// If a wheel turns BACKWARDS when it should go forward, set its flag to true.
const bool INVERT_LEFT  = false;
const bool INVERT_RIGHT = true;

// ---- Motor matching ----
// Smallest PWM at which each wheel starts turning (on the floor, robot loaded).
const int DEADBAND_LEFT  = 35;
const int DEADBAND_RIGHT = 35;
// If the robot drifts on a straight line with corr = 0, scale the faster wheel down.
const float GAIN_LEFT  = 1.00f;
const float GAIN_RIGHT = 1.00f;

// ---- Line polarity ----
// 0 = auto-detect during calibration (recommended)
// 1 = sensor value is HIGH on black,  -1 = sensor value is LOW on black
const int8_t LINE_POLARITY = 0;

// ---- Speeds (0..255) ----
const int BASE_SPEED   = 100;  // speed on straight lines
const int CURVE_SPEED  = 45;   // speed when the line is at the edge of the sensor bar
const int MAX_REVERSE  = 40;  // how hard the inner wheel may run backwards in tight turns
const int SEARCH_SPEED = 120;  // spin speed when the line is lost
const int CAL_SPEED    = 100;  // spin speed during calibration

// ---- PID gains ----
// Error is in "sensor units": -2000 (line under A0) .. 0 (centre) .. +2000 (under A4)
// Output is in PWM units added to one wheel and subtracted from the other.
float Kp = 0.040f;    // PWM per unit of error         (2000 * 0.065 = 130 PWM)
float Ki = 0.015f;       // PWM per (unit * second)       leave 0 unless needed
float Kd = 0.065f;   // PWM per (unit / second)

const float I_LIMIT  = 50.0f;  // max PWM the integral term may contribute
const float D_FILTER = 0.22f;  // derivative low-pass, 0..1 (smaller = smoother but slower)

// ---- Smoothness ----
const float SPEED_DOWN    = 0.30f; // how fast forward speed drops entering a curve (0..1)
const float SPEED_UP      = 0.04f; // how fast it recovers on a straight (0..1)
const int   SLEW_PER_TICK = 25;    // max PWM change per wheel per loop (4 ms)

// ---- Loop timing ----
const unsigned long LOOP_US = 4000;   // 4 ms -> 250 Hz

// ---- Line detection ----
const int NOISE_FLOOR  = 60;      // normalised 0..1000; values below are treated as white
const int LINE_PRESENT = 250;     // at least one sensor above this = line is visible
const unsigned long GAP_MS       = 120;   // drive straight this long over a gap before searching
const unsigned long LOST_STOP_MS = 4000;  // stop motors if the line is lost this long
const int MIN_CONTRAST = 80;      // raw ADC difference black/white needed per sensor

// ---- Calibration sweep ----
const unsigned long CAL_SWEEP_MS = 350;   // time for one half-swing (increase if the
                                          // outer sensors never cross the line)
const uint8_t CAL_CYCLES = 2;

// ===================== END OF USER SETTINGS ====================


int  calMin[NUM_SENSORS];
int  calMax[NUM_SENSORS];
int  sensorVal[NUM_SENSORS];          // normalised 0 (white) .. 1000 (black)
bool lineIsHigh = true;

int curLeft = 0, curRight = 0;        // current (slew-limited) motor commands

float integral  = 0;
float lastError = 0;
float dFiltered = 0;
float speedNow  = 0;
bool  wasLost   = true;
unsigned long lastSeenMs = 0;
unsigned long nextTickUs = 0;

#if DEBUG
uint8_t debugCounter = 0;
#endif


// ------------------------------------------------------------------
//  Motors
// ------------------------------------------------------------------
void writeMotor(uint8_t en, uint8_t inA, uint8_t inB, int cmd,
                bool invert, int deadband, float gain) {
  if (invert) cmd = -cmd;
  int mag = abs(cmd);

  if (mag < 4) {                      // essentially zero -> coast
    digitalWrite(inA, LOW);
    digitalWrite(inB, LOW);
    analogWrite(en, 0);
    return;
  }

  // dead-band compensation: map 1..255 onto deadband..255
  int pwm = map(mag, 1, 255, deadband, 255);
  pwm = constrain((int)(pwm * gain), 0, 255);

  digitalWrite(inA, cmd > 0 ? HIGH : LOW);
  digitalWrite(inB, cmd > 0 ? LOW  : HIGH);
  analogWrite(en, pwm);
}

// left/right: -255..255, positive = forward
void setMotors(int left, int right, bool useSlew = true) {
  left  = constrain(left,  -255, 255);
  right = constrain(right, -255, 255);

  if (useSlew) {
    curLeft  += constrain(left  - curLeft,  -SLEW_PER_TICK, SLEW_PER_TICK);
    curRight += constrain(right - curRight, -SLEW_PER_TICK, SLEW_PER_TICK);
  } else {
    curLeft  = left;
    curRight = right;
  }

  writeMotor(L_ENB, L_IN3, L_IN4, curLeft,  INVERT_LEFT,  DEADBAND_LEFT,  GAIN_LEFT);
  writeMotor(R_ENA, R_IN1, R_IN2, curRight, INVERT_RIGHT, DEADBAND_RIGHT, GAIN_RIGHT);
}

void stopMotors() {
  setMotors(0, 0, false);
}


// ------------------------------------------------------------------
//  Sensors
// ------------------------------------------------------------------
int normalise(int raw, uint8_t i, bool highOnBlack) {
  int range = calMax[i] - calMin[i];
  if (range < 1) range = 1;
  long v = (long)(raw - calMin[i]) * 1000L / range;
  v = constrain(v, 0L, 1000L);
  if (!highOnBlack) v = 1000 - v;
  return (int)v;
}

void readSensors() {
  for (uint8_t i = 0; i < NUM_SENSORS; i++) {
    int v = normalise(analogRead(SENSOR_PIN[i]), i, lineIsHigh);
    sensorVal[i] = (v < NOISE_FLOOR) ? 0 : v;
  }
}

// Returns true if the line is visible. pos: -2000 (left) .. +2000 (right)
bool getLinePosition(float &pos) {
  long weighted = 0, sum = 0;
  int  maxVal = 0;
  for (uint8_t i = 0; i < NUM_SENSORS; i++) {
    weighted += (long)sensorVal[i] * ((int)i * 1000 - 2000);
    sum      += sensorVal[i];
    if (sensorVal[i] > maxVal) maxVal = sensorVal[i];
  }
  if (maxVal < LINE_PRESENT || sum == 0) return false;
  pos = (float)weighted / (float)sum;
  return true;
}


// ------------------------------------------------------------------
//  Calibration
// ------------------------------------------------------------------
void blinkLed(unsigned long periodMs) {
  digitalWrite(LED_BUILTIN, (millis() / periodMs) % 2);
}

void sweep(int dir, unsigned long durationMs) {
  // dir = +1 spin right (clockwise), -1 spin left
  setMotors(dir * CAL_SPEED, -dir * CAL_SPEED, false);
  unsigned long t0 = millis();
  while (millis() - t0 < durationMs) {
    for (uint8_t i = 0; i < NUM_SENSORS; i++) {
      int raw = analogRead(SENSOR_PIN[i]);
      if (raw < calMin[i]) calMin[i] = raw;
      if (raw > calMax[i]) calMax[i] = raw;
    }
    blinkLed(80);
  }
  stopMotors();
  delay(60);   // let the robot settle before reversing
}

void failForever(const __FlashStringHelper *msg) {
  stopMotors();
  Serial.println(msg);
  while (true) {           // very fast blink = error
    digitalWrite(LED_BUILTIN, HIGH); delay(60);
    digitalWrite(LED_BUILTIN, LOW);  delay(60);
  }
}

void calibrate() {
  for (uint8_t i = 0; i < NUM_SENSORS; i++) {
    calMin[i] = 1023;
    calMax[i] = 0;
  }

  // Snapshot while centred on the line (used for polarity detection)
  int snap[NUM_SENSORS];
  for (uint8_t i = 0; i < NUM_SENSORS; i++) snap[i] = analogRead(SENSOR_PIN[i]);

  // Swing right, left, back to centre - each sensor crosses the line
  for (uint8_t c = 0; c < CAL_CYCLES; c++) {
    sweep(+1, CAL_SWEEP_MS);
    sweep(-1, CAL_SWEEP_MS * 2);
    sweep(+1, CAL_SWEEP_MS);
  }

  // Contrast check
  for (uint8_t i = 0; i < NUM_SENSORS; i++) {
    if (calMax[i] - calMin[i] < MIN_CONTRAST) {
      Serial.print(F("Sensor A")); Serial.print(i);
      Serial.print(F(" min=")); Serial.print(calMin[i]);
      Serial.print(F(" max=")); Serial.println(calMax[i]);
      failForever(F("Calibration failed: too little contrast. Check sensor height "
                    "(2-10 mm), potentiometers, or increase CAL_SWEEP_MS."));
    }
  }

  // Polarity
  if (LINE_POLARITY == 1)       lineIsHigh = true;
  else if (LINE_POLARITY == -1) lineIsHigh = false;
  else {
    int centre = normalise(snap[2], 2, true);
    int outer  = (normalise(snap[0], 0, true) + normalise(snap[4], 4, true)) / 2;
    if (abs(centre - outer) < 150) {
      Serial.println(F("Warning: polarity unclear (was A2 on the line at start?). "
                       "Assuming HIGH on black. Set LINE_POLARITY to force it."));
      lineIsHigh = true;
    } else {
      lineIsHigh = centre > outer;
    }
  }

  Serial.print(F("Calibration OK. Line reads "));
  Serial.println(lineIsHigh ? F("HIGH on black") : F("LOW on black"));
  for (uint8_t i = 0; i < NUM_SENSORS; i++) {
    Serial.print(F("  A")); Serial.print(i);
    Serial.print(F(": ")); Serial.print(calMin[i]);
    Serial.print(F(" .. ")); Serial.println(calMax[i]);
  }
}

// After calibration, rotate until the line is under the middle sensor
void centreOnLine() {
  unsigned long t0 = millis();
  int dir = 1;
  while (millis() - t0 < 2500) {
    readSensors();
    float pos;
    if (getLinePosition(pos)) {
      if (fabs(pos) < 250) break;
      dir = (pos > 0) ? 1 : -1;
    }
    setMotors(dir * (CAL_SPEED - 20), -dir * (CAL_SPEED - 20), false);
    delay(3);
  }
  stopMotors();
}


// ------------------------------------------------------------------
//  Setup
// ------------------------------------------------------------------
void setup() {
  Serial.begin(115200);

  pinMode(R_ENA, OUTPUT); pinMode(R_IN1, OUTPUT); pinMode(R_IN2, OUTPUT);
  pinMode(L_ENB, OUTPUT); pinMode(L_IN3, OUTPUT); pinMode(L_IN4, OUTPUT);
  pinMode(LED_BUILTIN, OUTPUT);
  stopMotors();

  // 1.5 s to take your hands off
  unsigned long t0 = millis();
  while (millis() - t0 < 1500) blinkLed(250);

  calibrate();
  centreOnLine();

  digitalWrite(LED_BUILTIN, HIGH);   // solid LED = running
  delay(500);

  lastSeenMs = millis();
  nextTickUs = micros();
}


// ------------------------------------------------------------------
//  Main control loop (fixed rate)
// ------------------------------------------------------------------
void loop() {
  if ((long)(micros() - nextTickUs) < 0) return;   // wait for next tick
  nextTickUs += LOOP_US;
  const float dt = LOOP_US * 1e-6f;

  readSensors();
  float pos;
  bool seen = getLinePosition(pos);
  unsigned long nowMs = millis();

  if (seen) {
    lastSeenMs = nowMs;
    float error = pos;                       // + means line is to the right

    if (wasLost) {                           // avoid a derivative kick on re-acquire
      lastError = error;
      dFiltered = 0;
      integral  = 0;
      wasLost   = false;
    }

    // --- PID ---
    if (Ki > 0) {
      integral += error * dt;
      float iMax = I_LIMIT / Ki;
      integral = constrain(integral, -iMax, iMax);
    }
    float deriv = (error - lastError) / dt;
    dFiltered += D_FILTER * (deriv - dFiltered);
    lastError = error;

    float correction = Kp * error + Ki * integral + Kd * dFiltered;

    // --- Speed scheduling: slow down when the line is far off-centre ---
    float k = fabs(error) / 1500.0f;
    if (k > 1.0f) k = 1.0f;
    float targetSpeed = BASE_SPEED - (BASE_SPEED - CURVE_SPEED) * k;
    speedNow += ((targetSpeed < speedNow) ? SPEED_DOWN : SPEED_UP) * (targetSpeed - speedNow);

    int left  = (int)(speedNow + correction);
    int right = (int)(speedNow - correction);
    left  = constrain(left,  -MAX_REVERSE, 255);
    right = constrain(right, -MAX_REVERSE, 255);
    setMotors(left, right);

#if DEBUG
    if (++debugCounter >= 25) {              // every 100 ms
      debugCounter = 0;
      for (uint8_t i = 0; i < NUM_SENSORS; i++) { Serial.print(sensorVal[i]); Serial.print(' '); }
      Serial.print(F("| e=")); Serial.print((int)error);
      Serial.print(F(" c=")); Serial.print((int)correction);
      Serial.print(F(" L=")); Serial.print(curLeft);
      Serial.print(F(" R=")); Serial.println(curRight);
    }
#endif
  } else {
    // --- Line lost ---
    wasLost = true;
    unsigned long lostFor = nowMs - lastSeenMs;

    if (lostFor > LOST_STOP_MS) {
      stopMotors();                          // give up; resumes if line reappears
      speedNow = 0;
    } else if (fabs(lastError) < 1000 && lostFor < GAP_MS) {
      int s = (int)speedNow;                 // line was centred -> probably a gap
      setMotors(s, s);
    } else {
      // line left the bar on one side -> spin toward that side
      int dir = (lastError > 0) ? 1 : -1;
      setMotors(dir * SEARCH_SPEED, -dir * SEARCH_SPEED);
      speedNow = CURVE_SPEED;
    }
  }
}