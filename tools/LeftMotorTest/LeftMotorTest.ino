/*
 * LEFT MOTOR TEST - drives ONLY the left motor. Right motor is kept OFF.
 *
 * Wiring (same as LineFollowerPID):
 *   Left  motor: OUT3 (red) / OUT4 (black)  -> ENB=D5,  IN3=D7, IN4=D6
 *   Right motor: ENA=D10, IN1=D9, IN2=D8   (held OFF)
 *
 * On power-up the left motor runs FORWARD at FULL power (PWM 255) and keeps running.
 * The on-board LED stays lit while the motor is powered.
 *
 * Optional Serial control (Serial Monitor, 115200 baud, any line ending):
 *   f = forward     b = backward     s = stop
 *   + = PWM +25     - = PWM -25      m = max (255)
 *   t = automatic test cycle: forward 2 s, stop 1 s, backward 2 s, stop 1 s, ramp 0->255
 */

const uint8_t L_ENB = 5, L_IN3 = 7, L_IN4 = 6;    // left motor
const uint8_t R_ENA = 10, R_IN1 = 9, R_IN2 = 8;   // right motor (kept off)

int pwm = 255;
int direction = 1;   // 1 = forward, -1 = backward, 0 = stop

void applyLeft() {
  if (direction == 0 || pwm == 0) {
    digitalWrite(L_IN3, LOW);
    digitalWrite(L_IN4, LOW);
    analogWrite(L_ENB, 0);
    digitalWrite(LED_BUILTIN, LOW);
  } else {
    digitalWrite(L_IN3, direction > 0 ? HIGH : LOW);
    digitalWrite(L_IN4, direction > 0 ? LOW  : HIGH);
    analogWrite(L_ENB, pwm);
    digitalWrite(LED_BUILTIN, HIGH);
  }
}

void report() {
  Serial.print(F("Left motor: "));
  Serial.print(direction > 0 ? F("FORWARD") : direction < 0 ? F("BACKWARD") : F("STOPPED"));
  Serial.print(F("  PWM="));
  Serial.print(pwm);
  Serial.print(F("  IN3=")); Serial.print(digitalRead(L_IN3));
  Serial.print(F(" IN4="));  Serial.println(digitalRead(L_IN4));
}

void testCycle() {
  Serial.println(F("Test: forward 2 s"));
  direction = 1;  pwm = 255; applyLeft(); delay(2000);
  Serial.println(F("Test: stop 1 s"));
  direction = 0;  applyLeft(); delay(1000);
  Serial.println(F("Test: backward 2 s"));
  direction = -1; pwm = 255; applyLeft(); delay(2000);
  Serial.println(F("Test: stop 1 s"));
  direction = 0;  applyLeft(); delay(1000);

  Serial.println(F("Test: ramp forward 0 -> 255 (note the PWM where the wheel starts)"));
  direction = 1;
  for (pwm = 0; pwm <= 255; pwm += 5) {
    applyLeft();
    Serial.print(F("  PWM=")); Serial.println(pwm);
    delay(150);
  }
  pwm = 255;
  applyLeft();
  Serial.println(F("Test done - left motor left running forward at 255."));
}

void setup() {
  Serial.begin(115200);

  pinMode(L_ENB, OUTPUT); pinMode(L_IN3, OUTPUT); pinMode(L_IN4, OUTPUT);
  pinMode(R_ENA, OUTPUT); pinMode(R_IN1, OUTPUT); pinMode(R_IN2, OUTPUT);
  pinMode(LED_BUILTIN, OUTPUT);

  // Right motor OFF
  digitalWrite(R_IN1, LOW);
  digitalWrite(R_IN2, LOW);
  analogWrite(R_ENA, 0);

  // Left motor ON, forward, full power
  applyLeft();
  Serial.println(F("LEFT MOTOR TEST - running forward at full power."));
  Serial.println(F("Commands: f b s + - m t"));
  report();
}

void loop() {
  if (!Serial.available()) return;
  char c = Serial.read();

  switch (c) {
    case 'f': direction = 1;  break;
    case 'b': direction = -1; break;
    case 's': direction = 0;  break;
    case '+': pwm = min(pwm + 25, 255); break;
    case '-': pwm = max(pwm - 25, 0);   break;
    case 'm': pwm = 255; break;
    case 't': testCycle(); break;
    default:  return;      // ignore newlines and other characters
  }
  applyLeft();
  report();
}
