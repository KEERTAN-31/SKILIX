#include <Arduino.h>
#include <avr/interrupt.h>

#ifndef cbi
#define cbi(sfr, bit) (_SFR_BYTE(sfr) &= ~_BV(bit))
#endif
#ifndef sbi
#define sbi(sfr, bit) (_SFR_BYTE(sfr) |= _BV(bit))
#endif

// =====================================
// MOTOR DRIVER — TB6612FNG (EXACT SAME PINS)
// =====================================
const byte PWMA = 2;
const byte AIN1 = 4;
const byte AIN2 = 3;
const byte PWMB = 8;
const byte BIN1 = 6;
const byte BIN2 = 7;
const byte STBY = 5;

// =====================================
// BUTTONS AND LEDS (EXACT SAME PINS)
// =====================================
const byte CAL_BUTTON = 9;
const byte START_BUTTON = 10;
const byte LED1 = 11;
const byte LED2 = 12;

// =====================================
// TRACK POLARITY
// =====================================
const bool IS_BLACK_LINE = true; // true = black line on white, false = white line on black

// =====================================
// 8 ANALOG SENSORS — LEFT TO RIGHT
// =====================================
const byte sensorPins[8] = { A0, A1, A2, A3, A4, A5, A6, A7 };
const int weights[8] = { -8, -4, -2, -1, 1, 2, 4, 8 };

int sensorMinimum[8] = { 1023, 1023, 1023, 1023, 1023, 1023, 1023, 1023 };
int sensorMaximum[8] = { 0, 0, 0, 0, 0, 0, 0, 0 };
int sensorValues[8];
int analogValues[8];
int binaryValues[8];
int lockedBinaryValues[8];

// =====================================
// LINE LOCK & GAP BRIDGE SETTINGS
// =====================================
const float LINE_LOCK_FILTER = 0.85;
const float LINE_LOCK_MAX_JUMP = 4.0;
const float TURN_LOCK_THRESHOLD = 2.0;
const unsigned long GAP_BRIDGE_MS = 35; // Hold straight across broken-line gaps for 35 ms

float lockedLinePosition = 0;
bool lineLockValid = false;
int turnLockDirection = 0;
unsigned long lineLostTime = 0;
bool wasLost = false;

// =====================================
// 2000 RPM ANTI-SKID SPEED SETTINGS
// =====================================
const int START_SPEED = 70;          // Gentle launch speed to prevent wheelspin
const int STRAIGHT_SPEED = 130;      // Higher straightaway speed
const int CORNER_MIN_SPEED = 110;     // Minimum forward speed during sharp turns
const int MAX_SPEED = 160;           // Absolute PWM ceiling
const int MIN_REVERSE_SPEED = -165;  // Reverse braking limit for sharp pivots
const int CALIBRATION_SPEED = 120;    // Controlled spin speed during calibration
const int RECOVER_FWD_SPEED = 120;   // Line-lost pivot outer wheel
const int RECOVER_REV_SPEED = 120;   // Line-lost pivot inner wheel
const int UTURN_SPEED = 105;

int currentCruiseSpeed = START_SPEED;

// =====================================
// TUNED PID SETTINGS (SMOOTH STRAIGHTS + CRISP TURNS)
// =====================================
float KP = 0.038;   // Smooth straight tracking without micro-oscillation
float KD = 0.68;    // Strong damping for 2000 RPM corner entry
float KI = 0.0;

float error = 0;
float lastError = 0;
float integral = 0;
int correction = 0;

// =====================================
// MOTOR DIRECTION
// =====================================
const bool INVERT_MOTOR_A = true;
const bool INVERT_MOTOR_B = true;

// =====================================
// SOFTWARE PWM
// =====================================
volatile uint8_t pwmA = 0;
volatile uint8_t pwmB = 0;
volatile uint8_t pwmPhase = 0;

// =====================================
// ROBOT STATE
// =====================================
bool calibrated = false;
bool running = false;
bool lineFound = false;
int sensorCount = 0;

// =====================================
// BUTTON DEBOUNCE
// =====================================
struct ButtonState {
  byte pin;
  bool lastRaw;
  bool stableState;
  unsigned long lastChange;
};

ButtonState calButton = { CAL_BUTTON, HIGH, HIGH, 0 };
ButtonState startButton = { START_BUTTON, HIGH, HIGH, 0 };

bool buttonPressed(ButtonState &button) {
  bool raw = digitalRead(button.pin);
  unsigned long now = millis();
  if (raw != button.lastRaw) {
    button.lastRaw = raw;
    button.lastChange = now;
  }
  if (now - button.lastChange >= 25) {
    if (raw != button.stableState) {
      button.stableState = raw;
      if (button.stableState == LOW) {
        return true;
      }
    }
  }
  return false;
}

// =====================================
// TIMER2 SOFTWARE PWM (~490 Hz)
// =====================================
ISR(TIMER2_COMPA_vect) {
  pwmPhase += 2;
  // PWMA = D2 = PD2
  if (pwmPhase < pwmA) {
    PORTD |= _BV(PD2);
  } else {
    PORTD &= ~_BV(PD2);
  }
  // PWMB = D8 = PB0
  if (pwmPhase < pwmB) {
    PORTB |= _BV(PB0);
  } else {
    PORTB &= ~_BV(PB0);
  }
}

void setupSoftwarePWM() {
  pinMode(PWMA, OUTPUT);
  pinMode(PWMB, OUTPUT);
  digitalWrite(PWMA, LOW);
  digitalWrite(PWMB, LOW);
  cli();
  TCCR2A = _BV(WGM21); // CTC mode
  OCR2A = 31;          // ~62.5 kHz ISR -> ~488 Hz PWM
  TCCR2B = _BV(CS21);  // Prescaler 8
  TIMSK2 = _BV(OCIE2A);
  sei();
}

// =====================================
// MOTOR A (WITH TB6612FNG ACTIVE SHORT-BRAKE)
// =====================================
void setMotorA(int speed) {
  speed = constrain(speed, -255, 255);
  if (INVERT_MOTOR_A) {
    speed = -speed;
  }
  if (speed > 0) {
    digitalWrite(AIN1, HIGH);
    digitalWrite(AIN2, LOW);
  } else if (speed < 0) {
    digitalWrite(AIN1, LOW);
    digitalWrite(AIN2, HIGH);
  } else {
    digitalWrite(AIN1, HIGH);
    digitalWrite(AIN2, HIGH);
  }
  noInterrupts();
  pwmA = abs(speed);
  interrupts();
}

// =====================================
// MOTOR B (WITH TB6612FNG ACTIVE SHORT-BRAKE)
// =====================================
void setMotorB(int speed) {
  speed = constrain(speed, -255, 255);
  if (INVERT_MOTOR_B) {
    speed = -speed;
  }
  if (speed > 0) {
    digitalWrite(BIN1, HIGH);
    digitalWrite(BIN2, LOW);
  } else if (speed < 0) {
    digitalWrite(BIN1, LOW);
    digitalWrite(BIN2, HIGH);
  } else {
    digitalWrite(BIN1, HIGH);
    digitalWrite(BIN2, HIGH);
  }
  noInterrupts();
  pwmB = abs(speed);
  interrupts();
}

// =====================================
// DIRECT MOTOR CONTROL
// =====================================
void driveMotors(int leftSpeed, int rightSpeed) {
  leftSpeed = constrain(leftSpeed, MIN_REVERSE_SPEED, MAX_SPEED);
  rightSpeed = constrain(rightSpeed, MIN_REVERSE_SPEED, MAX_SPEED);
  setMotorA(rightSpeed);
  setMotorB(leftSpeed);
}

void stopMotors() {
  setMotorA(0);
  setMotorB(0);
}

// =====================================
// FAST SENSOR READING
// =====================================
void readSensors() {
  lineFound = false;
  for (byte i = 0; i < 8; i++) {
    sensorValues[i] = analogRead(sensorPins[i]);
    int range = sensorMaximum[i] - sensorMinimum[i];
    if (range > 20) {
      if (IS_BLACK_LINE) {
        analogValues[i] = map(sensorValues[i], sensorMinimum[i], sensorMaximum[i], 0, 1000);
      } else {
        analogValues[i] = map(sensorValues[i], sensorMinimum[i], sensorMaximum[i], 1000, 0);
      }
    } else {
      analogValues[i] = 0;
    }
    analogValues[i] = constrain(analogValues[i], 0, 1000);
    binaryValues[i] = analogValues[i] > 500;
    lockedBinaryValues[i] = 0;
    if (binaryValues[i]) {
      lineFound = true;
    }
  }
}

// =====================================
// LINE LOCK — CLUSTER SELECTION
// =====================================
bool selectLockedLine(float &selectedPosition, int &selectedCount) {
  float bestScore = 100000.0;
  float bestPosition = 0;
  int bestCount = 0;
  int bestStart = -1;
  int bestEnd = -1;
  byte i = 0;

  while (i < 8) {
    if (!binaryValues[i]) {
      i++;
      continue;
    }
    byte start = i;
    float weightedTotal = 0;
    float strengthTotal = 0;
    int count = 0;

    while (i < 8 && binaryValues[i]) {
      float strength = analogValues[i];
      weightedTotal += weights[i] * strength;
      strengthTotal += strength;
      count++;
      i++;
    }
    if (strengthTotal <= 0) {
      continue;
    }

    float position = weightedTotal / strengthTotal; // Range: -8.0 to +8.0
    float score;

    if (!lineLockValid) {
      score = fabsf(position) * 100.0;
    } else {
      score = fabsf(position - lockedLinePosition) * 100.0;
      if (turnLockDirection < 0 && position > lockedLinePosition) {
        score += 250.0;
      }
      if (turnLockDirection > 0 && position < lockedLinePosition) {
        score += 250.0;
      }
    }

    if (score < bestScore) {
      bestScore = score;
      bestPosition = position;
      bestCount = count;
      bestStart = start;
      bestEnd = i - 1;
    }
  }

  if (bestStart < 0) {
    return false;
  }

  if (lineLockValid && fabsf(bestPosition - lockedLinePosition) > LINE_LOCK_MAX_JUMP) {
    turnLockDirection = (bestPosition > lockedLinePosition) ? 1 : -1;
  }

  for (int j = bestStart; j <= bestEnd; j++) {
    lockedBinaryValues[j] = 1;
  }

  selectedPosition = bestPosition;
  selectedCount = bestCount;

  if (!lineLockValid) {
    lockedLinePosition = bestPosition;
    lineLockValid = true;
  } else {
    lockedLinePosition =
      LINE_LOCK_FILTER * bestPosition +
      (1.0 - LINE_LOCK_FILTER) * lockedLinePosition;
  }

  if (fabsf(bestPosition) < TURN_LOCK_THRESHOLD) {
    turnLockDirection = 0;
  }

  return true;
}

// =====================================
// LED FUNCTIONS
// =====================================
void ledsOff() {
  digitalWrite(LED1, LOW);
  digitalWrite(LED2, LOW);
}
void ledsCalibration() {
  digitalWrite(LED1, HIGH);
  digitalWrite(LED2, HIGH);
}
void ledsReady() {
  digitalWrite(LED1, HIGH);
  digitalWrite(LED2, LOW);
}
void ledsRunning() {
  digitalWrite(LED1, HIGH);
  digitalWrite(LED2, HIGH);
}

// =====================================
// RESET STATE
// =====================================
void resetLineLock() {
  lockedLinePosition = 0;
  lineLockValid = false;
  turnLockDirection = 0;
  lastError = 0;
  integral = 0;
  error = 0;
  correction = 0;
  currentCruiseSpeed = START_SPEED;
  wasLost = false;
  lineLostTime = 0;
}

// =====================================
// CALIBRATION
// =====================================
void calibrateSensors() {
  if (calibrated || running) {
    return;
  }
  Serial.println("Calibration started");
  ledsCalibration();

  for (byte i = 0; i < 8; i++) {
    sensorMinimum[i] = 1023;
    sensorMaximum[i] = 0;
  }

  driveMotors(CALIBRATION_SPEED, -CALIBRATION_SPEED);
  unsigned long startTime = millis();
  while (millis() - startTime < 2500UL) {
    for (byte i = 0; i < 8; i++) {
      int val = analogRead(sensorPins[i]);
      if (val < sensorMinimum[i]) sensorMinimum[i] = val;
      if (val > sensorMaximum[i]) sensorMaximum[i] = val;
    }
  }

  stopMotors();
  resetLineLock();
  calibrated = true;
  ledsReady();
  Serial.println("Calibration complete - Ready to start");
}

// =====================================
// LINE LOST RECOVERY + GAP BRIDGE
// =====================================
void turnLeft() {
  driveMotors(-RECOVER_REV_SPEED, RECOVER_FWD_SPEED);
}
void turnRight() {
  driveMotors(RECOVER_FWD_SPEED, -RECOVER_REV_SPEED);
}
void uTurn() {
  driveMotors(-UTURN_SPEED, UTURN_SPEED);
}

void recoverLine() {
  if (!wasLost) {
    wasLost = true;
    lineLostTime = millis();
  }

  // Straight-gap grace window: if line was near center, hold straight briefly across broken tape
  if (lineLockValid &&
      fabsf(lockedLinePosition) < 1.5 &&
      turnLockDirection == 0 &&
      (millis() - lineLostTime) < GAP_BRIDGE_MS) {
    driveMotors(currentCruiseSpeed, currentCruiseSpeed);
    return;
  }

  // Drop cruise speed so the robot doesn't rocket out of sharp turns on re-acquisition
  currentCruiseSpeed = CORNER_MIN_SPEED;

  if (lineLockValid) {
    if (lockedLinePosition > 0.5) {
      turnRight();
    } else if (lockedLinePosition < -0.5) {
      turnLeft();
    } else if (turnLockDirection > 0) {
      turnRight();
    } else if (turnLockDirection < 0) {
      turnLeft();
    } else if (lastError > 0) {
      turnRight();
    } else if (lastError < 0) {
      turnLeft();
    } else {
      uTurn();
    }
  } else {
    uTurn();
  }
}

// =====================================
// MAIN PID LINE FOLLOWING (ANTI-SKID)
// =====================================
void followLine() {
  readSensors();
  float lockedPos = 0;
  sensorCount = 0;

  if (!lineFound || !selectLockedLine(lockedPos, sensorCount)) {
    recoverLine();
    return;
  }

  wasLost = false;

  // Smooth soft-start ramp (prevents initial tire spin on 2000 RPM motors)
  if (currentCruiseSpeed < STRAIGHT_SPEED) {
    currentCruiseSpeed += 3;
  }

  // Scale error to -8000 .. +8000
  error = lockedPos * 1000.0;

  float P = error;
  integral = constrain(integral + error, -10000.0, 10000.0);
  float D = error - lastError;

  correction = (int)((KP * P) + (KI * integral) + (KD * D));
  lastError = error;

  // Dynamic corner braking: slow down proportionally as line error grows to prevent skidding
  float turnRatio = constrain(fabsf(lockedPos) / 8.0, 0.0, 1.0);
  int dynamicBaseSpeed = currentCruiseSpeed - (int)(turnRatio * (currentCruiseSpeed - CORNER_MIN_SPEED));

  // Extra corner grip if a sharp jump was locked
  if (turnLockDirection != 0 && dynamicBaseSpeed > CORNER_MIN_SPEED) {
    dynamicBaseSpeed = CORNER_MIN_SPEED;
  }

  int leftSpeed = dynamicBaseSpeed + correction;
  int rightSpeed = dynamicBaseSpeed - correction;

  driveMotors(leftSpeed, rightSpeed);
}

// =====================================
// SETUP
// =====================================
void setup() {
  // 1 MHz Fast ADC — reads all 8 sensors ~5x faster
  sbi(ADCSRA, ADPS2);
  cbi(ADCSRA, ADPS1);
  cbi(ADCSRA, ADPS0);

  Serial.begin(115200);
  pinMode(AIN1, OUTPUT);
  pinMode(AIN2, OUTPUT);
  pinMode(BIN1, OUTPUT);
  pinMode(BIN2, OUTPUT);
  pinMode(STBY, OUTPUT);
  pinMode(CAL_BUTTON, INPUT_PULLUP);
  pinMode(START_BUTTON, INPUT_PULLUP);
  pinMode(LED1, OUTPUT);
  pinMode(LED2, OUTPUT);

  digitalWrite(STBY, LOW);
  ledsOff();
  setupSoftwarePWM();
  stopMotors();

  Serial.println("ULTIMATE 2000 RPM LINE FOLLOWER V2 READY");
}

// =====================================
// MAIN LOOP
// =====================================
void loop() {
  if (buttonPressed(calButton)) {
    if (!calibrated && !running) {
      digitalWrite(STBY, HIGH);
      calibrateSensors();
      stopMotors();
      digitalWrite(STBY, LOW);
    }
  }

  if (buttonPressed(startButton)) {
    if (!calibrated) {
      Serial.println("Calibrate first!");
    } else {
      running = !running;
      if (running) {
        resetLineLock();
        digitalWrite(STBY, HIGH);
        ledsRunning();
        Serial.println("Robot started");
      } else {
        stopMotors();
        digitalWrite(STBY, LOW);
        ledsOff();
        Serial.println("Robot stopped");
      }
    }
  }

  if (running && calibrated) {
    followLine();
  } else {
    stopMotors();
  }
}
