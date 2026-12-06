#include <Servo.h>

// ---------------- Servo setup ----------------
Servo horizontal;
Servo vertical;

const int horizontalPin = 5;   // D5 -> SERVO_H
const int verticalPin   = 6;   // D6 -> SERVO_V

const int servohHome = 175;
const int servovHome = 0;

int servov = servovHome;

const int servohLimitHigh = 175;
const int servohLimitLow  = 5;

const int servovLimitHigh = 60;
const int servovLimitLow  = 0;

// Horizontal servo is moved in microseconds (finer than whole degrees)
// so it moves smoothly instead of in jerky 1-degree jumps.
#define ANGLE_TO_US(a) (544L + ((long)(a) * (2400L - 544L)) / 180L)
const int usHome      = ANGLE_TO_US(servohHome);
const int usLimitLow  = ANGLE_TO_US(servohLimitLow);
const int usLimitHigh = ANGLE_TO_US(servohLimitHigh);
int servohUs = usHome;

// If a servo moves AWAY from the light, flip its flag.
const bool invertHorizontal = false;
const bool invertVertical   = true;

// ---------------- LDR pins (physical positions) ----------------
const int ldrBottomLeft  = A1;
const int ldrBottomRight = A2;
const int ldrTopLeft     = A3;
const int ldrTopRight    = A4;
const int ldrCenter      = A5;   // light / no-light sensing

// ---------------- Limit switches (HIGH = pressed, external pulldowns) ----------------
const int limitOpen   = 9;    // D9  "C.CLOCKWISE": motor fully OPEN
const int limitClosed = 10;   // D10 "CLOCKWISE":   motor fully CLOSED

// ---------------- L293D motor control ----------------
const int motorA = 7;   // D7 -> L293D IN2
const int motorB = 8;   // D8 -> L293D IN1

// If the motor runs the wrong way (away from the switch it should hit),
// set this to true instead of re-wiring.
const bool reverseMotor = false;

// ---------------- Settings ----------------
const int  lightOffThreshold = 30;      // below this = no light
const int  lightOnThreshold  = 40;      // above this = light detected
const unsigned long darkConfirmMs = 1000UL;   // no light must last this long before closing

// Anti-shake settings: raise tolerance / trackingDelay if the servos still jitter.
const int  tolerance     = 80;          // VERTICAL dead zone: ignore small light differences
const int  trackingDelay = 25;          // ms between tracking steps (bigger = smoother)

// Horizontal servo has its own, stronger anti-shake settings.
const int  toleranceH    = 130;         // HORIZONTAL dead zone (raise if left/right still shakes)
const unsigned long horizontalDelay = 25;  // ms between horizontal steps
const int  hStepUs = 12;                // size of each horizontal step in microseconds (~1.2 degree; 12 = about 48 deg/s)
const int  toleranceHStop = 40;         // once moving, keep going until the difference is below this
// Stops the horizontal servo buzzing while holding still (it holds by gear friction only).
// Set to false if the panel sags or the wind moves it.
const bool detachHorizontalWhenIdle = false;
const unsigned long idleDetachMs = 1000UL;
const unsigned long servoHomeStepMs = 15;

const unsigned long motorTimeoutMs = 60000UL; // max continuous motor run per direction

// ---------------- State ----------------
bool hasLight = false;
bool darkTimerRunning = false;
unsigned long darkSince = 0;

enum MotorDir { MOTOR_STOP, MOTOR_OPEN, MOTOR_CLOSE };
MotorDir motorDir = MOTOR_STOP;
unsigned long motorStartMs = 0;
int dbgHDiff = 0;   // for Serial debug only

// ---------------- Helpers ----------------
// Average many samples to remove LDR noise (main cause of servo shaking).
int readAvg(int pin) {
  const int samples = 16;
  long sum = 0;
  for (int i = 0; i < samples; i++) {
    sum += analogRead(pin);
  }
  return sum / samples;
}

void motorOff() {
  digitalWrite(motorA, LOW);
  digitalWrite(motorB, LOW);
}

void motorForward() {   // OPEN direction
  digitalWrite(motorA, reverseMotor ? LOW  : HIGH);
  digitalWrite(motorB, reverseMotor ? HIGH : LOW);
}

void motorBackward() {  // CLOSE direction
  digitalWrite(motorA, reverseMotor ? HIGH : LOW);
  digitalWrite(motorB, reverseMotor ? LOW  : HIGH);
}

// Runs the motor toward the requested end until its limit switch is
// pressed (or the timeout expires). Non-blocking: call every loop.
void driveMotor(MotorDir desired) {
  if (desired != motorDir) {
    motorDir = desired;
    motorStartMs = millis();
  }

  bool atLimit =
    (desired == MOTOR_OPEN   && digitalRead(limitOpen)   == HIGH) ||
    (desired == MOTOR_CLOSE  && digitalRead(limitClosed) == HIGH);

  bool timedOut = (desired != MOTOR_STOP) &&
                  (millis() - motorStartMs >= motorTimeoutMs);

  if (atLimit || timedOut || desired == MOTOR_STOP) {
    motorOff();
  } else if (desired == MOTOR_OPEN) {
    motorForward();
  } else {
    motorBackward();
  }
}

// ---------------- Horizontal servo helpers ----------------
unsigned long lastHorizontalActivity = 0;

void moveHorizontal(int us) {
  if (!horizontal.attached()) {
    horizontal.writeMicroseconds(us); // set target first so it doesn't jump
    horizontal.attach(horizontalPin);
  }
  horizontal.writeMicroseconds(us);
  lastHorizontalActivity = millis();
}

void horizontalIdleCheck() {
  if (detachHorizontalWhenIdle && horizontal.attached() &&
      millis() - lastHorizontalActivity >= idleDetachMs) {
    horizontal.detach();
  }
}

// ---------------- Light detection with small hysteresis ----------------
void updateLight(int centerLight) {
  if (hasLight) {
    if (centerLight < lightOffThreshold) {
      if (!darkTimerRunning) {
        darkTimerRunning = true;
        darkSince = millis();
      } else if (millis() - darkSince >= darkConfirmMs) {
        hasLight = false;
        darkTimerRunning = false;
      }
    } else {
      darkTimerRunning = false;
    }
  } else if (centerLight > lightOnThreshold) {
    hasLight = true;
    darkTimerRunning = false;
  }
}

// ---------------- Servo tracking (non-blocking) ----------------
void trackLight() {
  static unsigned long lastStep = 0;
  if (millis() - lastStep < (unsigned long)trackingDelay) return;
  lastStep = millis();

  int tl = readAvg(ldrTopLeft);
  int tr = readAvg(ldrTopRight);
  int bl = readAvg(ldrBottomLeft);
  int br = readAvg(ldrBottomRight);

  int verticalDifference   = ((tl + tr) / 2) - ((bl + br) / 2);
  int horizontalDifference = ((tl + bl) / 2) - ((tr + br) / 2);

  if (invertVertical)   verticalDifference   = -verticalDifference;
  if (invertHorizontal) horizontalDifference = -horizontalDifference;
  dbgHDiff = horizontalDifference;

  if (verticalDifference > tolerance) {
    servov = min(servov + 1, servovLimitHigh);
    vertical.write(servov);
  } else if (verticalDifference < -tolerance) {
    servov = max(servov - 1, servovLimitLow);
    vertical.write(servov);
  }

  // Horizontal: start moving only on a big difference (toleranceH),
  // then keep moving until nearly balanced (toleranceHStop). No back-and-forth hunting.
  static int hDir = 0;   // -1 = servoh--, +1 = servoh++, 0 = stopped
  if (hDir == 0) {
    if (horizontalDifference > toleranceH)       hDir = -1;
    else if (horizontalDifference < -toleranceH) hDir = 1;
  } else {
    if ((hDir == -1 && horizontalDifference < toleranceHStop) ||
        (hDir ==  1 && horizontalDifference > -toleranceHStop)) {
      hDir = 0;
    }
  }

  static unsigned long lastHorizontalStep = 0;
  if (hDir != 0 && millis() - lastHorizontalStep >= horizontalDelay) {
    lastHorizontalStep = millis();
    servohUs = constrain(servohUs + hDir * hStepUs, usLimitLow, usLimitHigh);
    moveHorizontal(servohUs);
    if (servohUs == usLimitLow || servohUs == usLimitHigh) hDir = 0;
  }
}

// Gradually returns servos to home while the motor closes at the same time.
void servosToHome() {
  static unsigned long lastStep = 0;
  if (millis() - lastStep < servoHomeStepMs) return;
  lastStep = millis();

  if (servohUs < usHome) {
    servohUs = min(servohUs + hStepUs, usHome);
    moveHorizontal(servohUs);
  }
  if (servov > servovHome) {
    servov--;
    vertical.write(servov);
  }
}

// ---------------- Arduino ----------------
void setup() {
  Serial.begin(9600);

  // Set target positions first so the servos don't jump on attach
  horizontal.writeMicroseconds(servohUs);
  vertical.write(servov);
  horizontal.attach(horizontalPin);
  vertical.attach(verticalPin);

  pinMode(motorA, OUTPUT);
  pinMode(motorB, OUTPUT);
  pinMode(limitOpen, INPUT);
  pinMode(limitClosed, INPUT);

  motorOff();
  delay(2500);

  hasLight = readAvg(ldrCenter) > lightOnThreshold;
}

void loop() {
  int centerLight = readAvg(ldrCenter);
  updateLight(centerLight);

  if (hasLight) {
    driveMotor(MOTOR_OPEN);    // light detected -> open
    trackLight();
  } else {
    driveMotor(MOTOR_CLOSE);   // no light -> close
    servosToHome();
  }

  horizontalIdleCheck();

  // Debug output (Serial Monitor, 9600 baud), twice per second
  static unsigned long lastPrint = 0;
  if (millis() - lastPrint >= 500) {
    lastPrint = millis();
    Serial.print("center=");        Serial.print(centerLight);
    Serial.print(" light=");        Serial.print(hasLight);
    Serial.print(" servoh=");       Serial.print(map(servohUs, 544, 2400, 0, 180));
    Serial.print(" hDiff=");        Serial.print(dbgHDiff);
    Serial.print(" D9(open)=");     Serial.print(digitalRead(limitOpen));
    Serial.print(" D10(closed)=");  Serial.println(digitalRead(limitClosed));
  }
}