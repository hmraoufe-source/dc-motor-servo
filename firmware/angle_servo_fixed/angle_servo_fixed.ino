#include <Arduino.h>
#include <math.h>

// --- Motor driver and encoder pins ---
const int IN3 = 26;
const int IN4 = 27;
const int ENB = 25;
const int ENC_A = 32;
const int ENC_B = 13;

// --- Timing and angle settings ---
const uint32_t TS_US = 20000;      // 20 ms (50 Hz)
const float Ts = 0.02f;
const float COUNTS_PER_REV = 193.7f;   // counts per output shaft revolution

// --- Static curve f(u) coefficients ---
const float C1 = 419.9f;
const float C2 = 2856.4f;
const float C3 = 4965.8f;
const float C4 = -4472.1f;

// --- Discrete lead compensator (Tustin), coefficients set in updateLeadCoeffs ---
float Kc = 4.5f;
float b0 = 0.0f;
float b1 = 0.0f;
float a1 = 0.0f;

// --- Safety and stop limits ---
const float V_MAX = 4000.0f;       // maximum commanded speed (counts/s)
const int PWM_MAX = 180;           // PWM safety limit
const float STOP_ERR_DEG = 2.0f;   // stop tolerance (deg)
int pwmMinPos = 50;                // default value, measure with the CAL command
int pwmMinNeg = 50;                // default value, measure with the CAL command
const int BOOST_MAX = 60;          // maximum extra PWM to overcome friction
const float STALL_VEL_DEG = 5.0f;  // below this speed the motor is considered stalled (deg/s)
int boost = 0;

volatile int32_t encCount = 0;
volatile uint8_t prevState = 0;
const int8_t TABLE[16] = {0, -1, 1, 0,  1, 0, 0, -1,  -1, 0, 0, 1,  0, 1, -1, 0};

float targetDeg = 0.0f;
float posRefCounts = 0.0f;
float errPrevCounts = 0.0f;
float vCmdPrev = 0.0f;
float velFiltDeg = 0.0f;
int32_t lastPosCounts = 0;
bool holding = false;

uint32_t nextT = 0;
uint32_t startUs = 0;

void IRAM_ATTR encoderISR() {
  uint8_t s = (digitalRead(ENC_A) << 1) | digitalRead(ENC_B);
  encCount += TABLE[(prevState << 2) | s];
  prevState = s;
}

void updateLeadCoeffs(float newKc) {
  Kc = newKc;
  const float zc = 4.5f;
  const float pc = 16.0f;
  const float twoOverTs = 2.0f / Ts;
  const float den0 = twoOverTs + pc;

  b0 = Kc * (twoOverTs + zc) / den0;
  b1 = Kc * (zc - twoOverTs) / den0;
  a1 = (pc - twoOverTs) / den0;   // y[k] = b0*x[k] + b1*x[k-1] - a1*y[k-1]
}

void setMotorSigned(int pwmSigned) {
  pwmSigned = constrain(pwmSigned, -PWM_MAX, PWM_MAX);

  if (pwmSigned > 0) {
    digitalWrite(IN3, HIGH);
    digitalWrite(IN4, LOW);
  } else if (pwmSigned < 0) {
    digitalWrite(IN3, LOW);
    digitalWrite(IN4, HIGH);
  } else {
    digitalWrite(IN3, LOW);
    digitalWrite(IN4, LOW);
  }
  ledcWrite(ENB, abs(pwmSigned));
}

float evalStaticF(float u) {
  float x = u / 255.0f;
  return C1 + C2 * x + C3 * x * x + C4 * x * x * x;
}

float evalStaticFPrime(float u) {
  float x = u / 255.0f;
  return (C2 + 2.0f * C3 * x + 3.0f * C4 * x * x) / 255.0f;
}

float invertStaticF(float vTarget) {
  if (vTarget <= C1) return 0.0f;   // below the model range: handled by the minimum PWM
  float u = 140.0f;
  for (int iter = 0; iter < 6; iter++) {
    float err = evalStaticF(u) - vTarget;
    float df = evalStaticFPrime(u);
    if (fabsf(df) < 1e-3f) break;
    u -= err / df;
    u = constrain(u, 0.0f, 255.0f);
  }
  return u;
}

void setTargetAngle(float deg) {
  targetDeg = deg;
  posRefCounts = targetDeg * (COUNTS_PER_REV / 360.0f);
  holding = false;
  boost = 0;
}

void zeroSystem() {
  setMotorSigned(0);
  noInterrupts();
  encCount = 0;
  interrupts();
  lastPosCounts = 0;
  targetDeg = 0.0f;
  posRefCounts = 0.0f;
  errPrevCounts = 0.0f;
  vCmdPrev = 0.0f;
  velFiltDeg = 0.0f;
  holding = false;
  boost = 0;
}

// Ramp the PWM until the motor moves. dir = +1 or -1
int measurePwmMin(int dir, int fallback) {
  setMotorSigned(0);
  delay(500);
  for (int p = 0; p <= PWM_MAX; p += 2) {
    int32_t start = encCount;
    setMotorSigned(dir * p);
    delay(300);
    if (abs(encCount - start) > 5) {
      setMotorSigned(0);
      return p;
    }
  }
  setMotorSigned(0);
  return fallback;   // no motion: check power supply and wiring
}

void calibratePwmMin() {
  pwmMinPos = measurePwmMin(+1, pwmMinPos);
  pwmMinNeg = measurePwmMin(-1, pwmMinNeg);
  Serial.printf("PWM_MIN +%d / -%d\n", pwmMinPos, pwmMinNeg);
  delay(500);
  zeroSystem();
  nextT = micros() + TS_US;
}

void handleSerialCommand(String s) {
  s.trim();
  if (s.length() == 0) return;

  if (s.equalsIgnoreCase("ZERO")) {
    zeroSystem();
  } else if (s.equalsIgnoreCase("CAL")) {
    calibratePwmMin();
  } else if (s.startsWith("A:")) {
    setTargetAngle(s.substring(2).toFloat());
  } else if (s.startsWith("KC:")) {
    float newKc = s.substring(3).toFloat();
    if (newKc > 0.1f && newKc < 30.0f) updateLeadCoeffs(newKc);
  } else {
    setTargetAngle(s.toFloat());   // plain angle, e.g. 90 or -45
  }
}

void setup() {
  Serial.begin(115200);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
  pinMode(ENC_A, INPUT_PULLUP);
  pinMode(ENC_B, INPUT_PULLUP);

  ledcAttach(ENB, 20000, 8);
  updateLeadCoeffs(Kc);
  zeroSystem();

  prevState = (digitalRead(ENC_A) << 1) | digitalRead(ENC_B);
  attachInterrupt(digitalPinToInterrupt(ENC_A), encoderISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_B), encoderISR, CHANGE);

  startUs = micros();
  nextT = startUs + TS_US;
}

void loop() {
  while (Serial.available()) {
    String s = Serial.readStringUntil('\n');
    handleSerialCommand(s);
  }

  if ((int32_t)(micros() - nextT) >= 0) {
    nextT += TS_US;

    noInterrupts();
    int32_t posCounts = encCount;
    interrupts();

    float degPerCount = 360.0f / COUNTS_PER_REV;
    float currentDeg = (float)posCounts * degPerCount;

    float rawVelDeg = ((float)(posCounts - lastPosCounts) / Ts) * degPerCount;
    lastPosCounts = posCounts;
    velFiltDeg = 0.7f * velFiltDeg + 0.3f * rawVelDeg;

    float errCounts = posRefCounts - (float)posCounts;
    float errDeg = targetDeg - currentDeg;

    // Lead compensator with output limit
    float vCmd = b0 * errCounts + b1 * errPrevCounts - a1 * vCmdPrev;
    vCmd = constrain(vCmd, -V_MAX, V_MAX);
    errPrevCounts = errCounts;
    vCmdPrev = vCmd;

    // Stop zone with hysteresis
    float absErr = fabsf(errDeg);
    if (absErr <= STOP_ERR_DEG) holding = true;
    else if (absErr > 1.5f * STOP_ERR_DEG) holding = false;

    int pwmOut = 0;

    if (holding) {
      vCmdPrev = 0.0f;
      boost = 0;
    } else {
      // Keep the minimum PWM until the target is reached, even if vCmd changes sign
      int p = 0;
      if (vCmd * errCounts > 0.0f) p = (int)lroundf(invertStaticF(fabsf(vCmd)));
      int pMin = (errCounts > 0.0f) ? pwmMinPos : pwmMinNeg;
      // Stalled before the target: raise the boost gradually, reduce it once moving
      if (fabsf(velFiltDeg) < STALL_VEL_DEG) {
        if (boost < BOOST_MAX) boost += (absErr < 5.0f) ? 1 : 2;
      } else {
        boost = max(boost - 4, 0);
      }
      pMin += boost;
      if (p < pMin) p = pMin;
      if (p > PWM_MAX) p = PWM_MAX;
      pwmOut = (errCounts > 0.0f) ? p : -p;
    }

    setMotorSigned(pwmOut);

    float tSec = (micros() - startUs) * 1e-6f;
    Serial.printf("%.3f,%.2f,%.2f,%.1f,%d\n", tSec, targetDeg, currentDeg, velFiltDeg, pwmOut);
  }
}
