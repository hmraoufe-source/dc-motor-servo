#include <Arduino.h>

// --- Pin definitions ---
const int IN3 = 26;
const int IN4 = 27;
const int ENB = 25;
const int ENC_A = 32;
const int ENC_B = 13;
const uint32_t TS_US = 20000;   // 20 ms

// --- Quadrature encoder ---
volatile int32_t encCount = 0;
volatile uint8_t prevState = 0;
const int8_t TABLE[16] = {0,-1,1,0, 1,0,0,-1, -1,0,0,1, 0,1,-1,0};
uint32_t nextT = 0;

void IRAM_ATTR encoderISR() {
  uint8_t s = (digitalRead(ENC_A) << 1) | digitalRead(ENC_B);
  encCount += TABLE[(prevState << 2) | s];
  prevState = s;
}

// --- Motor drive and sampling ---
void motor(int pwm) {
  digitalWrite(IN3, pwm > 0 ? HIGH : LOW);
  digitalWrite(IN4, LOW);
  ledcWrite(ENB, pwm);
}

void sample(int u, int phase, int level) {
  while ((int32_t)(micros() - nextT) < 0) {}
  uint32_t t = micros();
  int32_t c = encCount;
  motor(u);
  Serial.printf("%lu,%d,%ld,%d,%d\n",
                (unsigned long)t, u, (long)c, phase, level);
  nextT += TS_US;
}

// --- Identification experiment ---
void experiment() {
  Serial.println("BEGIN");
  motor(200);
  delay(1000);
  nextT = micros();

  // 1) Static curve: PWM steps
  int level = 0;
  for (int u = 70; u <= 250; u += 15) {
    level++;
    for (int k = 0; k < 100; k++) sample(u, 1, level);
  }

  // 2) PRBS: 6-bit LFSR around 5 operating points
  const int center[5] = {90, 125, 160, 195, 230};
  for (int i = 0; i < 5; i++) {
    for (int k = 0; k < 100; k++) sample(center[i], 2, i + 1);
    uint8_t reg = 0x3F;
    for (int k = 0; k < 630; k++) {
      int u = (reg & 1) ? center[i] + 20 : center[i] - 20;
      sample(u, (k < 315) ? 3 : 4, i + 1);
      if ((k + 1) % 5 == 0) {
        uint8_t fb = (reg ^ (reg >> 1)) & 1;
        reg = (reg >> 1) | (fb << 5);
      }
    }
  }

  motor(0);
  Serial.println("DONE");
}

// --- Setup and main loop ---
void setup() {
  Serial.begin(115200);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
  pinMode(ENC_A, INPUT_PULLUP);
  pinMode(ENC_B, INPUT_PULLUP);
  ledcAttach(ENB, 20000, 8);
  motor(0);
  prevState = (digitalRead(ENC_A) << 1) | digitalRead(ENC_B);
  attachInterrupt(digitalPinToInterrupt(ENC_A), encoderISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_B), encoderISR, CHANGE);
}

void loop() {
  if (Serial.available()) {
    String cmd = Serial.readStringUntil('\n');
    cmd.trim();
    if (cmd == "START") experiment();
  }
}
