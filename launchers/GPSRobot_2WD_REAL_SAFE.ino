/*
 GPSRobot 2WD REAL — initial bench-test firmware derived from doan33(1).ino.
 SAFETY MODIFICATIONS:
   - Both motors start at targetSpeed=0.
   - Motion commands expire after 400 ms, regardless of USB connection state.
   - W=<left>,<right> atomically updates both targets (m/s).
   - Speed commands limited to +/- 0.12 m/s.
   - STOP zeros PWM and motor direction signals immediately.
 UNVERIFIED: real H-bridge model/voltage, motor1 side, encoder count scale,
 signs of motor and encoder, low-speed PI/traction, Arduino ESP32 version.
 TEST ONLY WITH DRIVE WHEELS OFF THE GROUND AND HARDWARE E-STOP AVAILABLE.
 ESP32 OUTPUT PINS 2, 5 and 15 are boot-strapping pins; review actual wiring.
*/
#include <Arduino.h>
#include <ctype.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>
const int ENA = 5;
const int IN1 = 2;
const int IN2 = 4;
const int ENB = 15;
const int IN3 = 23;
const int IN4 = 22;
// Encoder
const int ENC1_A = 32;
const int ENC1_B = 14;
const int ENC2_A = 13;
const int ENC2_B = 26;
const float ENCODER_COUNTS_PER_REV = 998.4f;
volatile int32_t encoder1Count = 0;
volatile int32_t encoder2Count = 0;
// PID Motor 1
float targetSpeed1 = 0.0f;
float actualSpeed1 = 0.0f;
float targetRPM1 = 0.0f;
float actualRPM1 = 0.0f;
float error1 = 0.0f;
float Kp1 = 0.09026f;
float Ki1 = 0.25189f;
float Kd1 = 0.0f;
float pwmMotor1 = 0.0f;
// PID Motor 2
float targetSpeed2 = 0.0f;
float actualSpeed2 = 0.0f;
float targetRPM2 = 0.0f;
float actualRPM2 = 0.0f;
float error2 = 0.0f;
float Kp2 = 0.10866f;
float Ki2 = 0.61918f;
float Kd2 = 0.0f;
float pwmMotor2 = 0.0f;
portMUX_TYPE encoderMux = portMUX_INITIALIZER_UNLOCKED;

// REAL safety: received motion commands must be refreshed continuously.
// Serial watchdog is not a substitute for a hardware emergency stop.
constexpr uint32_t COMMAND_TIMEOUT_MS = 400;
uint32_t lastCommandMs = 0;
bool commandArmed = false;

void stopMotorsImmediate() {
  targetSpeed1 = 0.0f;
  targetSpeed2 = 0.0f;
  analogWrite(ENA, 0);
  analogWrite(ENB, 0);
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
}


void ARDUINO_ISR_ATTR encoder1ISR_A() {
  portENTER_CRITICAL_ISR(&encoderMux);
  const int a = digitalRead(ENC1_A);
  const int b = digitalRead(ENC1_B);
  if (a == LOW) {
    if (b == HIGH) encoder1Count++;
    else encoder1Count--;
  } else {
    if (b == LOW) encoder1Count++;
    else encoder1Count--;
  }
  portEXIT_CRITICAL_ISR(&encoderMux);
}
void ARDUINO_ISR_ATTR encoder1ISR_B() {
  portENTER_CRITICAL_ISR(&encoderMux);
  const int a = digitalRead(ENC1_A);
  const int b = digitalRead(ENC1_B);
  if (b == LOW) {
    if (a == LOW) encoder1Count++;
    else encoder1Count--;
  } else {
    if (a == HIGH) encoder1Count++;
    else encoder1Count--;
  }
  portEXIT_CRITICAL_ISR(&encoderMux);
}
void ARDUINO_ISR_ATTR encoder2ISR_A() {
  portENTER_CRITICAL_ISR(&encoderMux);
  const int a = digitalRead(ENC2_A);
  const int b = digitalRead(ENC2_B);
  if (a == LOW) {
    if (b == HIGH) encoder2Count++;
    else encoder2Count--;
  } else {
    if (b == LOW) encoder2Count++;
    else encoder2Count--;
  }
  portEXIT_CRITICAL_ISR(&encoderMux);
}
void ARDUINO_ISR_ATTR encoder2ISR_B() {
  portENTER_CRITICAL_ISR(&encoderMux);
  const int a = digitalRead(ENC2_A);
  const int b = digitalRead(ENC2_B);
  if (b == LOW) {
    if (a == LOW) encoder2Count++;
    else encoder2Count--;
  } else {
    if (a == HIGH) encoder2Count++;
    else encoder2Count--;
  }
  portEXIT_CRITICAL_ISR(&encoderMux);
}
void readEncoderCounts(int32_t &count1, int32_t &count2) {
  portENTER_CRITICAL(&encoderMux);
  count1 = encoder1Count;
  count2 = encoder2Count;
  portEXIT_CRITICAL(&encoderMux);
}
void setup() {
  Serial.begin(115200);
  // Motor pins
  pinMode(ENA, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(ENB, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
  analogWrite(ENA, 0);
  analogWrite(ENB, 0);
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
  // Encoder pins
  pinMode(ENC1_A, INPUT_PULLUP);
  pinMode(ENC1_B, INPUT_PULLUP);
  pinMode(ENC2_A, INPUT_PULLUP);
  pinMode(ENC2_B, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ENC1_A), encoder1ISR_A, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC1_B), encoder1ISR_B, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC2_A), encoder2ISR_A, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC2_B), encoder2ISR_B, CHANGE);
  stopMotorsImmediate();
  Serial.println("GPSROBOT_2WD_REAL_SAFE READY; motors STOPPED");
}
void handleSerialCommands();
void Pidspeed_motor1();
void Pidspeed_motor2();

void loop() {
  handleSerialCommands();
  if (commandArmed && (uint32_t)(millis() - lastCommandMs) > COMMAND_TIMEOUT_MS) {
    commandArmed = false;
    stopMotorsImmediate();
  }
  Pidspeed_motor1();
  Pidspeed_motor2();

  static uint32_t lastPrint = 0;
  if (millis() - lastPrint >= 100) {
    lastPrint = millis();
    Serial.printf(
      "Target1:%.3f\tSpeed1:%.3f\tTarget2:%.3f\tSpeed2:%.3f\n",
      targetSpeed1, actualSpeed1, targetSpeed2, actualSpeed2
    );
  }
}
void Pidspeed_motor1() {
  static uint32_t lastTime = millis();
  static int32_t lastCount = 0;
  static float integral = 0.0f;
  static float previousRPM = 0.0f;
  static int lastDirection = 0;
  uint32_t now = millis();
  uint32_t dtMs = now - lastTime;
  if (dtMs < 15) return;
  float dt = dtMs / 1000.0f;
  lastTime = now;
  // Read encoder
  int32_t count1, count2;
  readEncoderCounts(count1, count2);
  int32_t deltaCount = count1 - lastCount;
  lastCount = count1;
  // Target speed (m/s -> RPM)
  targetRPM1 = targetSpeed1 * 60.0f / (PI * 0.2f);
  // Actual speed (RPM)
  actualRPM1 = (deltaCount * 60.0f) /
               (ENCODER_COUNTS_PER_REV * dt);
  // Actual speed (m/s)
  actualSpeed1 = actualRPM1 * PI * 0.2f / 60.0f;
  int direction = (targetSpeed1 > 0.0f) -
                  (targetSpeed1 < 0.0f);
  // Stop or wait for safe reversal
  if (direction == 0 ||
      direction * actualSpeed1 < -0.05f) {
    integral = 0.0f;
    previousRPM = actualRPM1;
    pwmMotor1 = 0.0f;
    error1 = targetRPM1 - actualRPM1;
    analogWrite(ENA, 0);
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, LOW);
    if (direction == 0) lastDirection = 0;
    return;
  }
  if (direction != lastDirection) {
    integral = 0.0f;
    previousRPM = actualRPM1;
    lastDirection = direction;
  }
  // Speed error (RPM)
  float measured = direction * actualRPM1;
  error1 = fabsf(targetRPM1) - measured;
  float pwmFeedforward = 40.0f +
                       (fabsf(targetRPM1) - 79.3f) / 3.6932f;
pwmFeedforward = constrain(pwmFeedforward, 0.0f, 255.0f);
  // PID calculation
  float P = Kp1 * error1;
  float D = -Kd1 * (actualRPM1 - previousRPM)
            * direction / dt;
  float newIntegral = integral + error1 * dt;
 float output = pwmFeedforward + P + Ki1 * newIntegral + D;
  // Anti-windup
  if (!((output >= 255.0f && error1 > 0.0f) ||
        (output <= 0.0f && error1 < 0.0f))) {
    integral = newIntegral;
  }
  output = pwmFeedforward + P + Ki1 * integral + D;
  pwmMotor1 = constrain(output, 0.0f, 255.0f);
  previousRPM = actualRPM1;
  // Motor control
  digitalWrite(IN1, direction > 0 ? HIGH : LOW);
  digitalWrite(IN2, direction < 0 ? HIGH : LOW);
  analogWrite(ENA, (int)pwmMotor1);
}

void Pidspeed_motor2() {
  static uint32_t lastTime = millis();
  static int32_t lastCount = 0;
  static float integral = 0.0f;
  static float previousRPM = 0.0f;
  static int lastDirection = 0;
  uint32_t now = millis();
  uint32_t dtMs = now - lastTime;
  if (dtMs < 15) return;
  float dt = dtMs / 1000.0f;
  lastTime = now;
  // Read encoder
  int32_t count1, count2;
  readEncoderCounts(count1, count2);
  int32_t deltaCount = count2 - lastCount;
  lastCount = count2;
  // Target speed (m/s -> RPM)
  targetRPM2 = targetSpeed2 * 60.0f / (PI * 0.2f);
  // Actual speed (RPM)
  actualRPM2 = (deltaCount * 60.0f) /
               (ENCODER_COUNTS_PER_REV * dt);
  // Actual speed (m/s)
  actualSpeed2 = actualRPM2 * PI * 0.2f / 60.0f;
  int direction = (targetSpeed2 > 0.0f) -
                  (targetSpeed2 < 0.0f);
  // Stop or wait for safe reversal
  if (direction == 0 ||
      direction * actualSpeed2 < -0.05f) {
    integral = 0.0f;
    previousRPM = actualRPM2;
    pwmMotor2 = 0.0f;
    error2 = targetRPM2 - actualRPM2;
    analogWrite(ENB, 0);
    digitalWrite(IN3, LOW);
    digitalWrite(IN4, LOW);
    if (direction == 0) lastDirection = 0;
    return;
  }
  if (direction != lastDirection) {
    integral = 0.0f;
    previousRPM = actualRPM2;
    lastDirection = direction;
  }
  // Speed error (RPM)
  float measured = direction * actualRPM2;
  error2 = fabsf(targetRPM2) - measured;
  // PID calculation
  float P = Kp2 * error2;
  float D = -Kd2 * (actualRPM2 - previousRPM)
            * direction / dt;
  float newIntegral = integral + error2 * dt;
  float output = P + Ki2 * newIntegral + D;
  // Anti-windup
  if (!((output >= 255.0f && error2 > 0.0f) ||
        (output <= 0.0f && error2 < 0.0f))) {
    integral = newIntegral;
  }
  output = P + Ki2 * integral + D;
  pwmMotor2 = constrain(output, 0.0f, 255.0f);
  previousRPM = actualRPM2;
  // Motor control
  digitalWrite(IN3, direction > 0 ? HIGH : LOW);
  digitalWrite(IN4, direction < 0 ? HIGH : LOW);
  analogWrite(ENB, (int)pwmMotor2);
}
void AutoTuneMotor1() {
  constexpr int PWM_LOW = 40;
  constexpr int PWM_HIGH = 45;
  constexpr uint32_t SAMPLE_MS = 100;
  constexpr uint32_t BASE_MS = 3000;
  constexpr uint32_t STEP_MS = 6000;
  constexpr float MAX_TEST_RPM = 120.0f;
  static int phase = 0;
  static uint32_t phaseStart = 0, lastSample = 0;
  static int32_t lastCount = 0;
  static float baseSum = 0, highSum = 0;
  static int baseN = 0, highN = 0, sampleN = 0;
  static float sampleT[64], sampleRPM[64];
  auto stopMotor = []() {
    analogWrite(ENA, 0);
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, LOW);
  };
  if (Serial.available()) {
    char cmd = Serial.read();
    if (cmd == 's' || cmd == 'S') {
      stopMotor();
      phase = 0;
      Serial.println("Tuning stopped.");
      return;
    }
    if ((cmd == 't' || cmd == 'T') && phase == 0) {
      int32_t other;
      readEncoderCounts(lastCount, other);
      phaseStart = lastSample = millis();
      baseSum = highSum = 0.0f;
      baseN = highN = sampleN = 0;
      digitalWrite(IN1, HIGH);
      digitalWrite(IN2, LOW);
      analogWrite(ENA, PWM_LOW);
      phase = 1;
      Serial.println("PWM,RPM");
    }
  }
  if (phase == 0) return;
  uint32_t now = millis();
  uint32_t elapsedMs = now - lastSample;
  if (elapsedMs < SAMPLE_MS) return;
  int32_t count1, count2;
  readEncoderCounts(count1, count2);
  float rpm = (count1 - lastCount) * 60000.0f /
              (ENCODER_COUNTS_PER_REV * elapsedMs);
  lastCount = count1;
  lastSample = now;
 if (!isfinite(rpm) ||
    rpm < -3.0f ||
    rpm > MAX_TEST_RPM) {

  stopMotor();
  phase = 0;

  Serial.printf("ABORT: RPM = %.2f\n", rpm);
  return;
 }
  uint32_t elapsedPhase = now - phaseStart;
  Serial.printf(
    "%d,%.2f\n",
    phase == 1 ? PWM_LOW : PWM_HIGH,
    rpm
  );
  if (phase == 1) {
    if (elapsedPhase >= BASE_MS - 1000) {
      baseSum += rpm;
      baseN++;
    }
    if (elapsedPhase >= BASE_MS) {
      if (baseN < 5) {
        stopMotor();
        phase = 0;
        Serial.println("ABORT: Insufficient samples.");
        return;
      }
      float baseRPM = baseSum / baseN;
      sampleT[0] = 0.0f;
      sampleRPM[0] = baseRPM;
      sampleN = 1;
      analogWrite(ENA, PWM_HIGH);
      phase = 2;
      phaseStart = now;
    }
    return;
  }
  if (sampleN < 64) {
    sampleT[sampleN] = elapsedPhase * 0.001f;
    sampleRPM[sampleN] = rpm;
    sampleN++;
  }
  if (elapsedPhase >= STEP_MS - 1000) {
    highSum += rpm;
    highN++;
  }
  if (elapsedPhase < STEP_MS) return;
  stopMotor();
  phase = 0;
  float baseRPM = baseSum / baseN;
  float highRPM = highN > 0 ? highSum / highN : 0.0f;
  float deltaRPM = highRPM - baseRPM;

  if (baseRPM < 5.0f ||
      deltaRPM < 10.0f ||
      highN < 5) {
    Serial.println("FAILED: RPM change too small.");
    return;
  }
  float crossingRPM = baseRPM + 0.63212f * deltaRPM;
  float tau = -1.0f;

  for (int i = 1; i < sampleN; i++) {
    if (sampleRPM[i] >= crossingRPM &&
        sampleRPM[i] > sampleRPM[i - 1]) {

      float f = (crossingRPM - sampleRPM[i - 1]) /
                (sampleRPM[i] - sampleRPM[i - 1]);

      tau = sampleT[i - 1] +
            f * (sampleT[i] - sampleT[i - 1]);
      break;
    }
  }
  if (tau < 0.15f || tau > 3.0f) {
    Serial.println("FAILED: Unreliable time constant.");
    return;
  }
  float K = deltaRPM / (PWM_HIGH - PWM_LOW);
  float lambda = 3.0f * tau;
  float kp = tau / (K * lambda);
  float ki = kp / tau;
  Serial.printf(
    "Result: K=%.4f RPM/PWM, tau=%.3f s\n",
    K, tau
  );
  Serial.printf(
    "PI start: Kp1=%.5f, Ki1=%.5f, Kd1=0\n",
    kp, ki
  );
}
void AutoTuneMotor2() {
  constexpr int PWM_LOW = 40;
  constexpr int PWM_HIGH = 45;
  constexpr uint32_t SAMPLE_MS = 50;
  constexpr uint32_t BASE_MS = 3000;
  constexpr uint32_t STEP_MS = 6000;
  constexpr float MAX_TEST_RPM = 120.0f;
  static int phase = 0;
  static uint32_t phaseStart = 0, lastSample = 0;
  static int32_t lastCount = 0;
  static float baseSum = 0, highSum = 0;
  static int baseN = 0, highN = 0, sampleN = 0;
  static float sampleT[64], sampleRPM[64];
  auto stopMotor = []() {
  analogWrite(ENB, 0);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
 };
  if (Serial.available()) {
    char cmd = Serial.read();
    if (cmd == 's' || cmd == 'S') {
      stopMotor();
      phase = 0;
      Serial.println("Tuning stopped.");
      return;
    }
    if ((cmd == 't' || cmd == 'T') && phase == 0) {
      int32_t other;
      readEncoderCounts(other, lastCount);
      phaseStart = lastSample = millis();
      baseSum = highSum = 0.0f;
      baseN = highN = sampleN = 0;
      digitalWrite(IN3, HIGH);
      digitalWrite(IN4, LOW);
      analogWrite(ENB, PWM_LOW);
      phase = 1;
      Serial.println("PWM,RPM");
    }
  }
  if (phase == 0) return;
  uint32_t now = millis();
  uint32_t elapsedMs = now - lastSample;
  if (elapsedMs < SAMPLE_MS) return;
  int32_t count1, count2;
  readEncoderCounts(count1, count2);
  float rpm = (count2 - lastCount) * 60000.0f /
            (ENCODER_COUNTS_PER_REV * elapsedMs);
  lastCount = count2;
  lastSample = now;
 if (!isfinite(rpm) ||
    rpm < -3.0f ||
    rpm > MAX_TEST_RPM) {

  stopMotor();
  phase = 0;

  Serial.printf("ABORT: RPM = %.2f\n", rpm);
  return;
 }
  uint32_t elapsedPhase = now - phaseStart;
  Serial.printf(
    "%d,%.2f\n",
    phase == 1 ? PWM_LOW : PWM_HIGH,
    rpm
  );
  if (phase == 1) {
    if (elapsedPhase >= BASE_MS - 1000) {
      baseSum += rpm;
      baseN++;
    }
    if (elapsedPhase >= BASE_MS) {
      if (baseN < 5) {
        stopMotor();
        phase = 0;
        Serial.println("ABORT: Insufficient samples.");
        return;
      }
      float baseRPM = baseSum / baseN;
      sampleT[0] = 0.0f;
      sampleRPM[0] = baseRPM;
      sampleN = 1;
      analogWrite(ENB, PWM_HIGH);
      phase = 2;
      phaseStart = now;
    }
    return;
  }
  if (sampleN < 64) {
    sampleT[sampleN] = elapsedPhase * 0.001f;
    sampleRPM[sampleN] = rpm;
    sampleN++;
  }
  if (elapsedPhase >= STEP_MS - 1000) {
    highSum += rpm;
    highN++;
  }
  if (elapsedPhase < STEP_MS) return;
  stopMotor();
  phase = 0;
  float baseRPM = baseSum / baseN;
  float highRPM = highN > 0 ? highSum / highN : 0.0f;
  float deltaRPM = highRPM - baseRPM;

  if (baseRPM < 5.0f ||
      deltaRPM < 10.0f ||
      highN < 5) {
    Serial.println("FAILED: RPM change too small.");
    return;
  }
  float crossingRPM = baseRPM + 0.63212f * deltaRPM;
  float tau = -1.0f;

  for (int i = 1; i < sampleN; i++) {
    if (sampleRPM[i] >= crossingRPM &&
        sampleRPM[i] > sampleRPM[i - 1]) {

      float f = (crossingRPM - sampleRPM[i - 1]) /
                (sampleRPM[i] - sampleRPM[i - 1]);

      tau = sampleT[i - 1] +
            f * (sampleT[i] - sampleT[i - 1]);
      break;
    }
  }
  if (tau < 0.15f || tau > 3.0f) {
    Serial.println("FAILED: Unreliable time constant.");
    return;
  }
  float K = deltaRPM / (PWM_HIGH - PWM_LOW);
  float lambda = 3.0f * tau;
  float kp = tau / (K * lambda);
  float ki = kp / tau;
  Serial.printf(
    "Result: K=%.4f RPM/PWM, tau=%.3f s\n",
    K, tau
  );
 Serial.printf(
  "PI start: Kp2=%.5f, Ki2=%.5f, Kd2=0\n",
  kp, ki);
}


void handleSerialCommands() {
  static char buffer[64];
  static size_t length = 0;
  static bool overflowing = false;
  constexpr float MAX_TEST_SPEED_MPS = 0.12f;
  constexpr float MAX_KP_KI = 10.0f;
  constexpr float MAX_KD = 1.0f;

  while (Serial.available() > 0) {
    char c = (char)Serial.read();

    if (c == '\r' || c == '\n') {
      if (overflowing) {
        overflowing = false;
        length = 0;
        continue;
      }
      if (length == 0) continue;

      buffer[length] = '\0';
      length = 0;
      for (char *p = buffer; *p; ++p) {
        if (*p >= 'a' && *p <= 'z') *p = (char)toupper((unsigned char)*p);
      }

      if (strcmp(buffer, "STOP") == 0) {
        commandArmed = false;
        stopMotorsImmediate();
        continue;
      }

      if (strcmp(buffer, "STATUS") == 0) {
        Serial.printf(
          "SAFE2WD M1=%.3f M2=%.3f KP1=%.5f KI1=%.5f KD1=%.5f KP2=%.5f KI2=%.5f KD2=%.5f\n",
          targetSpeed1, targetSpeed2, Kp1, Ki1, Kd1, Kp2, Ki2, Kd2
        );
        continue;
      }

      char *equals = strchr(buffer, '=');
      if (!equals) continue;
      *equals = '\0';
      char *valueText = equals + 1;

      // Set BOTH wheel targets atomically in m/s: W=left,right
      // Mapping motor1=left and motor2=right must be verified on lifted wheels.
      if (strcmp(buffer, "W") == 0) {
        char *comma = strchr(valueText, ',');
        if (!comma) continue;
        *comma = '\0';
        char *endLeft = nullptr;
        char *endRight = nullptr;
        float left = strtof(valueText, &endLeft);
        float right = strtof(comma + 1, &endRight);
        while (*endLeft == ' ' || *endLeft == '\t') ++endLeft;
        while (*endRight == ' ' || *endRight == '\t') ++endRight;
        if (endLeft == valueText || *endLeft != '\0' ||
            endRight == comma + 1 || *endRight != '\0' ||
            !isfinite(left) || !isfinite(right) ||
            fabsf(left) > MAX_TEST_SPEED_MPS ||
            fabsf(right) > MAX_TEST_SPEED_MPS) continue;
        targetSpeed1 = left;
        targetSpeed2 = right;
        lastCommandMs = millis();
        commandArmed = true;
        continue;
      }

      char *end = nullptr;
      float value = strtof(valueText, &end);
      while (*end == ' ' || *end == '\t') ++end;
      if (valueText == end || *end != '\0' || !isfinite(value)) continue;

      if (strcmp(buffer, "MM") == 0 || strcmp(buffer, "MM1") == 0 || strcmp(buffer, "MM2") == 0) {
        value /= 1000.0f;
      }

      if (strcmp(buffer, "M") == 0 || strcmp(buffer, "MM") == 0 ||
          strcmp(buffer, "M1") == 0 || strcmp(buffer, "M2") == 0 ||
          strcmp(buffer, "MM1") == 0 || strcmp(buffer, "MM2") == 0) {
        if (fabsf(value) > MAX_TEST_SPEED_MPS) continue;
        if (strcmp(buffer, "M") == 0 || strcmp(buffer, "MM") == 0) {
          targetSpeed1 = value;
          targetSpeed2 = value;
        } else if (strcmp(buffer, "M1") == 0 || strcmp(buffer, "MM1") == 0) {
          targetSpeed1 = value;
        } else {
          targetSpeed2 = value;
        }
        lastCommandMs = millis();
        commandArmed = true;
      } else if (value >= 0.0f) {
        if (strcmp(buffer, "KP1") == 0 && value <= MAX_KP_KI) Kp1 = value;
        else if (strcmp(buffer, "KI1") == 0 && value <= MAX_KP_KI) Ki1 = value;
        else if (strcmp(buffer, "KD1") == 0 && value <= MAX_KD) Kd1 = value;
        else if (strcmp(buffer, "KP2") == 0 && value <= MAX_KP_KI) Kp2 = value;
        else if (strcmp(buffer, "KI2") == 0 && value <= MAX_KP_KI) Ki2 = value;
        else if (strcmp(buffer, "KD2") == 0 && value <= MAX_KD) Kd2 = value;
      }
      continue;
    }

    if (overflowing) continue;
    if (length + 1 < sizeof(buffer)) {
      buffer[length++] = c;
    } else {
      overflowing = true;
      length = 0;
    }
  }
}
