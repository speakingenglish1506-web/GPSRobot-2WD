#include <Arduino.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

// GPSRobot 2WD USB V2
// Hardware parameters inherited from the supplied trajectory code.

constexpr int pwm1Pin = 5, in11 = 2, in12 = 4;
constexpr int pwm2Pin = 15, in21 = 23, in22 = 22;
constexpr int enc1A = 32, enc1B = 14;
constexpr int enc2A = 13, enc2B = 26;

constexpr float wheelDiameter = 0.20f;
constexpr float wheelTrack = 0.389f;
constexpr float countsPerRev = 998.4f;

constexpr int encoderSign1 = -1, encoderSign2 = -1;
constexpr int motorSign1 = 1, motorSign2 = 1;

constexpr float kp1 = 0.09026f, ki1 = 0.25189f;
constexpr float kp2 = 0.10667f, ki2 = 0.39373f;
constexpr float ffOffset1 = 15.0f, ffOffset2 = 18.0f;
constexpr float ffSlope1 = 0.50f, ffSlope2 = 0.60f;

constexpr int maxPwm = 60;
constexpr int maxPiPwm = 40; // Provisional supervised-load-test ceiling
constexpr float loadAssistMaxPwm = 12.0f;
constexpr int minTestPwm = 20, maxTestPwm = 60;
constexpr unsigned long testDurationMs = 650;
constexpr unsigned long watchdogMs = 400;

constexpr float maxBodyV = 1.00f;
constexpr float maxBodyW = 1.20f;
constexpr float maxWheelV = 1.00f;
constexpr float maxAccel = 0.40f;

portMUX_TYPE encoderMux = portMUX_INITIALIZER_UNLOCKED;

volatile int32_t count1 = 0, count2 = 0;
volatile uint8_t state1 = 0, state2 = 0;

// Quadrature convention inherited from original motor code.
const int8_t steps[16] = {
    0, 1, -1, 0,
    -1, 0, 0, 1,
    1, 0, 0, -1,
    0, -1, 1, 0
};

void IRAM_ATTR encoder1Isr() {
    uint8_t next = (digitalRead(enc1A) << 1) | digitalRead(enc1B);

    portENTER_CRITICAL_ISR(&encoderMux);
    count1 += steps[(state1 << 2) | next];
    state1 = next;
    portEXIT_CRITICAL_ISR(&encoderMux);
}

void IRAM_ATTR encoder2Isr() {
    uint8_t next = (digitalRead(enc2A) << 1) | digitalRead(enc2B);

    portENTER_CRITICAL_ISR(&encoderMux);
    count2 += steps[(state2 << 2) | next];
    state2 = next;
    portEXIT_CRITICAL_ISR(&encoderMux);
}

void getCounts(int32_t &a, int32_t &b) {
    portENTER_CRITICAL(&encoderMux);
    a = count1;
    b = count2;
    portEXIT_CRITICAL(&encoderMux);
}

enum Mode { IDLE, ARMED, RUN, TEST };
Mode mode = IDLE;
bool autoArmed = false;

float requested1 = 0, requested2 = 0;
float target1 = 0, target2 = 0;
float rpm1 = 0, rpm2 = 0;
float integral1 = 0, integral2 = 0;

int duty1 = 0, duty2 = 0;
int testMotor = 0, testPwm = 0;
int32_t testStartCount = 0;

unsigned long lastCommandMs = 0;
unsigned long testStartMs = 0;
unsigned long lastControlMs = 0;
unsigned long stall1At = 0, stall2At = 0;

void drive(int pwmPin, int inA, int inB, int direction, int duty) {
    analogWrite(pwmPin, 0);

    if (direction == 0 || duty <= 0) {
        digitalWrite(inA, LOW);
        digitalWrite(inB, LOW);
        return;
    }

    digitalWrite(inA, direction > 0 ? HIGH : LOW);
    digitalWrite(inB, direction < 0 ? HIGH : LOW);
    analogWrite(pwmPin, constrain(duty, 0, maxPwm));
}

void stopRobot() {
    drive(pwm1Pin, in11, in12, 0, 0);
    drive(pwm2Pin, in21, in22, 0, 0);

    mode = IDLE;
    autoArmed = false;
    requested1 = requested2 = target1 = target2 = 0;
    integral1 = integral2 = 0;
    duty1 = duty2 = testMotor = testPwm = 0;
    stall1At = stall2At = 0;
}

void status() {
    int32_t a, b;
    getCounts(a, b);

    Serial.printf(
        "STATE,mode=%d,count1=%ld,count2=%ld,"
        "rpm1=%.2f,rpm2=%.2f,pwm1=%d,pwm2=%d\n",
        (int)mode, (long)a, (long)b,
        rpm1, rpm2, duty1, duty2
    );
}

void finishTest() {
    int motor = testMotor;
    int pwm = testPwm;

    int32_t a, b;
    getCounts(a, b);

    long delta = (long)((motor == 1 ? a : b) - testStartCount);

    stopRobot();

    Serial.printf(
        "RESULT TEST%d pwm=%d deltaCount=%ld STOPPED\n",
        motor, pwm, delta
    );
}

void startTest(int motor, int pwm) {
    if (mode != IDLE) {
        Serial.println("ERR BUSY");
        return;
    }

    if (pwm < minTestPwm || pwm > maxTestPwm) {
        Serial.println("ERR PWM_RANGE_20_TO_60");
        return;
    }

    int32_t a, b;
    getCounts(a, b);

    testStartCount = motor == 1 ? a : b;
    testMotor = motor;
    testPwm = pwm;
    testStartMs = millis();
    mode = TEST;

    duty1 = motor == 1 ? pwm : 0;
    duty2 = motor == 2 ? pwm : 0;

    drive(pwm1Pin, in11, in12, motor == 1 ? motorSign1 : 0, duty1);
    drive(pwm2Pin, in21, in22, motor == 2 ? motorSign2 : 0, duty2);

    Serial.printf("OK TEST%d PWM=%d DURATION=650ms\n", motor, pwm);
}

float approach(float current, float goal, float step) {
    if (current < goal - step) return current + step;
    if (current > goal + step) return current - step;
    return goal;
}

int wheelPI(
    float speed, float measured,
    float kp, float ki,
    float offset, float slope,
    float &integral, float dt, bool allowAssist
) {
    if (fabsf(speed) < 0.002f) {
        integral = 0;
        return 0;
    }

    int direction = speed > 0 ? 1 : -1;

    if (direction * measured < -8.0f) {
        integral = 0;
        return 0;
    }

    float targetRpm = fabsf(speed) * 60.0f / (PI * wheelDiameter);
    float error = targetRpm - direction * measured;

    float ff = offset * fminf(targetRpm / 3.0f, 1.0f)
               + slope * targetRpm;

    // Extra proportional load compensation; zero at or above target speed.
    // Fade in at low target RPM and include it in anti-windup.
    float deficit = constrain(error / targetRpm, 0.0f, 1.0f);
    float loadAssist = allowAssist ? loadAssistMaxPwm * deficit * fminf(targetRpm / 3.0f, 1.0f) : 0.0f;
    float candidate = constrain(
        integral + ki * error * dt, -60.0f, 60.0f
    );

    float raw = ff + loadAssist + kp * error + candidate;

    if (!((raw > maxPiPwm && error > 0) ||
          (raw < 0 && error < 0))) {
        integral = candidate;
    }

    return (int)constrain(
        ff + loadAssist + kp * error + integral, 0.0f, (float)maxPiPwm
    );
}

void updateControl() {
    unsigned long now = millis();
    unsigned long deltaMs = now - lastControlMs;

    if (deltaMs < 20) return;
    lastControlMs = now;

    static int32_t previous1 = 0, previous2 = 0;

    int32_t c1, c2;
    getCounts(c1, c2);

    int32_t d1 = c1 - previous1;
    int32_t d2 = c2 - previous2;
    previous1 = c1;
    previous2 = c2;

    float dt = deltaMs * 0.001f;

    float sample1 = encoderSign1 * d1 * 60.0f / (countsPerRev * dt);
    float sample2 = encoderSign2 * d2 * 60.0f / (countsPerRev * dt);

    rpm1 += 0.4f * (sample1 - rpm1);
    rpm2 += 0.4f * (sample2 - rpm2);

    if (deltaMs > 250 && mode != IDLE) {
        stopRobot();
        Serial.println("FAULT CONTROL_DELAY");
        return;
    }

    if (mode == TEST) {
        if (now - testStartMs >= testDurationMs) finishTest();
        return;
    }

    if (mode == IDLE) return;

    if (now - lastCommandMs > watchdogMs) {
        stopRobot();
        Serial.println("WATCHDOG STOP");
        return;
    }

    if (fabsf(rpm1) > 120 || fabsf(rpm2) > 120) {
        stopRobot();
        Serial.println("FAULT RPM_LIMIT");
        return;
    }

    if (mode == ARMED) return;

    float oldTarget1 = target1, oldTarget2 = target2;
    target1 = approach(target1, requested1, maxAccel * dt);
    target2 = approach(target2, requested2, maxAccel * dt);
    if (oldTarget1 * target1 <= 0.0f) integral1 = 0.0f;
    if (oldTarget2 * target2 <= 0.0f) integral2 = 0.0f;

    duty1 = wheelPI(
        target1, rpm1, kp1, ki1,
        ffOffset1, ffSlope1, integral1, dt,
        requested1 * target1 > 0.0f && fabsf(requested1) >= fabsf(target1)
    );

    duty2 = wheelPI(
        target2, rpm2, kp2, ki2,
        ffOffset2, ffSlope2, integral2, dt,
        requested2 * target2 > 0.0f && fabsf(requested2) >= fabsf(target2)
    );


    int direction1 = target1 > 0 ? motorSign1 :
                     target1 < 0 ? -motorSign1 : 0;

    int direction2 = target2 > 0 ? motorSign2 :
                     target2 < 0 ? -motorSign2 : 0;

    drive(pwm1Pin, in11, in12, direction1, duty1);
    drive(pwm2Pin, in21, in22, direction2, duty2);

    bool stalled1 = fabsf(target1) >= 0.012f &&
                    duty1 > 0 && fabsf(rpm1) < 0.7f;

    bool stalled2 = fabsf(target2) >= 0.012f &&
                    duty2 > 0 && fabsf(rpm2) < 0.7f;

    if (stalled1) {
        if (!stall1At) stall1At = now;
    } else {
        stall1At = 0;
    }

    if (stalled2) {
        if (!stall2At) stall2At = now;
    } else {
        stall2At = 0;
    }

    if ((stall1At && now - stall1At > 700) ||
        (stall2At && now - stall2At > 700)) {
        stopRobot();
        Serial.println("FAULT ENCODER_OR_STALL");
    }
}

void command(const char *s) {
    if (strcmp(s, "PING") == 0) {
        Serial.println("PONG GPSROBOT_S2_DUAL_V2");
        return;
    }

    if (strcmp(s, "STATUS") == 0) {
        status();
        return;
    }

    if (strcmp(s, "STOP") == 0) {
        stopRobot();
        Serial.println("OK STOP");
        return;
    }

    if (strcmp(s, "ARM") == 0 || strcmp(s, "ARM_AUTO") == 0) {
        if (mode == TEST) {
            Serial.println("ERR BUSY");
            return;
        }

        stopRobot();
        mode = ARMED;
        autoArmed = strcmp(s, "ARM_AUTO") == 0;
        lastCommandMs = millis();

        Serial.println("OK ARM");
        return;
    }

    if (strncmp(s, "TEST1 ", 6) == 0 ||
        strncmp(s, "TEST2 ", 6) == 0) {

        int motor = s[4] - '0';
        int pwm = 0;
        char extra = 0;

        if (sscanf(s + 6, "%d %c", &pwm, &extra) != 1) {
            Serial.println("ERR TEST_FORMAT");
            return;
        }

        startTest(motor, pwm);
        return;
    }

    if (strncmp(s, "V=", 2) == 0 || strncmp(s, "A=", 2) == 0) {
        bool isAuto = s[0] == 'A';
        if (isAuto != autoArmed) { stopRobot(); Serial.println("ERR MODE_MISMATCH"); return; }
        if (mode != ARMED && mode != RUN) {
            Serial.println("ERR NOT_ARMED");
            return;
        }

        float v, w;
        char extra = 0;

        if (sscanf(s + 2, "%f,%f %c", &v, &w, &extra) != 2 ||
            !isfinite(v) || !isfinite(w)) {
            stopRobot();
            Serial.println("ERR BAD_VELOCITY");
            return;
        }

        if ((!isAuto && ((v != 0.0f && w != 0.0f) || fabsf(v) > maxBodyV || fabsf(w) > maxBodyW)) ||
            (isAuto && (v < 0.0f || v > 0.15001f || fabsf(w) > 0.35001f))) {
            stopRobot();
            Serial.println("ERR BODY_LIMIT");
            return;
        }

        float left = v - 0.5f * wheelTrack * w;
        float right = v + 0.5f * wheelTrack * w;

        if (fabsf(left) > maxWheelV || fabsf(right) > maxWheelV ||
            (isAuto && (fabsf(left) > 0.25001f || fabsf(right) > 0.25001f))) {
            stopRobot();
            Serial.println("ERR WHEEL_LIMIT");
            return;
        }

        requested1 = left;
        requested2 = right;

        lastCommandMs = millis();
        mode = RUN;

        Serial.println("OK V");
        return;
    }

    Serial.println("ERR UNKNOWN_COMMAND");
}

void readCommands() {
    static char line[64];
    static size_t len = 0;
    static bool overflow = false;

    while (Serial.available()) {
        char c = (char)Serial.read();

        if (c == '\r') continue;

        if (c == '\n') {
            if (overflow) {
                stopRobot();
                Serial.println("ERR LONG_LINE");
            } else if (len) {
                line[len] = 0;
                command(line);
            }

            len = 0;
            overflow = false;
        } else if (!overflow) {
            if (len < sizeof(line) - 1) {
                line[len++] = c;
            } else {
                overflow = true;
            }
        }
    }
}

void setup() {
    pinMode(pwm1Pin, OUTPUT);
    pinMode(in11, OUTPUT);
    pinMode(in12, OUTPUT);

    pinMode(pwm2Pin, OUTPUT);
    pinMode(in21, OUTPUT);
    pinMode(in22, OUTPUT);

    stopRobot();

    pinMode(enc1A, INPUT_PULLUP);
    pinMode(enc1B, INPUT_PULLUP);
    pinMode(enc2A, INPUT_PULLUP);
    pinMode(enc2B, INPUT_PULLUP);

    state1 = (digitalRead(enc1A) << 1) | digitalRead(enc1B);
    state2 = (digitalRead(enc2A) << 1) | digitalRead(enc2B);

    attachInterrupt(digitalPinToInterrupt(enc1A), encoder1Isr, CHANGE);
    attachInterrupt(digitalPinToInterrupt(enc1B), encoder1Isr, CHANGE);
    attachInterrupt(digitalPinToInterrupt(enc2A), encoder2Isr, CHANGE);
    attachInterrupt(digitalPinToInterrupt(enc2B), encoder2Isr, CHANGE);

    Serial.begin(115200);
    lastControlMs = millis();

    Serial.println("GPSROBOT_USB_V2 READY STOPPED");
    Serial.println("MANUAL_SPEED_S2 V_MAX=1.00 W_MAX=1.20 PI_MAX=40 ASSIST_MAX=12");
}

void loop() {
    readCommands();
    updateControl();
}
