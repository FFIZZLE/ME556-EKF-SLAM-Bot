

#include <Arduino.h>
#include <math.h>
#include <stdlib.h>

const uint8_t PIN_STBY = 6;
const uint8_t PIN_AIN1 = 7;   // left motor
const uint8_t PIN_AIN2 = 8;
const uint8_t PIN_PWMA = 9;
const uint8_t PIN_PWMB = 10;  // right motor
const uint8_t PIN_BIN1 = 11;
const uint8_t PIN_BIN2 = 12;

const bool LEFT_MOTOR_REVERSED  = true;
const bool RIGHT_MOTOR_REVERSED = false;
const bool LEFT_ENC_REVERSED    = false;
const bool RIGHT_ENC_REVERSED   = true;

const float WHEEL_DIAM_MM   = 70.0f;
const float GEAR_RATIO      = 3952.0f / 33.0f;
const float ENC_CPR         = 12.0f; 
const float COUNTS_PER_REV  = ENC_CPR * GEAR_RATIO;
const float MM_PER_COUNT    = PI * WHEEL_DIAM_MM / COUNTS_PER_REV; 
const float TRACK_MM        = 141.0f;


const uint32_t CONTROL_PERIOD_US = 20000;
const uint32_t CMD_TIMEOUT_MS    = 500;

const float MAX_WHEEL_SPEED  = 450.0f;
const float MAX_ACCEL        = 800.0f;

// Wheel speed PI + feedforward:  pwm = sign*PWM_STATIC + KFF*v + KP*e + I
const float PWM_STATIC  = 25.0f;   // = DEADBAND in 3ft_PID_test
const float KFF         = 0.29f;   // = 0.09 PWM per (count/s) at 2x decoding in 3ft_PID_test
const float KP          = 0.30f;   // PWM per mm/s of error
const float KI          = 1.50f;   // PWM per (mm/s * s)
const float I_LIMIT     = 80.0f;   // anti-windup clamp, PWM
const int   PWM_MAX     = 200;     // same cap as 3ft_PID_test
const float SPEED_LPF   = 0.5f;    // 0..1, weight of newest speed sample

// ============================= STATE ======================================
volatile int32_t encLeftRaw  = 0;
volatile int32_t encRightRaw = 0;
volatile uint16_t encErrors  = 0;
volatile uint8_t  prevPortD  = 0;

enum Mode : uint8_t { MODE_STOP, MODE_VEL, MODE_PWM };
Mode mode = MODE_STOP;

float cmdL = 0, cmdR = 0;        // commanded wheel speeds (mm/s)
float rampL = 0, rampR = 0;      // accel-limited setpoints
float measL = 0, measR = 0;      // filtered measured speeds
float integL = 0, integR = 0;
int   pwmCmdL = 0, pwmCmdR = 0;  // raw PWM for MODE_PWM

int32_t lastEncL = 0, lastEncR = 0;
float poseX = 0, poseY = 0, poseTh = 0;

uint32_t lastTickUs = 0;
uint32_t lastCmdMs  = 0;

char    rxBuf[48];
uint8_t rxLen = 0;

// ======================== ENCODER INTERRUPT ===============================
// 2-bit state per encoder = (B<<1)|A. Index = (old<<2)|new.
// Forward sequence 0->1->3->2->0 gives +1 each step.
static const int8_t QDEC[16] = {
   0, +1, -1,  0,
  -1,  0,  0, +1,
  +1,  0,  0, -1,
   0, -1, +1,  0
};

// 2-bit encoder state from PORTD: bit0 = A, bit1 = B
static inline uint8_t leftBits(uint8_t p)  { return ((p >> 2) & 1) | (((p >> 4) & 1) << 1); } // A=PD2, B=PD4
static inline uint8_t rightBits(uint8_t p) { return ((p >> 3) & 1) | (((p >> 5) & 1) << 1); } // A=PD3, B=PD5

ISR(PCINT2_vect) {
  uint8_t c    = PIND;
  uint8_t newL = leftBits(c);
  uint8_t newR = rightBits(c);
  uint8_t oldL = leftBits(prevPortD);
  uint8_t oldR = rightBits(prevPortD);

  encLeftRaw  += QDEC[(oldL << 2) | newL];
  encRightRaw += QDEC[(oldR << 2) | newR];

  // Both channels changed at once = a missed edge (should stay ~0)
  if ((oldL ^ newL) == 0x03 || (oldR ^ newR) == 0x03) encErrors++;

  prevPortD = c;
}

void readEncoders(int32_t &l, int32_t &r, uint16_t &errs) {
  noInterrupts();
  l = encLeftRaw;
  r = encRightRaw;
  errs = encErrors;
  interrupts();
  if (LEFT_ENC_REVERSED)  l = -l;
  if (RIGHT_ENC_REVERSED) r = -r;
}

// ============================= MOTORS =====================================
void driveOne(uint8_t in1, uint8_t in2, uint8_t pwmPin, int pwm, bool reversed) {
  if (reversed) pwm = -pwm;
  pwm = constrain(pwm, -PWM_MAX, PWM_MAX);
  if (pwm > 0) {
    digitalWrite(in1, HIGH); digitalWrite(in2, LOW);
    analogWrite(pwmPin, pwm);
  } else if (pwm < 0) {
    digitalWrite(in1, LOW);  digitalWrite(in2, HIGH);
    analogWrite(pwmPin, -pwm);
  } else {
    // short brake: IN1 = IN2 = HIGH
    digitalWrite(in1, HIGH); digitalWrite(in2, HIGH);
    analogWrite(pwmPin, 0);
  }
}

void setMotors(int left, int right) {
  driveOne(PIN_AIN1, PIN_AIN2, PIN_PWMA, left,  LEFT_MOTOR_REVERSED);
  driveOne(PIN_BIN1, PIN_BIN2, PIN_PWMB, right, RIGHT_MOTOR_REVERSED);
}

void stopAll() {
  mode = MODE_STOP;
  cmdL = cmdR = rampL = rampR = 0;
  integL = integR = 0;
  pwmCmdL = pwmCmdR = 0;
  setMotors(0, 0);
}

// ========================= SPEED CONTROL ==================================
int wheelPI(float target, float meas, float &integ, float dt) {
  if (fabs(target) < 1.0f) {     // treat as stop
    integ = 0;
    return 0;
  }
  float err = target - meas;
  integ += KI * err * dt;
  integ = constrain(integ, -I_LIMIT, I_LIMIT);
  float ff = (target > 0 ? PWM_STATIC : -PWM_STATIC) + KFF * target;
  float u  = ff + KP * err + integ;
  return (int)constrain(u, (float)-PWM_MAX, (float)PWM_MAX);
}

float rampToward(float current, float target, float maxStep) {
  if (target > current + maxStep) return current + maxStep;
  if (target < current - maxStep) return current - maxStep;
  return target;
}


// ============================== SETUP =====================================
void setup() {
  pinMode(PIN_STBY, OUTPUT);
  pinMode(PIN_AIN1, OUTPUT); pinMode(PIN_AIN2, OUTPUT); pinMode(PIN_PWMA, OUTPUT);
  pinMode(PIN_BIN1, OUTPUT); pinMode(PIN_BIN2, OUTPUT); pinMode(PIN_PWMB, OUTPUT);
  TCCR1B = (TCCR1B & 0b11111000) | 0x01;   // ~31 kHz PWM on D9/D10, as in 3ft_PID_test
  setMotors(0, 0);
  digitalWrite(PIN_STBY, HIGH);   // enable driver

  pinMode(2, INPUT_PULLUP);
  pinMode(3, INPUT_PULLUP);
  pinMode(4, INPUT_PULLUP);
  pinMode(5, INPUT_PULLUP);

  // Pin-change interrupt on PD2..PD5 only (not D0/D1 serial, not D6/D7 outputs)
  prevPortD = PIND;
  PCMSK2 = _BV(PCINT18) | _BV(PCINT19) | _BV(PCINT20) | _BV(PCINT21);
  PCIFR  = _BV(PCIF2);    // clear any pending flag
  PCICR |= _BV(PCIE2);

  Serial.begin(115200);
  Serial.println(F("READY,romi_drive,v2"));

  lastTickUs = micros();
  lastCmdMs  = millis();
}

// =============================== LOOP =====================================
void loop() {
  pollSerial();

  uint32_t now = micros();
  if ((uint32_t)(now - lastTickUs) >= CONTROL_PERIOD_US) {
    float dt = (now - lastTickUs) * 1e-6f;
    lastTickUs = now;
    controlTick(dt);
  }
}
