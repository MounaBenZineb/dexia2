#include "BluetoothSerial.h"

BluetoothSerial SerialBT;

// Joystick 1
#define JOY1_X   13
#define JOY1_Y   15
#define JOY1_SW  14

// Joystick 2
#define JOY2_X   12
#define JOY2_Y   2
#define JOY2_SW  27

#define BTN_GRIPPER 18
#define BTN_RESET   19
#define BTN_SPEED   21
#define LED         4

const int ADC_CENTER = 2048;
const int ADC_MIN = 0;
const int ADC_MAX = 4095;
const int DEADZONE = 430;
const int ADC_SAMPLES = 4;
const unsigned long SEND_PERIOD_MS = 80;

#define GRIP_TOGGLE 1
#define DEBUG_ADC 0

unsigned long lastSend = 0;
unsigned long lastAdcDbg = 0;

int speedMode = 50;
bool gripClosed = false;
bool lastGripDown = false;
int joy1Lock = 0; // 0=none, 1=X, 2=Y
int joy2Lock = 0; // 0=none, 1=X, 2=Y

static int readSmoothed(int pin) {
  long sum = 0;
  for (int i = 0; i < ADC_SAMPLES; i++) {
    sum += analogRead(pin);
    delayMicroseconds(120);
  }
  return (int)(sum / ADC_SAMPLES);
}

static int applyDeadzone(int v) {
  if (abs(v - ADC_CENTER) <= DEADZONE) return ADC_CENTER;
  return constrain(v, ADC_MIN, ADC_MAX);
}

static bool isActive(int v) {
  return abs(v - ADC_CENTER) > DEADZONE;
}

static int dominantAxisValue(int x, int y) {
  int dx = abs(x - ADC_CENTER);
  int dy = abs(y - ADC_CENTER);
  if (dx == 0 && dy == 0) return ADC_CENTER;
  return (dx >= dy) ? x : y;
}

static void lockedAxisFromStick(int x, int y, int &lock, int &outX, int &outY) {
  int dx = abs(x - ADC_CENTER);
  int dy = abs(y - ADC_CENTER);
  bool xActive = dx > DEADZONE;
  bool yActive = dy > DEADZONE;

  outX = ADC_CENTER;
  outY = ADC_CENTER;

  if (!xActive && !yActive) {
    lock = 0;
    return;
  }

  if (lock == 0) {
    lock = (dx >= dy) ? 1 : 2;
  }

  if (lock == 1) outX = x;
  else outY = y;
}

static void selectAxisFromStick(int x, int y, int &outX, int &outY) {
  bool xActive = isActive(x);
  bool yActive = isActive(y);

  outX = ADC_CENTER;
  outY = ADC_CENTER;

  if (xActive && !yActive) {
    outX = x;
    return;
  }
  if (yActive && !xActive) {
    outY = y;
    return;
  }
  if (xActive && yActive) {
    int dx = abs(x - ADC_CENTER);
    int dy = abs(y - ADC_CENTER);
    if (dx >= dy) outX = x;
    else outY = y;
  }
}

static void mapArmAxes(int j1x, int j1y, int j2x, int j2y, bool sw1, bool sw2,
                       int &a1, int &a2, int &a3, int &a4, int &a5, int &a6) {
  int x1 = applyDeadzone(j1x);
  int y1 = applyDeadzone(j1y);
  int x2 = applyDeadzone(j2x);
  int y2 = applyDeadzone(j2y);

  a1 = ADC_CENTER;
  a2 = ADC_CENTER;
  a3 = ADC_CENTER;
  a4 = ADC_CENTER;
  a5 = ADC_CENTER;
  a6 = ADC_CENTER;

  // Joy1: X->a1, Y->a2. With SW1, X/Y control only a3.
  if (sw1) {
    joy1Lock = 0;
    int v = dominantAxisValue(x1, y1);
    if (isActive(v)) a3 = v;
  } else {
    lockedAxisFromStick(x1, y1, joy1Lock, a1, a2);
  }

  // Joy2: X->a4, Y->a5. With SW2, X/Y control only a6.
  if (sw2) {
    joy2Lock = 0;
    int v = dominantAxisValue(x2, y2);
    if (isActive(v)) a6 = v;
  } else {
    lockedAxisFromStick(x2, y2, joy2Lock, a4, a5);
  }
}

static void sendPacket(int a1, int a2, int a3, int a4, int a5, int a6,
                       int grip, int reset, int spd) {
  if (SerialBT.hasClient()) {
    SerialBT.print(a1); SerialBT.print(" ");
    SerialBT.print(a2); SerialBT.print(" ");
    SerialBT.print(a3); SerialBT.print(" ");
    SerialBT.print(a4); SerialBT.print(" ");
    SerialBT.print(a5); SerialBT.print(" ");
    SerialBT.print(a6); SerialBT.print(" ");
    SerialBT.print(grip); SerialBT.print(" ");
    SerialBT.print(reset); SerialBT.print(" ");
    SerialBT.println(spd);
  }

  Serial.print(a1); Serial.print(" ");
  Serial.print(a2); Serial.print(" ");
  Serial.print(a3); Serial.print(" ");
  Serial.print(a4); Serial.print(" ");
  Serial.print(a5); Serial.print(" ");
  Serial.print(a6); Serial.print(" ");
  Serial.print(grip); Serial.print(" ");
  Serial.print(reset); Serial.print(" ");
  Serial.println(spd);
}

void setup() {
  Serial.begin(115200);
  SerialBT.begin("RobotArm_Manette");
  SerialBT.enableSSP();

  pinMode(BTN_GRIPPER, INPUT_PULLUP);
  pinMode(BTN_RESET, INPUT_PULLUP);
  pinMode(BTN_SPEED, INPUT_PULLUP);
  pinMode(JOY1_SW, INPUT_PULLUP);
  pinMode(JOY2_SW, INPUT_PULLUP);
  pinMode(LED, OUTPUT);
  digitalWrite(LED, LOW);

  analogReadResolution(12);
  analogSetPinAttenuation(JOY1_X, ADC_11db);
  analogSetPinAttenuation(JOY1_Y, ADC_11db);
  analogSetPinAttenuation(JOY2_X, ADC_11db);
  analogSetPinAttenuation(JOY2_Y, ADC_11db);

  Serial.println("Manette ESP32 Ready");
}

void loop() {
  int j1x = readSmoothed(JOY1_X);
  int j1y = readSmoothed(JOY1_Y);
  int j2x = readSmoothed(JOY2_X);
  int j2y = readSmoothed(JOY2_Y);

#if DEBUG_ADC
  if (millis() - lastAdcDbg > 500) {
    lastAdcDbg = millis();
    Serial.print("J1: ");
    Serial.print(j1x); Serial.print(" "); Serial.print(j1y);
    Serial.print(" | J2: ");
    Serial.print(j2x); Serial.print(" "); Serial.println(j2y);
  }
#endif

  bool sw1 = !digitalRead(JOY1_SW);
  bool sw2 = !digitalRead(JOY2_SW);
  bool gripDown = !digitalRead(BTN_GRIPPER);
  bool reset = !digitalRead(BTN_RESET);
  bool speedB = !digitalRead(BTN_SPEED);

#if GRIP_TOGGLE
  if (gripDown && !lastGripDown) {
    gripClosed = !gripClosed;
  }
  lastGripDown = gripDown;
  int gripVal = gripClosed ? 1 : 0;
#else
  int gripVal = gripDown ? 1 : 0;
#endif

  int a1, a2, a3, a4, a5, a6;
  mapArmAxes(j1x, j1y, j2x, j2y, sw1, sw2, a1, a2, a3, a4, a5, a6);

  bool stickActive =
      (a1 != ADC_CENTER) || (a2 != ADC_CENTER) || (a3 != ADC_CENTER) ||
      (a4 != ADC_CENTER) || (a5 != ADC_CENTER) || (a6 != ADC_CENTER);
  bool ledOn = stickActive || gripDown || reset || speedB || sw1 || sw2;
  digitalWrite(LED, ledOn ? HIGH : LOW);

  if (millis() - lastSend > SEND_PERIOD_MS) {
    lastSend = millis();
    sendPacket(a1, a2, a3, a4, a5, a6, gripVal, reset ? 1 : 0, speedMode);
  }

  if (speedB) {
    speedMode = (speedMode <= 40) ? 80 : 30;
    delay(250);
  }

  if (reset) {
#if GRIP_TOGGLE
    gripClosed = false;
#endif
    delay(250);
  }

  delay(5);
}