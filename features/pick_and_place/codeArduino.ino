#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver();

const int TOTAL_SERVOS = 7;
const int MIN_SERVO_VALUE = 0;
const int MAX_SERVO_VALUE = 180;
const int MIN_SPEED_VALUE = 0;
const int MAX_SPEED_VALUE = 100;
const int NO_SMOOTH_THRESHOLD = 50;

// {0=Gripper, 1=Wrist1, 2=Wrist2, 3=UpperArm, 4=LowerArm, 5=Forearm, 6=Base}
const int servoChannels[TOTAL_SERVOS] = {0, 1, 2, 3, 4, 5, 7};
const int OPPOSITE_SERVO_CHANNEL = 6;

// Packet a1..a6 -> servo index.
// joint1(base)=index6, joint2=index1, joint3=index2, joint4=index3, joint5=index4, joint6=index5.
const int PACKET_AXIS_TO_SERVO[6] = {6, 1, 2, 3, 4, 5};

const int SERVO_MIN_PULSE = 500;
const int SERVO_MAX_PULSE = 2500;
const int PULSE_FREQ = 50;

float currentPositions[TOTAL_SERVOS];
float targetPositions[TOTAL_SERVOS];
int currentSpeed = 50;
bool autoMode = true;
bool isMoving = false;
int receivedPositions = 0;
String inputBuffer = "";
bool inputComplete = false;

const float MAX_SMOOTH_FACTOR = 0.05;
const int MIN_DELAY = 10;
const int MAX_DELAY = 50;
const float THRESHOLD = 0.5;

const int ADC_CENTER = 2048;
const int ADC_DEADZONE = 430;
const int GRIP_OPEN = 25;
const int GRIP_CLOSE = 155;

int angleToPulse(float angle) {
  int pulse = map(round(angle), 0, 180, SERVO_MIN_PULSE, SERVO_MAX_PULSE);
  return map(pulse, 0, 20000, 0, 4096);
}

float getSmoothFactor() {
  if (currentSpeed <= NO_SMOOTH_THRESHOLD) {
    return 1.0;
  }
  float speedRatio = (currentSpeed - NO_SMOOTH_THRESHOLD) / (float)(MAX_SPEED_VALUE - NO_SMOOTH_THRESHOLD);
  float adjustedSmoothFactor = MAX_SMOOTH_FACTOR * (1 + (1 - speedRatio));
  return adjustedSmoothFactor;
}

int getMovementDelay() {
  return map(currentSpeed, 0, 100, MAX_DELAY, MIN_DELAY);
}

static int parseSpaceInts(String command, int *out, int maxn) {
  if (command.length() == 0) return 0;
  char buf[command.length() + 1];
  command.toCharArray(buf, sizeof(buf));
  int idx = 0;
  char *token = strtok(buf, " ");
  while (token != NULL && idx < maxn) {
    out[idx++] = atoi(token);
    token = strtok(NULL, " ");
  }
  return idx;
}

static float adcToServoAngle(int adc) {
  adc = constrain(adc, 0, 4095);
  return map(adc, 0, 4095, MIN_SERVO_VALUE, MAX_SERVO_VALUE);
}

void freezeArmTargetsNow() {
  for (int i = 0; i < 6; i++) {
    targetPositions[PACKET_AXIS_TO_SERVO[i]] = currentPositions[PACKET_AXIS_TO_SERVO[i]];
  }
}

void setHome90() {
  for (int i = 0; i < TOTAL_SERVOS; i++) {
    targetPositions[i] = 90;
  }
  targetPositions[0] = GRIP_OPEN;
  isMoving = true;
}

void applyManettePacket9(int *v) {
  // Format: a1 a2 a3 a4 a5 a6 grip reset spd
  autoMode = true;

  if (v[7] != 0) {
    setHome90();
    return;
  }

  currentSpeed = constrain(v[8], MIN_SPEED_VALUE, MAX_SPEED_VALUE);
  targetPositions[0] = (v[6] != 0) ? GRIP_CLOSE : GRIP_OPEN;

  int raw[6];
  int d[6];
  for (int i = 0; i < 6; i++) {
    raw[i] = constrain(v[i], 0, 4095);
    d[i] = abs(raw[i] - ADC_CENTER);
  }

  // Un seul axe actif par paquet: on prend la plus grande deviation.
  // Cela evite les perturbations (un axe qui "vole" un autre).
  int bestAxis = -1;
  int bestDelta = 0;
  int bestRaw = ADC_CENTER;
  for (int i = 0; i < 6; i++) {
    if (d[i] > ADC_DEADZONE && d[i] > bestDelta) {
      bestDelta = d[i];
      bestAxis = i;
      bestRaw = raw[i];
    }
  }

  // Par defaut on fige tout.
  freezeArmTargetsNow();

  bool anyAxisActive = (bestAxis >= 0 && bestDelta > ADC_DEADZONE);
  if (anyAxisActive) {
    int servoIndex = PACKET_AXIS_TO_SERVO[bestAxis];
    targetPositions[servoIndex] = adcToServoAngle(bestRaw);
  }

  if (anyAxisActive || abs(targetPositions[0] - currentPositions[0]) > THRESHOLD) {
    isMoving = true;
  } else {
    isMoving = false;
  }
}

void setup() {
  Serial.begin(9600);
  inputBuffer.reserve(200);

  pwm.begin();
  pwm.setPWMFreq(PULSE_FREQ);
  Wire.setClock(400000);

  for (int i = 0; i < TOTAL_SERVOS; i++) {
    currentPositions[i] = 90;
    targetPositions[i] = 90;
    pwm.setPWM(servoChannels[i], 0, angleToPulse(90));
  }
  currentPositions[0] = GRIP_OPEN;
  targetPositions[0] = GRIP_OPEN;
  pwm.setPWM(servoChannels[0], 0, angleToPulse(GRIP_OPEN));
  pwm.setPWM(OPPOSITE_SERVO_CHANNEL, 0, angleToPulse(90));

  Serial.println("Bras pret: origine + manette packet9");
}

void loop() {
  if (inputComplete) {
    processSerialCommand(inputBuffer);
    inputBuffer = "";
    inputComplete = false;
  }

  if (autoMode && isMoving) {
    bool allReached = true;
    float smoothFactor = getSmoothFactor();

    for (int i = 0; i < TOTAL_SERVOS; i++) {
      float diff = targetPositions[i] - currentPositions[i];

      if (abs(diff) > THRESHOLD) {
        allReached = false;

        if (currentSpeed <= NO_SMOOTH_THRESHOLD) {
          float step = (diff > 0) ? min(diff, 1.0) : max(diff, -1.0);
          currentPositions[i] += step;
        } else {
          float step = diff * smoothFactor;
          float maxStep = 2.0 * (currentSpeed / 100.0);
          if (abs(step) > maxStep) {
            step = (step > 0) ? maxStep : -maxStep;
          }
          currentPositions[i] += step;
        }

        if ((diff > 0 && currentPositions[i] > targetPositions[i]) ||
            (diff < 0 && currentPositions[i] < targetPositions[i])) {
          currentPositions[i] = targetPositions[i];
        }

        if (i == 5) {
          float oppositePosition = 180 - currentPositions[i];
          pwm.setPWM(OPPOSITE_SERVO_CHANNEL, 0, angleToPulse(oppositePosition));
        }

        pwm.setPWM(servoChannels[i], 0, angleToPulse(currentPositions[i]));
      }
    }

    if (allReached) {
      isMoving = false;
      Serial.println("DONE");
    }

    delay(getMovementDelay());
  }
}

void processSerialCommand(String command) {
  command.trim();
  if (command.length() == 0) return;

  if (command == "RESET") {
    setHome90();
    return;
  }

  if (command.startsWith("MODE")) {
    autoMode = command.substring(5).toInt() == 1;
    if (autoMode) {
      receivedPositions = 0;
      isMoving = false;
    }
    return;
  }

  if (command.startsWith("SPD")) {
    int speed = command.substring(4).toInt();
    if (speed >= MIN_SPEED_VALUE && speed <= MAX_SPEED_VALUE) {
      currentSpeed = speed;
    }
    return;
  }

  int vals[12];
  int n = parseSpaceInts(command, vals, 12);
  if (n == 9) {
    applyManettePacket9(vals);
    return;
  }

  int spaceIndex = command.indexOf(' ');
  if (spaceIndex != -1) {
    int servoIndex = command.substring(0, spaceIndex).toInt() - 1;
    float position = command.substring(spaceIndex + 1).toFloat();

    if (servoIndex >= 0 && servoIndex < TOTAL_SERVOS &&
        position >= MIN_SERVO_VALUE && position <= MAX_SERVO_VALUE) {
      targetPositions[servoIndex] = position;

      if (!autoMode) {
        currentPositions[servoIndex] = position;

        if (servoIndex == 5) {
          float oppositePosition = 180 - position;
          pwm.setPWM(OPPOSITE_SERVO_CHANNEL, 0, angleToPulse(oppositePosition));
        }

        pwm.setPWM(servoChannels[servoIndex], 0, angleToPulse(position));
      } else {
        // Fix manette/commande unique: demarrer le mouvement sans attendre 7 positions.
        isMoving = true;
      }
    }
  }
}

void serialEvent() {
  while (Serial.available()) {
    char inChar = (char)Serial.read();
    if (inChar == '\n' || inChar == '\r') {
      if (inputBuffer.length() > 0) {
        inputComplete = true;
      }
    } else if (inputBuffer.length() < 190) {
      inputBuffer += inChar;
    }
  }
}