/*
  Bras : pince + 6 articulations (comme ton schéma avec les 7 flèches).

  Sur l’appli (de la pince vers le bas) : axe1=pince, axe2=poignet, … axe7=rotation base.
  Dans le paquet série : v[6]=pince, v[0]..v[5]=6 moteurs du bras (ordre MANETTE :
  base → épaule avec J1, milieu avec J2, avant-poignet avec fins de course).

  Si les bons joysticks ne bougent pas le bon segment : règle ARM_SERVOS_WIRED_TIP_TO_BASE
  ci-dessous (souvent les nappes servo sont branchées poignet→base sur le PCA9685).

  Seulement 2 articulations bougent encore : en général le 2e joystick n’est pas sur GPIO
  32/33 (ESP32) — pas un simple réglage Arduino.

  Si TEST fait bouger un axe mais pas la manette : liaison série / paquet.
  Si TEST ne bouge pas l’axe : servo, fil, ou mauvais canal PCA9685.
*/
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver();

const int TOTAL_SERVOS = 7;
const int MIN_SERVO_VALUE = 0;
const int MAX_SERVO_VALUE = 180;
const int MIN_SPEED_VALUE = 0;
const int MAX_SPEED_VALUE = 100;
const int NO_SMOOTH_THRESHOLD = 50;

const int servoChannels[TOTAL_SERVOS] = {0, 1, 2, 3, 4, 5, 7};
const int OPPOSITE_SERVO_CHANNEL = 6;

const int SERVO_MIN_PULSE = 500;
const int SERVO_MAX_PULSE = 2500;
const int PULSE_FREQ = 50;

float currentPositions[TOTAL_SERVOS];
float targetPositions[TOTAL_SERVOS];
int currentSpeed = 50;
bool autoMode = false;
bool isMoving = false;
int receivedPositions = 0;
String inputBuffer = "";
bool inputComplete = false;

const float MAX_SMOOTH_FACTOR = 0.05;
const int MIN_DELAY = 10;
const int MAX_DELAY = 50;
const float THRESHOLD = 0.5;

int angleToPulse(float angle) {
  int pulse = map(round(angle), 0, 180, SERVO_MIN_PULSE, SERVO_MAX_PULSE);
  return map(pulse, 0, 20000, 0, 4096);
}

float getSmoothFactor() {
  if (currentSpeed <= NO_SMOOTH_THRESHOLD) {
    return 1.0;
  }
  float speedRatio =
      (currentSpeed - NO_SMOOTH_THRESHOLD) /
      (float)(MAX_SPEED_VALUE - NO_SMOOTH_THRESHOLD);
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

const int GRIP_OPEN  = 25;
const int GRIP_CLOSE = 155;

// 1 = une ligne par paquet manette reçu (vérifier que 6 valeurs diffèrent)
#define DEBUG_MANETTE_RX 0

// 0 = connecteurs servo sur le PCA9685 dans le même ordre que la manette (base → pince)
// 1 = nappe inversée (1er connecteur = près de la pince, dernier = base) — essaie si tout semble « croisé »
#define ARM_SERVOS_WIRED_TIP_TO_BASE 0

#if ARM_SERVOS_WIRED_TIP_TO_BASE
static const uint8_t PACKET_TO_JOINT[6] = {5, 4, 3, 2, 1, 0};
#else
static const uint8_t PACKET_TO_JOINT[6] = {0, 1, 2, 3, 4, 5};
#endif

void applyManettePacket9(int *v) {
  autoMode = true;
  if (v[7] != 0) {
    for (int i = 0; i < TOTAL_SERVOS; i++) {
      targetPositions[i] = 90;
    }
    isMoving = true;
    Serial.println("Manette RESET -> home");
    return;
  }

  targetPositions[0] =
      map(constrain(v[6], 0, 1), 0, 1, GRIP_OPEN, GRIP_CLOSE);

  for (int k = 0; k < 6; k++) {
    int vi = PACKET_TO_JOINT[k];
    targetPositions[k + 1] =
        map(constrain(v[vi], 0, 4095), 0, 4095, 0, 180);
  }

  int spd = constrain(v[8], MIN_SPEED_VALUE, MAX_SPEED_VALUE);
  currentSpeed = spd;

#if DEBUG_MANETTE_RX
  Serial.print(F("RX a1-6 "));
  for (int i = 0; i < 6; i++) {
    Serial.print(v[i]);
    if (i < 5)
      Serial.print(' ');
  }
  Serial.println();
#endif

  isMoving = true;
}

void applyManettePacket7(int *v) {
  autoMode = true;
  if (v[5] != 0) {
    for (int i = 0; i < TOTAL_SERVOS; i++) {
      targetPositions[i] = 90;
    }
    isMoving = true;
    Serial.println("Manette RESET -> home");
    return;
  }

  targetPositions[0] = map(constrain(v[0], 0, 4095), 0, 4095, 0, 180);
  targetPositions[1] = map(constrain(v[1], 0, 4095), 0, 4095, 0, 180);
  targetPositions[2] = map(constrain(v[2], 0, 4095), 0, 4095, 0, 180);
  targetPositions[3] = map(constrain(v[3], 0, 4095), 0, 4095, 0, 180);
  targetPositions[4] =
      map(constrain(v[4], 0, 1), 0, 1, GRIP_OPEN, GRIP_CLOSE);

  int spd = constrain(v[6], MIN_SPEED_VALUE, MAX_SPEED_VALUE);
  currentSpeed = spd;

  isMoving = true;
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
  pwm.setPWM(OPPOSITE_SERVO_CHANNEL, 0, angleToPulse(90));

  Serial.println("Bras pret (serie + manette)");
}

void loop() {
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (inputBuffer.length() > 0)
        inputComplete = true;
    } else if (inputBuffer.length() < 200) {
      inputBuffer += c;
    }
  }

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
          float step = (diff > 0) ? min(diff, 1.0f) : max(diff, -1.0f);
          currentPositions[i] += step;
        } else {
          float step = diff * smoothFactor;
          float maxStep = 2.0f * (currentSpeed / 100.0f);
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
  if (command.length() == 0)
    return;

  if (command == "RESET") {
    for (int i = 0; i < TOTAL_SERVOS; i++) {
      targetPositions[i] = 90;
    }
    autoMode = true;
    isMoving = true;
    Serial.println("RESET ok");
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

  if (command == "TEST") {
    Serial.println(
        F("TEST: mouvement chaque axe 1..6 (pince fixe). Eloigner obstacle."));
    bool prevAuto = autoMode;
    autoMode = false;
    isMoving = false;
    for (int j = 1; j <= 6; j++) {
      Serial.print(F("Axe "));
      Serial.println(j);
      for (int step = 0; step < 3; step++) {
        int ang = (step == 0) ? 30 : (step == 1) ? 150 : 90;
        currentPositions[j] = ang;
        targetPositions[j] = ang;
        pwm.setPWM(servoChannels[j], 0, angleToPulse(ang));
        if (j == 5) {
          pwm.setPWM(OPPOSITE_SERVO_CHANNEL, 0, angleToPulse(180 - ang));
        }
        delay(700);
      }
    }
    autoMode = prevAuto;
    Serial.println(F("TEST fin."));
    return;
  }

  int manetteVals[12];
  int n = parseSpaceInts(command, manetteVals, 12);
  if (n == 9) {
    applyManettePacket9(manetteVals);
    return;
  }
  if (n == 7) {
    applyManettePacket7(manetteVals);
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
        receivedPositions++;
        if (receivedPositions == TOTAL_SERVOS) {
          isMoving = true;
          receivedPositions = 0;
        }
      }
    }
  }
}
