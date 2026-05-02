/*
  MANETTE ESP32 — Lire ce bloc si les axes sont faux
  -------------------------------------------------
  Symptôme typique : seule la pince + 2 articulations bougent, les joysticks
  semblent identiques, les axes 3–6 ne réagissent pas.

  Cause la plus fréquente : le 2e module joystick n’est pas câblé sur ses
  propres broches : VRX/VRY du joystick 2 DOIVENT aller sur GPIO 32 et 33
  (pas sur 34/35). Chaque joystick a besoin de +3.3V et GND communs.

  Vérif : mets DEBUG_ADC à 1, ouvre le moniteur 115200, bouge UN joystick
  puis l’autre : les 4 nombres j1x j1y j2x j2y doivent être différents quand
  tu ne bouges qu’un seul manche.

  Fins de course : COM→GPIO, NO→GND (NC libre). Sans appui, axe 5/6 au neutre.

  Schéma appli : pince=bouton. J1 → axes paquet 1 et 2 (base). J2 → axes 3, 4 et 5 :
  gauche/droit→3, haut/bas→4, combinaison diagonale (X−Y)→5 sauf si FC1+J1 prend l’axe 5.
  FC2+manche horizontal → axe 6 (dans ce mode l’axe 3 est au neutre pour éviter doublon).
  L’ordre PCA9685 : ARM_SERVOS_WIRED_TIP_TO_BASE dans codeArduino.ino.

  Si DIAG_COPY_J1_TO_J2=1, le 2e manche est copié sur J1 (test câblage J2).

  Axe 4 (4e valeur du paquet) = manche 2 haut/bas (GPIO JOY2_Y, défaut 33). Si l’axe 3
  bouge mais pas l’axe 4 : souvent VRX/VRY inversés sur le module 2 → SWAP_J2_XY 1,
  ou fil VRY sur une autre broche → changer JOY2_Y (ex. 36).
*/
#include "BluetoothSerial.h"

BluetoothSerial SerialBT;

// Joystick 1 : ADC1 (GPIO 34,35 = entrées analogiques uniquement)
#define JOY1_X 34
#define JOY1_Y 35
// Joystick 2 : ADC1 — broches DISTINCTES du joystick 1
#define JOY2_X 32
// VRY du 2e KY-023 ; si l’axe 4 ne bouge pas alors que l’axe 3 oui, essaie 36 (SVP) ou SWAP_J2_XY
#define JOY2_Y 33

// 1 = intervertir X et Y du joystick 2 (même effet que croiser VRX/VRY sur 32/33)
#define SWAP_J2_XY 0

// Fins de course (microswitch : COM → GPIO | NO → GND | NC non utilisé)
#define FIN_COURSE_J1 22
#define FIN_COURSE_J2 23

#define BTN_GRIPPER 18
#define BTN_RESET   19
#define BTN_SPEED   21
#define LED         4

const int ADC_CENTER = 2048;
const int DEADZONE   = 380;

// Pince : bascule à chaque appui ; la position reste après lâcher le bouton.
#define GRIP_TOGGLE 1

#define DEBUG_JOY 0
// 1 = une ligne toutes les 500 ms : j1x j1y j2x j2y (diagnostic câblage)
#define DEBUG_ADC 0
// 1 = ignore le vrai J2 ; copie J1→J2 (test : si toujours 2 axes, J2 mal câblé)
#define DIAG_COPY_J1_TO_J2 0

#define ADC_SAMPLES 4

unsigned long lastSend = 0;
unsigned long lastDbg = 0;
unsigned long lastAdcDbg = 0;
int speedMode = 50;

bool gripClosed = false;
bool lastGripDown = false;

static int readSmoothed(int pin) {
  long sum = 0;
  for (int i = 0; i < ADC_SAMPLES; i++) {
    sum += analogRead(pin);
    delayMicroseconds(120);
  }
  return (int)(sum / ADC_SAMPLES);
}

// 3e degré de liberté à partir d’un seul manche (diagonales ≠ centre)
static int axisDiff(int jx, int jy) {
  long v = (long)jx - (long)jy + (long)ADC_CENTER;
  if (v < 0)
    v = 0;
  if (v > 4095)
    v = 4095;
  return (int)v;
}

// J1 → a1,a2 ; FC1+J1 haut/bas → a5 (prioritaire sur le 3e canal J2)
// J2 → a3 (X), a4 (Y), a5 = X−Y+centre si a5 pas pris par J1
// FC2+J2 horizontal → a6 (a3 neutre pour ne pas dupliquer la même consigne)
static void mapArmAxes(int j1x, int j1y, int j2x, int j2y,
                       bool fc1, bool fc2,
                       int &a1, int &a2, int &a3, int &a4, int &a5, int &a6) {
  a6 = ADC_CENTER;

  int j2h = j2x;
  int j2v = j2y;
#if SWAP_J2_XY
  j2h = j2y;
  j2v = j2x;
#endif

  bool j1yMove = abs(j1y - ADC_CENTER) > DEADZONE;
  bool j2horizMove = abs(j2h - ADC_CENTER) > DEADZONE;

  bool a5FromJ1 = false;
  if (fc1 && j1yMove) {
    a1 = j1x;
    a2 = ADC_CENTER;
    a5 = j1y;
    a5FromJ1 = true;
  } else {
    a1 = j1x;
    a2 = j1y;
  }

  a3 = j2h;
  a4 = j2v;
  if (!a5FromJ1) {
    a5 = axisDiff(j2h, j2v);
  }

  if (fc2 && j2horizMove) {
    a6 = j2h;
    a3 = ADC_CENTER;
  }
}

static void sendPacket(int a1, int a2, int a3, int a4, int a5, int a6,
                       int grip, int reset, int spd) {
  if (SerialBT.hasClient()) {
    SerialBT.print(a1);  SerialBT.print(" ");
    SerialBT.print(a2);  SerialBT.print(" ");
    SerialBT.print(a3);  SerialBT.print(" ");
    SerialBT.print(a4);  SerialBT.print(" ");
    SerialBT.print(a5);  SerialBT.print(" ");
    SerialBT.print(a6);  SerialBT.print(" ");
    SerialBT.print(grip);  SerialBT.print(" ");
    SerialBT.print(reset); SerialBT.print(" ");
    SerialBT.println(spd);
  }

  Serial.print(a1);  Serial.print(" ");
  Serial.print(a2);  Serial.print(" ");
  Serial.print(a3);  Serial.print(" ");
  Serial.print(a4);  Serial.print(" ");
  Serial.print(a5);  Serial.print(" ");
  Serial.print(a6);  Serial.print(" ");
  Serial.print(grip);  Serial.print(" ");
  Serial.print(reset); Serial.print(" ");
  Serial.println(spd);
}

void setup() {
  Serial.begin(115200);

  SerialBT.begin("RobotArm_Manette");
  SerialBT.enableSSP();

  pinMode(BTN_GRIPPER, INPUT_PULLUP);
  pinMode(BTN_RESET,   INPUT_PULLUP);
  pinMode(BTN_SPEED,   INPUT_PULLUP);
  pinMode(FIN_COURSE_J1, INPUT_PULLUP);
  pinMode(FIN_COURSE_J2, INPUT_PULLUP);
  pinMode(LED, OUTPUT);

  digitalWrite(LED, LOW);

  analogReadResolution(12);
  analogSetPinAttenuation(JOY1_X, ADC_11db);
  analogSetPinAttenuation(JOY1_Y, ADC_11db);
  analogSetPinAttenuation(JOY2_X, ADC_11db);
  analogSetPinAttenuation(JOY2_Y, ADC_11db);

  Serial.println(
      F("J1:X1 Y2 | FC1+h/b→5 | J2:X3 Y4 diag→5 | FC2+g/d→6 | pince=18 vite=21 rst=19"));
}

void loop() {
  int j1x = readSmoothed(JOY1_X);
  int j1y = readSmoothed(JOY1_Y);
  int j2x = readSmoothed(JOY2_X);
  int j2y = readSmoothed(JOY2_Y);

#if DIAG_COPY_J1_TO_J2
  j2x = j1x;
  j2y = j1y;
#endif

#if DEBUG_ADC
  if (millis() - lastAdcDbg > 500) {
    lastAdcDbg = millis();
    Serial.print(F("ADC J1 "));
    Serial.print(j1x);
    Serial.print(" ");
    Serial.print(j1y);
    Serial.print(F(" | J2 "));
    Serial.print(j2x);
    Serial.print(" ");
    Serial.println(j2y);
  }
#endif

  bool gripDown = !digitalRead(BTN_GRIPPER);
  bool reset  = !digitalRead(BTN_RESET);
  bool speedB = !digitalRead(BTN_SPEED);
  bool fc1 = !digitalRead(FIN_COURSE_J1);
  bool fc2 = !digitalRead(FIN_COURSE_J2);

#if GRIP_TOGGLE
  if (gripDown && !lastGripDown) {
    gripClosed = !gripClosed;
  }
  lastGripDown = gripDown;
  int gripVal = gripClosed ? 1 : 0;
#else
  int gripVal = gripDown ? 1 : 0;
#endif

  int ax1, ax2, ax3, ax4, ax5, ax6;
  mapArmAxes(j1x, j1y, j2x, j2y, fc1, fc2, ax1, ax2, ax3, ax4, ax5, ax6);

#if DEBUG_JOY
  if (millis() - lastDbg > 400) {
    lastDbg = millis();
    Serial.print(F("DBG A1-6 ")); Serial.print(ax1); Serial.print(" ");
    Serial.print(ax2); Serial.print(" "); Serial.print(ax3); Serial.print(" ");
    Serial.print(ax4); Serial.print(" "); Serial.print(ax5); Serial.print(" ");
    Serial.println(ax6);
  }
#endif

  bool stickActive =
      (abs(j1x - ADC_CENTER) > DEADZONE) ||
      (abs(j1y - ADC_CENTER) > DEADZONE) ||
      (abs(j2x - ADC_CENTER) > DEADZONE) ||
      (abs(j2y - ADC_CENTER) > DEADZONE);

  bool ledOn = stickActive || gripDown || reset || speedB || fc1 || fc2;
  digitalWrite(LED, ledOn ? HIGH : LOW);

  if (millis() - lastSend > 80) {
    lastSend = millis();
    sendPacket(ax1, ax2, ax3, ax4, ax5, ax6,
               gripVal, reset ? 1 : 0, speedMode);
  }

  if (speedB) {
    speedMode = (speedMode <= 40) ? 80 : 30;
    Serial.print(F("Vitesse: "));
    Serial.println(speedMode);
    delay(250);
  }

  if (reset) {
    if (SerialBT.hasClient()) SerialBT.println("RESET");
    Serial.println(F("RESET"));
#if GRIP_TOGGLE
    gripClosed = false;
#endif
    delay(250);
  }

  delay(5);
}
