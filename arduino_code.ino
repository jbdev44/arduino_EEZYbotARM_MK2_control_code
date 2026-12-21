/*
 * EEZYbotARM MK2 - Pilotage par 4 potentiometres + 2 boutons
 * ----------------------------------------------------------
 * Carte  : Arduino Nano (ATmega328P)
 * Bras   : EEZYbotARM MK2 (https://www.thingiverse.com/thing:1454048)
 * Servos : 3 x MG996R (base, hauteur, avant/arriere) + 1 x SG90 (pince)
 *
 * Cablage :
 *   A0 -> potentiometre pince          -> servo D6 (SG90)
 *   A1 -> potentiometre base rotative  -> servo D5 (MG996R)
 *   A2 -> potentiometre hauteur        -> servo D4 (MG996R)
 *   A3 -> potentiometre avant/arriere  -> servo D3 (MG996R)
 *   D7 -> bouton ENREGISTRER (vers GND, pull-up interne)
 *   D8 -> bouton LECTURE     (vers GND, pull-up interne)
 *
 * Modes :
 *   - MANUEL  : chaque potentiometre pilote son servo.
 *               Appui court sur D7 : memorise la position actuelle du bras.
 *               Appui long sur D7  : efface toutes les positions memorisees.
 *               Appui sur D8       : lance la lecture (si au moins 1 position).
 *   - LECTURE : le bras enchaine les positions memorisees en boucle.
 *               Appui sur D8       : arrete la lecture, retour en mode manuel.
 *
 * Chaine de traitement en mode manuel, a chaque cycle (LOOP_PERIOD_MS) :
 *   1. lecture analogique du potentiometre (0..1023)
 *   2. lissage par moyenne glissante exponentielle (supprime le bruit)
 *   3. conversion en angle borne aux limites mecaniques du servo
 *   4. zone morte : on ignore les variations inferieures a DEADBAND_DEG
 *   5. limitation de vitesse : le servo avance d'au plus MAX_STEP_DEG par cycle
 *
 * Demarrage : chaque servo se place au milieu de sa plage (50 %), puis
 * rejoint la position de son potentiometre a vitesse limitee.
 *
 * Alimentation : les servos doivent etre alimentes par une source 5-6 V
 * externe (2 A minimum pour 3 MG996R). Ne pas les alimenter par la broche 5V
 * du Nano. Relier la masse (GND) de l'alimentation a celle du Nano.
 *
 * Calibration : passer DEBUG_SERIAL a true, ouvrir le moniteur serie a
 * 115200 bauds et tourner chaque potentiometre doucement pour trouver les
 * butees reelles de votre bras, puis ajuster le tableau JOINTS ci-dessous.
 */

#include <Servo.h>

// ---------------------------------------------------------------------------
// Configuration generale
// ---------------------------------------------------------------------------

const unsigned long LOOP_PERIOD_MS = 20;   // 50 Hz, cadence de rafraichissement des servos
const float SMOOTHING_FACTOR = 0.15f;      // 0 < alpha <= 1 : plus petit = plus lisse mais plus lent
const int DEADBAND_DEG = 1;                // variation minimale (en degres) avant de bouger
const int MAX_STEP_DEG = 3;                // vitesse max en manuel : 3 deg / 20 ms = 150 deg/s
const int PLAYBACK_STEP_DEG = 1;           // vitesse en lecture : 1 deg / 20 ms = 50 deg/s

const int ADC_MIN = 0;                     // valeur lue potentiometre en butee basse
const int ADC_MAX = 1023;                  // valeur lue potentiometre en butee haute

const bool DEBUG_SERIAL = false;           // true : affiche les angles sur le port serie
const unsigned long SERIAL_BAUD = 115200;
const unsigned long DEBUG_PERIOD_MS = 200;

// ---------------------------------------------------------------------------
// Boutons
// ---------------------------------------------------------------------------

const uint8_t RECORD_BUTTON_PIN = 7;       // D7 : enregistrer / effacer
const uint8_t PLAY_BUTTON_PIN = 8;         // D8 : lecture / arret
const unsigned long DEBOUNCE_MS = 30;      // filtrage des rebonds
const unsigned long LONG_PRESS_MS = 1000;  // duree d'un appui long

// ---------------------------------------------------------------------------
// Enregistrement / lecture
// ---------------------------------------------------------------------------

const uint8_t MAX_RECORDED_POSES = 20;     // nombre maximal de positions memorisees
const unsigned long POSE_HOLD_MS = 500;    // pause sur chaque position en lecture

// ---------------------------------------------------------------------------
// Description des articulations
// ---------------------------------------------------------------------------

// Parametres fixes d'une articulation (cablage et butees).
struct JointConfig {
  const char *name;   // nom affiche en mode debug
  uint8_t potPin;     // entree analogique du potentiometre
  uint8_t servoPin;   // sortie de commande du servo
  int minAngle;       // butee basse autorisee (degres)
  int maxAngle;       // butee haute autorisee (degres)
  bool inverted;      // true : inverse le sens potentiometre -> servo
};

// Etat d'une articulation, mis a jour a chaque cycle.
struct JointState {
  Servo servo;
  float filteredAdc;  // lecture lissee du potentiometre
  int potAngle;       // angle demande par le potentiometre (apres zone morte)
  int currentAngle;   // angle reellement envoye au servo
};

// Limites par defaut : a ajuster selon votre montage (voir "Calibration").
const JointConfig JOINTS[] = {
  //  nom             pot  servo  min  max  inverse
  { "pince",         A0,  6,     30,  90,  false },  // SG90
  { "base",          A1,  5,     0,   180, false },  // MG996R
  { "hauteur",       A2,  4,     40,  110, false },  // MG996R
  { "avant_arriere", A3,  3,     50,  130, false },  // MG996R
};

const uint8_t JOINT_COUNT = sizeof(JOINTS) / sizeof(JOINTS[0]);

JointState states[JOINT_COUNT];

// ---------------------------------------------------------------------------
// Etat global
// ---------------------------------------------------------------------------

enum Mode { MODE_MANUAL, MODE_PLAYBACK };

struct Button {
  uint8_t pin;
  bool stablePressed;          // etat filtre
  bool lastRawPressed;         // derniere lecture brute
  unsigned long lastChangeMs;  // instant du dernier changement brut
  unsigned long pressedAtMs;   // instant de l'appui filtre
  bool longPressHandled;       // appui long deja traite
};

enum ButtonEvent { BUTTON_NONE, BUTTON_SHORT_PRESS, BUTTON_LONG_PRESS };

Button recordButton = { RECORD_BUTTON_PIN, false, false, 0, 0, false };
Button playButton = { PLAY_BUTTON_PIN, false, false, 0, 0, false };

Mode mode = MODE_MANUAL;
uint8_t recordedPoses[MAX_RECORDED_POSES][JOINT_COUNT];
uint8_t recordedCount = 0;
uint8_t playbackIndex = 0;
unsigned long poseReachedAtMs = 0;
bool poseReached = false;

// ---------------------------------------------------------------------------
// Fonctions utilitaires
// ---------------------------------------------------------------------------

// Convertit une lecture lissee du potentiometre en angle borne.
int adcToAngle(const JointConfig &joint, float adcValue) {
  long adc = constrain((long)(adcValue + 0.5f), ADC_MIN, ADC_MAX);
  long angle = joint.inverted
                 ? map(adc, ADC_MIN, ADC_MAX, joint.maxAngle, joint.minAngle)
                 : map(adc, ADC_MIN, ADC_MAX, joint.minAngle, joint.maxAngle);
  return constrain((int)angle, joint.minAngle, joint.maxAngle);
}

// Rapproche "current" de "target" d'au plus "maxStep".
int stepTowards(int current, int target, int maxStep) {
  int delta = constrain(target - current, -maxStep, maxStep);
  return current + delta;
}

// Lit et lisse le potentiometre d'une articulation.
void readPotentiometer(const JointConfig &config, JointState &state) {
  int raw = analogRead(config.potPin);
  state.filteredAdc += SMOOTHING_FACTOR * (raw - state.filteredAdc);

  int requested = adcToAngle(config, state.filteredAdc);
  if (abs(requested - state.potAngle) > DEADBAND_DEG) {
    state.potAngle = requested;
  }
}

// Fait avancer le servo vers "target" ; renvoie true si la cible est atteinte.
bool moveServo(JointState &state, int target, int maxStep) {
  int next = stepTowards(state.currentAngle, target, maxStep);
  if (next != state.currentAngle) {
    state.currentAngle = next;
    state.servo.write(state.currentAngle);
  }
  return state.currentAngle == target;
}

// Lit un bouton (actif a l'etat bas) et renvoie l'evenement detecte.
// Appui court : signale au relachement. Appui long : signale des LONG_PRESS_MS.
ButtonEvent readButton(Button &button, unsigned long now) {
  bool rawPressed = digitalRead(button.pin) == LOW;
  if (rawPressed != button.lastRawPressed) {
    button.lastRawPressed = rawPressed;
    button.lastChangeMs = now;
  }
  if (now - button.lastChangeMs < DEBOUNCE_MS) {
    return BUTTON_NONE;
  }

  if (rawPressed && !button.stablePressed) {
    button.stablePressed = true;
    button.pressedAtMs = now;
    button.longPressHandled = false;
  } else if (!rawPressed && button.stablePressed) {
    button.stablePressed = false;
    if (!button.longPressHandled) {
      return BUTTON_SHORT_PRESS;
    }
  } else if (rawPressed && !button.longPressHandled && now - button.pressedAtMs >= LONG_PRESS_MS) {
    button.longPressHandled = true;
    return BUTTON_LONG_PRESS;
  }
  return BUTTON_NONE;
}

void logMessage(const __FlashStringHelper *message) {
  if (DEBUG_SERIAL) {
    Serial.println(message);
  }
}

// ---------------------------------------------------------------------------
// Enregistrement et lecture
// ---------------------------------------------------------------------------

void recordCurrentPose() {
  if (recordedCount >= MAX_RECORDED_POSES) {
    logMessage(F("Memoire pleine"));
    return;
  }
  for (uint8_t i = 0; i < JOINT_COUNT; i++) {
    recordedPoses[recordedCount][i] = (uint8_t)states[i].currentAngle;
  }
  recordedCount++;
  logMessage(F("Position enregistree"));
}

void clearPoses() {
  recordedCount = 0;
  logMessage(F("Positions effacees"));
}

void startPlayback() {
  if (recordedCount == 0) {
    logMessage(F("Aucune position a rejouer"));
    return;
  }
  mode = MODE_PLAYBACK;
  playbackIndex = 0;
  poseReached = false;
  logMessage(F("Lecture"));
}

void stopPlayback() {
  mode = MODE_MANUAL;
  logMessage(F("Mode manuel"));
}

void handleButtons(unsigned long now) {
  ButtonEvent recordEvent = readButton(recordButton, now);
  ButtonEvent playEvent = readButton(playButton, now);

  if (mode == MODE_MANUAL) {
    if (recordEvent == BUTTON_SHORT_PRESS) {
      recordCurrentPose();
    } else if (recordEvent == BUTTON_LONG_PRESS) {
      clearPoses();
    }
    if (playEvent == BUTTON_SHORT_PRESS) {
      startPlayback();
    }
  } else if (playEvent == BUTTON_SHORT_PRESS) {
    stopPlayback();
  }
}

// Mode manuel : chaque servo suit son potentiometre.
void updateManual() {
  for (uint8_t i = 0; i < JOINT_COUNT; i++) {
    moveServo(states[i], states[i].potAngle, MAX_STEP_DEG);
  }
}

// Mode lecture : enchaine les positions memorisees en boucle.
void updatePlayback(unsigned long now) {
  bool allReached = true;
  for (uint8_t i = 0; i < JOINT_COUNT; i++) {
    int target = recordedPoses[playbackIndex][i];
    if (!moveServo(states[i], target, PLAYBACK_STEP_DEG)) {
      allReached = false;
    }
  }

  if (!allReached) {
    return;
  }
  if (!poseReached) {
    poseReached = true;
    poseReachedAtMs = now;
  } else if (now - poseReachedAtMs >= POSE_HOLD_MS) {
    playbackIndex = (playbackIndex + 1) % recordedCount;
    poseReached = false;
  }
}

void printDebug() {
  Serial.print(mode == MODE_MANUAL ? F("[manuel] ") : F("[lecture] "));
  for (uint8_t i = 0; i < JOINT_COUNT; i++) {
    Serial.print(JOINTS[i].name);
    Serial.print(F("="));
    Serial.print(states[i].currentAngle);
    Serial.print(F(" (adc "));
    Serial.print((int)states[i].filteredAdc);
    Serial.print(F(")  "));
  }
  Serial.print(F("poses="));
  Serial.println(recordedCount);
}

// ---------------------------------------------------------------------------
// Programme principal
// ---------------------------------------------------------------------------

void setup() {
  if (DEBUG_SERIAL) {
    Serial.begin(SERIAL_BAUD);
  }

  pinMode(RECORD_BUTTON_PIN, INPUT_PULLUP);
  pinMode(PLAY_BUTTON_PIN, INPUT_PULLUP);

  for (uint8_t i = 0; i < JOINT_COUNT; i++) {
    const JointConfig &config = JOINTS[i];
    JointState &state = states[i];

    // Demarrage a mi-course (50 %) : chaque servo se place au milieu de sa
    // plage, puis rejoint en douceur la position de son potentiometre.
    state.filteredAdc = (ADC_MIN + ADC_MAX) / 2.0f;
    state.potAngle = (config.minAngle + config.maxAngle) / 2;
    state.currentAngle = state.potAngle;

    // write() avant attach() : le premier signal envoye est deja le bon angle,
    // le servo ne passe pas par 90 degres a la mise sous tension.
    state.servo.write(state.currentAngle);
    state.servo.attach(config.servoPin);
  }
}

void loop() {
  static unsigned long lastUpdateMs = 0;
  static unsigned long lastDebugMs = 0;

  unsigned long now = millis();
  if (now - lastUpdateMs < LOOP_PERIOD_MS) {
    return;
  }
  lastUpdateMs = now;

  handleButtons(now);

  // Les potentiometres sont lus en permanence : au retour en mode manuel,
  // le bras rejoint leur position en douceur.
  for (uint8_t i = 0; i < JOINT_COUNT; i++) {
    readPotentiometer(JOINTS[i], states[i]);
  }

  if (mode == MODE_MANUAL) {
    updateManual();
  } else {
    updatePlayback(now);
  }

  if (DEBUG_SERIAL && now - lastDebugMs >= DEBUG_PERIOD_MS) {
    lastDebugMs = now;
    printDebug();
  }
}
