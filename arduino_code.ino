/*
 * EEZYbotARM MK2 - Pilotage par 4 potentiometres
 * ------------------------------------------------
 * Carte  : Arduino Nano (ATmega328P)
 * Bras   : EEZYbotARM MK2 (https://www.thingiverse.com/thing:1454048)
 *
 * Chaque potentiometre commande directement un servo :
 *   A0 -> base        (rotation du bras)        -> D3
 *   A1 -> epaule      (bras principal, avant/arriere) -> D5
 *   A2 -> coude       (bras horizontal, haut/bas)     -> D6
 *   A3 -> pince       (ouverture/fermeture)     -> D9
 *
 * Chaine de traitement, a chaque cycle (toutes les LOOP_PERIOD_MS) :
 *   1. lecture analogique du potentiometre (0..1023)
 *   2. lissage par moyenne glissante exponentielle (supprime le bruit)
 *   3. conversion en angle borne aux limites mecaniques du servo
 *   4. zone morte : on ignore les variations inferieures a DEADBAND_DEG
 *   5. limitation de vitesse : le servo avance d'au plus MAX_STEP_DEG par cycle
 *
 * Alimentation : les servos (MG996R / SG90) doivent etre alimentes par une
 * source 5-6 V externe capable de fournir plusieurs amperes. Ne pas les
 * alimenter par la broche 5V du Nano. Relier la masse (GND) de l'alimentation
 * a celle du Nano.
 *
 * Calibration : passer DEBUG_SERIAL a true, ouvrir le moniteur serie a
 * 115200 bauds et tourner chaque potentiometre doucement pour trouver les
 * butees reelles de votre bras, puis ajuster minAngle / maxAngle ci-dessous.
 */

#include <Servo.h>

// ---------------------------------------------------------------------------
// Configuration generale
// ---------------------------------------------------------------------------

const unsigned long LOOP_PERIOD_MS = 20;   // 50 Hz, cadence de rafraichissement des servos
const float SMOOTHING_FACTOR = 0.15f;      // 0 < alpha <= 1 : plus petit = plus lisse mais plus lent
const int DEADBAND_DEG = 1;                // variation minimale (en degres) avant de bouger
const int MAX_STEP_DEG = 3;                // vitesse max : 3 deg / 20 ms = 150 deg/s

const int ADC_MIN = 0;                     // valeur lue potentiometre en butee basse
const int ADC_MAX = 1023;                  // valeur lue potentiometre en butee haute

const bool DEBUG_SERIAL = false;           // true : affiche les angles sur le port serie
const unsigned long SERIAL_BAUD = 115200;
const unsigned long DEBUG_PERIOD_MS = 200;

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
  int targetAngle;    // angle demande apres zone morte
  int currentAngle;   // angle reellement envoye au servo
};

// Limites par defaut : a ajuster selon votre montage (voir "Calibration").
// Les plages epaule / coude reprennent les valeurs mesurees du code d'origine.
const JointConfig JOINTS[] = {
  //  nom        pot  servo  min  max  inverse
  { "base",     A0,  3,     0,   180, false },
  { "epaule",   A1,  5,     50,  130, false },
  { "coude",    A2,  6,     40,  110, false },
  { "pince",    A3,  9,     30,  90,  false },
};

const uint8_t JOINT_COUNT = sizeof(JOINTS) / sizeof(JOINTS[0]);

JointState states[JOINT_COUNT];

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

// Lit, lisse et convertit la consigne d'une articulation.
void updateTarget(const JointConfig &config, JointState &state) {
  int raw = analogRead(config.potPin);
  state.filteredAdc += SMOOTHING_FACTOR * (raw - state.filteredAdc);

  int requested = adcToAngle(config, state.filteredAdc);
  if (abs(requested - state.targetAngle) > DEADBAND_DEG) {
    state.targetAngle = requested;
  }
}

// Fait avancer le servo vers sa consigne en respectant la vitesse max.
void updateServo(JointState &state) {
  int next = stepTowards(state.currentAngle, state.targetAngle, MAX_STEP_DEG);
  if (next != state.currentAngle) {
    state.currentAngle = next;
    state.servo.write(state.currentAngle);
  }
}

void printDebug() {
  for (uint8_t i = 0; i < JOINT_COUNT; i++) {
    Serial.print(JOINTS[i].name);
    Serial.print(F("="));
    Serial.print(states[i].currentAngle);
    Serial.print(F(" (adc "));
    Serial.print((int)states[i].filteredAdc);
    Serial.print(F(")  "));
  }
  Serial.println();
}

// ---------------------------------------------------------------------------
// Programme principal
// ---------------------------------------------------------------------------

void setup() {
  if (DEBUG_SERIAL) {
    Serial.begin(SERIAL_BAUD);
  }

  for (uint8_t i = 0; i < JOINT_COUNT; i++) {
    const JointConfig &config = JOINTS[i];
    JointState &state = states[i];

    // Le filtre demarre sur la position actuelle du potentiometre
    // pour eviter une rampe parasite au demarrage.
    state.filteredAdc = analogRead(config.potPin);
    state.targetAngle = adcToAngle(config, state.filteredAdc);
    state.currentAngle = state.targetAngle;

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

  for (uint8_t i = 0; i < JOINT_COUNT; i++) {
    updateTarget(JOINTS[i], states[i]);
    updateServo(states[i]);
  }

  if (DEBUG_SERIAL && now - lastDebugMs >= DEBUG_PERIOD_MS) {
    lastDebugMs = now;
    printDebug();
  }
}
