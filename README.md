# EEZYbotARM MK2 — pilotage par potentiomètres (Arduino Nano)

Programme Arduino pour piloter le bras [EEZYbotARM MK2](https://www.thingiverse.com/thing:1454048)
avec **4 potentiomètres** (un par servo) et **2 boutons** d'enregistrement / lecture, sur un **Arduino Nano**.

![EEZYbotARM MK2](mk2.jpg)

## Câblage

| Articulation | Potentiomètre (curseur) | Servo (signal) | Modèle | Plage par défaut |
|---|---|---|---|---|
| Pince (crochet) | A0 | D6 | SG90 | 30° – 90° |
| Base rotative | A1 | D5 | MG996R | 0° – 180° |
| Hauteur | A2 | D4 | MG996R | 40° – 110° |
| Avant / arrière | A3 | D3 | MG996R | 50° – 130° |

| Bouton | Broche | Rôle |
|---|---|---|
| Enregistrer | D7 | appui court : mémorise la position ; appui long (1 s) : efface tout |
| Lecture | D8 | lance / arrête la lecture en boucle des positions mémorisées |

- Potentiomètres (10 kΩ conseillés) : une extrémité sur **5V**, l'autre sur **GND**, le curseur sur l'entrée analogique.
- Servos : alimentation **5–6 V externe** (2 A minimum, les MG996R consomment beaucoup). Ne pas alimenter les servos par la broche 5V du Nano.
- Relier la **masse de l'alimentation des servos au GND du Nano**.
- Boutons : entre la broche (D7 ou D8) et **GND**, sans résistance (pull-up interne activé).

## Installation

1. Ouvrir `arduino_code.ino` dans l'IDE Arduino.
2. Carte : **Arduino Nano**. Processeur : **ATmega328P** (ou **ATmega328P (Old Bootloader)** pour la plupart des clones).
3. Téléverser.

La bibliothèque `Servo` est incluse avec l'IDE Arduino.

## Fonctionnement

À chaque cycle (50 Hz), pour chaque articulation :

1. lecture du potentiomètre ;
2. lissage par moyenne glissante exponentielle (`SMOOTHING_FACTOR`) ;
3. conversion en angle borné aux limites de l'articulation ;
4. zone morte (`DEADBAND_DEG`) pour supprimer les tremblements ;
5. limitation de vitesse (`MAX_STEP_DEG` par cycle) pour des mouvements doux.

Au démarrage, chaque servo se place au milieu de sa plage (50 %), puis rejoint en douceur la position de son potentiomètre.

### Enregistrer et rejouer un mouvement

1. En mode manuel, placer le bras avec les potentiomètres puis appuyer brièvement sur **D7** : la position est mémorisée (20 positions maximum).
2. Répéter pour chaque étape du mouvement.
3. Appuyer sur **D8** : le bras enchaîne les positions en boucle (50°/s, pause de 0,5 s sur chaque position).
4. Appuyer de nouveau sur **D8** pour revenir en mode manuel : le bras rejoint doucement la position des potentiomètres.
5. Appui long (1 s) sur **D7** en mode manuel : efface toutes les positions.

Les positions sont gardées en RAM : elles sont perdues à la mise hors tension.

## Calibration

Les butées dépendent de votre montage. Pour les régler :

1. Mettre `DEBUG_SERIAL` à `true` et téléverser.
2. Ouvrir le moniteur série à **115200 bauds**.
3. Tourner chaque potentiomètre lentement et noter l'angle où le bras force ou touche.
4. Reporter ces valeurs dans le tableau `JOINTS` (`min` / `max`), et mettre `inverse` à `true` si un sens est inversé.

Sur le MK2, l'épaule et le coude se gênent mutuellement : vérifiez les butées du coude avec l'épaule en position avant et arrière.

## Réglages

| Constante | Rôle | Défaut |
|---|---|---|
| `LOOP_PERIOD_MS` | période de rafraîchissement | 20 ms |
| `SMOOTHING_FACTOR` | lissage (plus petit = plus lisse) | 0.15 |
| `DEADBAND_DEG` | zone morte | 1° |
| `MAX_STEP_DEG` | vitesse maximale par cycle (manuel) | 3° |
| `PLAYBACK_STEP_DEG` | vitesse par cycle en lecture | 1° |
| `POSE_HOLD_MS` | pause sur chaque position en lecture | 500 ms |
| `MAX_RECORDED_POSES` | nombre de positions mémorisables | 20 |
| `DEBUG_SERIAL` | affichage des angles sur le port série | `false` |
