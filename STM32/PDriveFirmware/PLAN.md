# Plan — PDriveFirmware

> Brouillon : à valider. Les points marqués **❓** attendent une réponse (liste en fin de document).

## 1. Objectif

Un seul STM32H743 fait tourner :
- le **FOC** des deux moteurs (courant, vitesse, sécurité des ponts) ;
- le **firmware d'équilibrage** (IMU, estimation, contrôleur, commandes, télémétrie),

sous **FreeRTOS**, sur la carte STM32DRV8316. Succès = le robot tient en équilibre avec cette carte seule,
à un niveau au moins égal à l'ensemble actuel STM32 + XDrive (ODrive) en CAN.

## 2. Architecture proposée

### Principe : la boucle de courant n'est pas une tâche

La boucle de courant du FOC doit tourner à la fréquence du PWM (~20 kHz, toutes les 50 µs), avec une gigue
de quelques dizaines de ns. Aucune tâche FreeRTOS ne garantit ça. Elle tourne donc **en interruption**,
déclenchée par la fin de conversion ADC (elle-même déclenchée par TIM1/TIM8 au milieu de la période PWM),
avec une priorité **au-dessus** de `configMAX_SYSCALL_INTERRUPT_PRIORITY` : FreeRTOS ne la retarde jamais,
et en échange elle n'appelle aucune fonction FreeRTOS.

Les **tâches « FOC »** gèrent tout ce qui est plus lent : état des moteurs, calibration, défauts des DRV8316,
boucle de vitesse, supervision.

### Couches

```
  ┌──────────────────────── tâches « équilibrage » ────────────────────────┐
  │ task_imu (1 kHz) → task_balance (500 Hz–1 kHz) → consigne de couple    │
  │ task_comms (UART/CAN/USB)   task_telemetry   task_param                │
  └───────────────────────────────┬─────────────────────────────────────────┘
                                  │  motor_cmd (couple ou vitesse, par roue)
                                  │  motor_state (angle, vitesse, courant, défauts)
  ┌───────────────────────────────▼──── tâches « FOC » ─────────────────────┐
  │ task_motor_ctrl (1–2 kHz) : boucle de vitesse, limites, rampe           │
  │ task_motor_supervisor (100 Hz) : machine d'états, calibration,          │
  │                                  DRV8316 (SPI2), nFAULT, VBUS, freinage │
  └───────────────────────────────┬─────────────────────────────────────────┘
                                  │  consigne Iq / Id (variable partagée)
  ┌───────────────────────────────▼──── interruptions (hors FreeRTOS) ──────┐
  │ ISR ADC moteur 1 / moteur 2 (20 kHz) : lecture courants + codeur,       │
  │ Clarke/Park, PI de courant, SVPWM, protection surintensité immédiate    │
  └─────────────────────────────────────────────────────────────────────────┘
  task_watchdog : chaque tâche s'y déclare ; si l'une se bloque → ponts coupés (DRVOFF).
```

Échanges entre couches : structures partagées sans verrou (double tampon + compteur de séquence),
pour que l'ISR et les tâches ne se bloquent jamais mutuellement.

### Choix techniques proposés (corrigeables)

| Sujet | Proposition | Pourquoi |
|---|---|---|
| Horloge | HSE (quartz Y1, fréquence **❓**) → PLL1, SYSCLK 480 MHz | le FOC de 2 moteurs à 20 kHz tient largement ; USB 48 MHz exact |
| PWM | TIM1 et TIM8 en centre-aligné, 20 kHz, décalés d'une demi-période | répartir la charge des deux ISR, limiter le bruit croisé |
| Mesure de courant | ADC1/2/3 en mode injecté simultané, déclenchés par TRGO de TIM1 puis TIM8 | 3 phases d'un moteur lues au même instant |
| Codeurs | SPI3/SPI4 en DMA, lecture lancée à chaque période PWM | angle frais à chaque cycle sans occuper le CPU |
| DRV8316 | config. au démarrage par SPI2 (gain CSA, slew rate, buck désactivé), relecture périodique des registres de défaut | — |
| RTOS | FreeRTOS via CMSIS-RTOS v2 (comme `RobotSTM32FirmWare`) | même habitudes, même outillage |
| Outils | STM32CubeIDE + CubeMX, code en C | comme les autres projets `STM32/` |
| Code réutilisé | `STM32/sensor_drivers` (ICM-45686), modules `ctrl_*`, fusion IMU, télémétrie de `RobotSTM32FirmWare` **❓** | déjà mis au point sur le vrai robot |

## 3. Étapes

Chaque étape se termine par un test sur la carte. On ne passe à la suivante que si le test passe.

| # | Étape | Test de fin |
|---|---|---|
| 0 | **Projet CubeMX** : horloges HSE/PLL, FreeRTOS, TIM1/TIM8, ADC injectés, SPI + DMA, UART7 debug, génération du code | le projet compile ; `ioc_pinout.py --check` passe |
| 1 | **Mise en route** : LED, `printf` sur UART7, mesure VBUS, lecture des registres des deux DRV8316 | LED clignote, VBUS correct à ±2 %, DRV8316 répondent sans défaut |
| 2 | **Codeurs** : lecture SPI3/SPI4 en DMA | angle stable, sans saut, en tournant la roue à la main |
| 3 | **Tension en boucle ouverte** : SVPWM, champ tournant à tension fixe | le moteur tourne doucement, courant raisonnable |
| 4 | **Calibration** : paires de pôles, décalage électrique codeur ↔ rotor, sens | valeurs stables sur 5 calibrations |
| 5 | **Mesure de courant** : offsets à vide, gain CSA, Clarke/Park | courants cohérents avec un multimètre / une alim de labo |
| 6 | **Boucle de courant** (ISR) : PI Iq/Id, limitation | réponse à un échelon de Iq propre (télémétrie), Id ≈ 0 |
| 7 | **Couple et vitesse** (`task_motor_ctrl`) | suivi de consigne de vitesse, couple constant moteur bloqué |
| 8 | **Sécurité** : nFAULT, surintensité, sur/sous-tension, résistance de freinage, watchdog | chaque défaut provoqué coupe les ponts proprement |
| 9 | **IMU + télémétrie** : port du pilote ICM-45686 et du protocole de télémétrie | mêmes données qu'avec `RobotSTM32FirmWare` |
| 10 | **Équilibrage** : port du contrôleur (`ff_cascade` ou autre **❓**) | le robot tient debout |
| 11 | Commandes extérieures (Jetson / ESP32 / CAN **❓**) | consigne de vitesse/cap depuis l'extérieur |

## 4. Risques connus

- **Carte non encore éprouvée** : défauts matériels possibles (voir `Board/STM32DRV8316/STM32DRV8316/TODO.md` :
  quartz Y1 non choisi, R26, références MCU VG/VI).
- **Courant** : DRV8316 = 8 A crête, ~3 A en continu selon le refroidissement. À comparer au besoin des moteurs **❓**.
- **Erreurs d'annotation** dans le schéma (signalées par `kicad-cli`) : à corriger avant de faire confiance aux repères.

## 5. Questions ouvertes

Direction générale :
1. ❓ **Moteurs et codeurs** : quels moteurs sur cette carte (ceux du robot actuel, 2836 + réduction 16/3 ?
   des gimbal type SF2804 ?) et quel codeur sur SPI3/SPI4 (MT6835 ?).
2. ❓ **Reprise du code d'équilibrage** : porter les modules de `RobotSTM32FirmWare`
   (pilote IMU, fusion, `ff_cascade`, télémétrie) ou repartir d'une base minimale ? Plus tard, politique RL d'IsaacPoc ?
3. ❓ **État de la carte** : commandée / reçue / montée ? Quel MCU est soudé (H743**VG** ou **VI**) ? Quel quartz ?
4. ❓ **Interface de commande** : qui envoie les consignes (Jetson, ESP32), sur quel lien (UART4, UART5, CAN, USB) ?

Détails (à trancher au fil des étapes) :
5. Fréquence PWM (20 kHz proposé, inaudible) et fréquence de la boucle de vitesse.
6. Interface FOC → équilibrage : consigne de **couple** (comme aujourd'hui) ou de vitesse ?
7. Télémétrie : garder le protocole binaire existant (`STM32/Telemetry`) ? Sur quel UART ?
8. Paramètres persistants (calibration moteur, gains) : en flash interne ?
9. Mise à jour du firmware : SWD seul, ou aussi USB DFU ?
10. Faut-il garder la possibilité de piloter des ODrive en CAN depuis cette carte ?
