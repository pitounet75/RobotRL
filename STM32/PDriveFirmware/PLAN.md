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
| MCU | **STM32H743VI** (2 Mo flash) — décidé | |
| Horloge | HSE **16 MHz** (décidé) → PLL1 : M=4 (4 MHz), N=240 (VCO 960 MHz), P=2 → **SYSCLK 480 MHz** (VOS0, révision V), Q=12 → 80 MHz FDCAN ; USB : HSI48 + CRS calé sur le SOF (ou PLL3 → 48 MHz) | le FOC de 2 moteurs à 20 kHz tient largement ; USB 48 MHz exact |
| PWM | TIM1 et TIM8 en centre-aligné, 20 kHz, décalés d'une demi-période | répartir la charge des deux ISR, limiter le bruit croisé |
| Mesure de courant | ADC1/2/3 en mode injecté simultané, déclenchés par TRGO de TIM1 puis TIM8 | 3 phases d'un moteur lues au même instant |
| Codeurs | **MT6835** (décidé, 21 bits, SPI mode 3, CRC) sur SPI3/SPI4 en DMA, lecture « burst angle » lancée à chaque période PWM ; CRC vérifié, trame fausse → angle extrapolé, trop de fautes → défaut moteur | angle frais à chaque cycle sans occuper le CPU. Attention à la contention SPI vue sur l'ODrive (CS flottant) : CS tirés au repos |
| Commandes extérieures | **CAN (FDCAN1) et USB (CDC série virtuelle)** — décidé ; même jeu de messages sur les deux. Protocole maison inspiré de CAN Simple : [`docs/CAN_PROTOCOL.md`](docs/CAN_PROTOCOL.md), **implémenté et testé sur PC** (`App/protocol/`) | CAN pour le robot (Jetson), USB pour le PC (réglage, télémétrie, écriture du réseau) |
| DRV8316 | config. au démarrage par SPI2 (gain CSA, slew rate, buck désactivé), relecture périodique des registres de défaut | — |
| RTOS | FreeRTOS via CMSIS-RTOS v2 (comme `RobotSTM32FirmWare`) | même habitudes, même outillage |
| Outils | STM32CubeIDE + CubeMX, code en C | comme les autres projets `STM32/` |
| Code réutilisé | `STM32/sensor_drivers` (ICM-45686), modules `ctrl_*`, fusion IMU, télémétrie de `RobotSTM32FirmWare` **❓** | déjà mis au point sur le vrai robot |

## 3. Stockage persistant (configuration + poids du réseau)

Comme sur l'ODrive : une zone de flash que le firmware n'occupe pas. STM32CubeIDE / CubeProgrammer n'effacent
que les secteurs couverts par le binaire, donc cette zone **survit aux reprogrammations**
(seul un effacement complet de la puce la vide).

### Contraintes du H743 (vérifiées dans `stm32h743xx.h`)

- **Effacement par secteur de 128 Ko**, pas moins : réserver 4 Ko coûte de toute façon un secteur entier.
- **Écriture par mot de 256 bits (32 octets) avec ECC** : un mot ne s'écrit qu'une fois entre deux effacements.
- **Effacer un secteur prend jusqu'à ~2 s** et bloque toute lecture **dans la même banque** pendant ce temps.
  Si le code du FOC s'exécute depuis cette banque, l'interruption de courant se fige → moteurs hors contrôle.
- Endurance : ~10 000 effacements par secteur (sans importance pour des sauvegardes manuelles).
- 4 Ko ne suffisent pas pour le réseau : la politique d'IsaacPoc ([64, 64], 4 entrées, 2 sorties)
  fait ~4 600 poids ≈ **18 Ko en float32**, sans compter la normalisation des entrées.
- Réseau décidé : **2 couches cachées de 64** → avec N entrées et 2 sorties, (N+1)·64 + 65·64 + 65·2 poids,
  soit ~5 000 poids ≈ **20 Ko en float32** pour N = 10. Tient largement dans un secteur de 128 Ko.
- La RAM de sauvegarde de 4 Ko (backup SRAM) ne convient pas : sans pile sur VBAT, elle s'efface à la mise hors tension.

### Proposition

| | Adresse | Taille | Contenu |
|---|---|---|---|
| Firmware | `0x08000000` | banque 1 entière (1 Mo sur le VI) | code + constantes |
| Stockage A | `0x08100000` (banque 2, secteur 0) | 128 Ko | bloc complet n |
| Stockage B | `0x08120000` (banque 2, secteur 1) | 128 Ko | bloc complet n-1 |

- **Banque 2, premiers secteurs** : mêmes adresses sur H743VG et VI (le MCU soudé n'est pas encore sûr),
  et effacer/écrire en banque 2 ne bloque jamais le code qui tourne en banque 1.
  (`RobotSTM32FirmWare` utilise `0x081E0000`, qui n'existe que sur le VI.)
- **Bascule A/B** : chaque sauvegarde écrit un bloc complet dans l'autre secteur, puis seulement efface l'ancien.
  Au démarrage on prend le bloc valide au numéro de séquence le plus élevé. Une coupure pendant une sauvegarde
  laisse toujours un bloc valide.
- **Format du bloc** : en-tête (magique, version du format, numéro de séquence, longueur, CRC32), puis des
  sections typées : `MOTOR_CAL` (×2 : paires de pôles, décalage codeur, sens, R/L), `DRV8316`, `IMU_CAL`,
  `CTRL_GAINS`, `NN_POLICY` (architecture + poids + normalisation). Une section inconnue est ignorée,
  une section absente prend ses valeurs par défaut : un firmware plus récent relit un vieux bloc.
- **Sauvegarde uniquement moteurs désarmés** (refusée sinon) : effacement long et appel de courant.
- **Réseau** : les poids sont lus directement en flash (adressable comme de la mémoire) ou copiés en DTCM
  au démarrage pour l'inférence rapide. Écrits depuis le PC via la liaison série (outil Python à faire).
- 256 Ko réservés sur 1–2 Mo : le firmware actuel fait quelques centaines de Ko, la marge reste large.

## 4. Travail possible sans la carte

Les cartes arrivent bientôt. D'ici là, tout ce qui ne dépend pas du matériel peut avancer et être testé sur PC
(`STM32/tests/host`), pour qu'à réception il ne reste que l'intégration :

| Bloc | Testé comment, sans carte |
|---|---|
| Projet CubeMX (étape 0) | compile ; `ioc_pinout.py --check` |
| Maths du FOC : Clarke/Park, SVPWM, PI de courant, observateur de vitesse | tests unitaires PC + simulation d'un moteur (modèle R-L + f.é.m.) |
| Stockage persistant (A/B, CRC, sections) | tests PC avec une flash simulée, y compris coupure en pleine sauvegarde |
| Pilote DRV8316 (registres SPI) | tests PC contre la datasheet (trames attendues) |
| Inférence du réseau en C | sortie identique (à 1e-5 près) à PyTorch sur les mêmes entrées |
| Port des modules d'équilibrage | tests existants de `STM32/tests` |
| Architecture des tâches, priorités, échanges sans verrou | revue de code ; test PC des tampons |
| **Protocole CAN/USB** ✅ fait | tests PC (`tests/host`, `make CC="zig cc"`) ; compile pour Cortex-M7 |
| **Table des paramètres** ✅ fait : limites de courant, couple, vitesse par axe (limite + seuil de défaut) | 7 tests PC (28 au total) |
| Paramètres de **phase 1** (spec `docs/CAN_PROTOCOL.md` §5) : moteur, codeur, boucle de courant, gains de vitesse, tension batterie, courant de freinage | à ajouter à la table avec le FOC ; les paramètres de **phase 2** viennent une fois les moteurs mesurés |

## 5. Étapes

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
| 7b | **Stockage persistant** sur la vraie flash | calibration relue après reprogrammation et après coupure en pleine sauvegarde |
| 8 | **Sécurité** : nFAULT, surintensité, sur/sous-tension, résistance de freinage, watchdog | chaque défaut provoqué coupe les ponts proprement |
| 9 | **IMU + télémétrie** : port du pilote ICM-45686 et du protocole de télémétrie | mêmes données qu'avec `RobotSTM32FirmWare` |
| 10 | **Équilibrage** : port du contrôleur (`ff_cascade` ou autre **❓**) | le robot tient debout |
| 11 | Commandes extérieures : branchement du protocole sur FDCAN1 et USB CDC | consigne de couple des deux roues depuis le PC (USB) et la Jetson (CAN) |

## 6. Risques connus

- **Carte non encore éprouvée** : défauts matériels possibles (voir `Board/STM32DRV8316/STM32DRV8316/TODO.md` :
  quartz Y1 non choisi, R26, références MCU VG/VI).
- **Courant** : DRV8316 = 8 A crête, ~3 A en continu selon le refroidissement. À comparer au besoin des moteurs **❓**.
- **Erreurs d'annotation** dans le schéma (signalées par `kicad-cli`) : à corriger avant de faire confiance aux repères.

## 7. Questions ouvertes

Direction générale :
1. Codeurs : **MT6835** (décidé). ❓ Moteurs : non bloquant pour le firmware (R, L, paires de pôles, décalage
   mesurés à la calibration) mais à vérifier avant la mise sous puissance : courant demandé ≤ ~3 A continu / 8 A crête
   du DRV8316, vitesse max avec le KV et une batterie 4S, valeurs de départ des gains de courant.
2. ❓ (reporté) **Reprise du code d'équilibrage** : porter les modules de `RobotSTM32FirmWare`
   (pilote IMU, fusion, `ff_cascade`, télémétrie) ou repartir d'une base minimale ? Plus tard, politique RL d'IsaacPoc ?
3. **État de la carte** : pas encore reçue (arrivée prochaine) → on avance sur ce qui se teste sur PC (§4).
   MCU : **H743VI**, quartz Y1 : **16 MHz** (décidés).
   Équilibrage : **reporté**, on s'occupe d'abord du FOC et des communications.
4. Interface de commande : **CAN et USB**, protocole maison inspiré de CAN Simple (décidé, `docs/CAN_PROTOCOL.md`).

Détails (à trancher au fil des étapes) :
5. Fréquence PWM (20 kHz proposé, inaudible) et fréquence de la boucle de vitesse.
6. Interface FOC → équilibrage : consigne de **couple** (comme aujourd'hui) ou de vitesse ?
7. Télémétrie : garder le protocole binaire existant (`STM32/Telemetry`) ? Sur quel UART ?
8. Paramètres persistants : **décidé** — flash interne, zone hors firmware (§3). Réseau : 64 × 64 (décidé).
9. Mise à jour du firmware : SWD seul, ou aussi USB DFU ?
10. Faut-il garder la possibilité de piloter des ODrive en CAN depuis cette carte ?
