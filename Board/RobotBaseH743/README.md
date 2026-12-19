# RobotBaseH743

Carte de la base mobile du robot : STM32H743 (LQFP100), TB6612FNG, MPU6050, 2 encodeurs, 3 servos.
Brochage par fonction : [`JetsonROS2/hardware/BOARD_ROBOT.md`](../../JetsonROS2/hardware/BOARD_ROBOT.md).

## Origine

Les sources KiCad d'origine (projet `STM32h7`, KiCad 7.0.7) sont perdues. Il ne restait que l'archive de
fabrication JLCPCB `gerbers/6555536A_Y2.zip` (commande de septembre 2023), qui contient :
- `YG/6555536a_y2.zip` : les Gerbers d'origine exportés par KiCad, avec les attributs X2 (composant,
  broche et net de chaque pastille et de chaque piste) ;
- `ok/` : les fichiers retravaillés par JLCPCB.

## Clone KiCad 10 (`RobotBaseH743.kicad_*`) — rev « clone-1 »

Reconstruit automatiquement à partir des Gerbers X2 par les scripts de `tools/` :

| Élément | Source | Fidélité |
|---|---|---|
| Netlist | Attributs X2 des pastilles | **Exacte** |
| Placement et rotation | Ajustement des empreintes de bibliothèque KiCad 10 sur les pastilles | Écart nul, sauf U4 (voir plus bas) |
| Pastilles (forme, taille, perçage, oblongs) | Recopiées des Gerbers, pastille par pastille | **Exactes** |
| Pistes (905) et vias (108) | Gerbers, avec leur net | **Exactes** |
| Plans internes | GROUND = GND plein, POWER = +3.3V plein | Re-remplis par KiCad |
| Contour, trous de fixation (4 × M2) | Edge_Cuts et perçage | Exacts |
| Sérigraphie | Traits d'origine importés en graphiques sur F.Silkscreen | Identique à l'original |
| Schéma | Symboles officiels KiCad 10 et étiquettes de net sur chaque broche | Électriquement exact, mise en page générée (A2, par fonction) |

**Vérifications au 2026-12-13 (kicad-cli 10.0.3) :**
- DRC : 0 erreur, 0 connexion manquante. Restent 60 avertissements `lib_footprint_mismatch`,
  attendus : les pastilles ont été recopiées de l'original et diffèrent donc de la bibliothèque.
- Parité schéma ↔ PCB : 0 écart.
- ERC : 1 avertissement. L'étiquette `USB_SHIELD` ne touche qu'une broche, fidèle à l'original.
- Recoupement de la netlist du schéma avec les Gerbers : 0 différence.

### Ce que le clone ne peut pas savoir (à vérifier)

- **Valeurs des passifs** : absentes des Gerbers. Les valeurs sont des **hypothèses** tirées des datasheets
  (100 nF de découplage, 20 pF de charge du quartz, 10 µF en 0805, 4.7k pour les pull-ups I2C,
  1.5k sur D+, 2.2 µF sur VCAP, CPOUT du MPU6050 à 2.2 nF…). À contrôler sur la carte ou sur la facture JLCPCB.
- **Référence exacte du MCU** : STM32H743**VG** ou **VI**, à lire sur la puce. Les deux ont le même brochage.
- **D2, D3, D4** : diodes Schottky en SOD-123F, référence inconnue. FB1 : ferrite 0805.

### Conventions adoptées

- Blindage USB : broche `SH`, comme dans les symboles et empreintes KiCad 10. L'original utilisait `6`.
- Nets auto-nommés renommés : `Net-(D2-A)` → `USB_VBUS_IN`, `Net-(D4-A)` → `VIN_5V`,
  `Net-(D3-A)` → `VMOT_IN`, `Net-(C20-Pad2)` / `Net-(C21-Pad2)` → `VCAP1` / `VCAP2`,
  REGOUT/CPOUT du MPU → `MPU_REGOUT` / `MPU_CPOUT`, blindage USB → `USB_SHIELD`.
- Connecteurs JST : symboles sans broche MP, car les pattes de fixation n'avaient pas de net dans l'original.
- U4 (TB6612, SSOP-24) : l'empreinte KiCad 10 a des rangées espacées de 0,2 mm de plus que celle
  utilisée en 2023. Les pastilles ont été replacées aux positions d'origine.
- La sérigraphie des empreintes de bibliothèque est déplacée sur `User.9` (non imprimée), pour ne pas
  doubler la sérigraphie d'origine.

### Régénérer le clone

Fermer KiCad, puis avec le Python fourni avec KiCad 10 (`C:\Program Files\KiCad\10.0\bin\python.exe`) :

```bash
python tools/gerber_model.py <dossier des Gerbers extraits de YG/> model.json
python tools/build_pcb.py  model.json tools/choices.json RobotBaseH743.kicad_pcb
python tools/build_sch.py  model.json tools/choices.json RobotBaseH743.kicad_sch
kicad-cli sch export netlist --format kicadsexpr -o RobotBaseH743.net RobotBaseH743.kicad_sch
python tools/sync_nets.py  RobotBaseH743.net RobotBaseH743.kicad_pcb
kicad-cli pcb drc --refill-zones --save-board --schematic-parity RobotBaseH743.kicad_pcb
```

`tools/choices.json` est produit par `tools/match.py` (recherche des empreintes, environ 10 minutes).
**Attention :** régénérer écrase toute modification manuelle du clone.

## Défauts connus de la carte (à corriger en V2)

1. **Servo1/Servo2 et PWM moteurs sur TIM5** : un seul timer, donc une seule fréquence (servos à 50 Hz,
   moteurs à environ 20 kHz). Contournement logiciel : PA2/PA3 en TIM2_CH3/CH4.
2. **INT du MPU6050 non câblée** : lecture par scrutation uniquement.
3. **Pas de pull-up** sur I2C2 et I2C3.
4. **Blindage USB isolé** : relié à rien, ni à la masse ni via un filtre RC.
5. Le MPU6050 est obsolète. L'ICM-45686 (driver déjà présent dans `STM32/sensor_drivers/`) serait un
   bon remplaçant.
