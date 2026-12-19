# RobotBaseH743 — V2

Dérivée du clone exact [`../RobotBaseH743`](../RobotBaseH743/README.md) (rev clone-1), avec des corrections
**locales** : le routage d'origine est conservé, seules quelques pistes ont été ajoutées.

| # | Correction | Réalisation |
|---|---|---|
| 1 | Servo1/Servo2 sur TIM2 au lieu de TIM5 | Nets `TIM5CHAN3/4` renommés `TIM2CHAN3/4` (PA2/PA3 en AF1). Aucun changement de cuivre |
| 2 | INT du MPU6050 câblée | MPU6050.12 → **U1.84 = PD3** (EXTI3), net `MPU_INT`, 4,7 mm de piste et 2 vias |
| 3 | Pull-ups I2C2 et I2C3 | R6 (I2C2_SDA), R7 (I2C2_SCL), R8 (I2C3_SDA), R9 (I2C3_SCL), 4.7k en 0402, sous les connecteurs ; le côté +3.3V va au plan POWER par un via |
| 4 | Blindage USB relié à la masse | R10 1M en parallèle avec C26 4.7nF (0402, ≥ 50 V) entre `USB_SHIELD` et GND, près de J1 |

Nouveaux vias : 0,6 mm / perçage 0,3 mm. Nouvelles pistes : 0,25 mm. Isolement : 0,2 mm.

## Vérifications (kicad-cli 10.0.3, 2026-12-15)
- DRC : 0 erreur, 0 connexion manquante. Restent 66 avertissements `lib_footprint_mismatch`, attendus :
  pastilles recopiées de l'original et sérigraphie de bibliothèque déplacée sur User.9.
- Parité schéma ↔ PCB : 0 écart. ERC : 0.
- Les nouvelles pastilles évitent la sérigraphie d'origine (légendes des connecteurs intactes).

## Firmware
- Configurer PA2/PA3 en TIM2_CH3/CH4 ; c'est déjà fait dans `JetsonROS2/stm32_microros`.
- **À ajouter dans l'IOC :** PD3 en `GPIO_EXTI3` (front montant, label `MPU_INT`), et activer l'interruption
  « data ready » du MPU6050 (registres INT_PIN_CFG et INT_ENABLE).
- I2C2/I2C3 : les pull-ups internes du STM32 ne sont plus nécessaires.

## Points à décider avant de commander
- La sérigraphie des nouveaux composants n'est pas imprimée (référence sur F.Fab). Les ajouter à la main si on le souhaite.
- Les valeurs des passifs d'origine restent supposées (voir le README du clone).
- `tools/` : scripts qui ont produit cette V2 à partir du clone. **Attention :** les relancer écrase toute modification manuelle.
