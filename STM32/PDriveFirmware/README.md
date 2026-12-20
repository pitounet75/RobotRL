# PDriveFirmware

Firmware de la carte **STM32DRV8316** (« PDrive ») : un STM32H743 qui fait à la fois
le **FOC des deux moteurs** et l'**équilibrage** du robot, sous FreeRTOS.
Elle remplace l'ensemble actuel « STM32 + 2 × MKS XDrive Mini en CAN » de `RobotSTM32FirmWare`.

> État : plan en cours, **protocole CAN/USB implémenté et testé sur PC**. Cartes pas encore reçues.
> Voir [`PLAN.md`](PLAN.md) (architecture proposée, étapes, questions ouvertes).

## Contenu

| Fichier | Rôle |
|---|---|
| `PDriveFirmware.ioc` | projet CubeMX de départ = brochage de la carte (copie de `Board/STM32DRV8316/STM32DRV8316/pinout/STM32DRV8316.ioc`). Horloges, FreeRTOS, timers, ADC, DMA restent à régler (étape 0 du plan). |
| `PLAN.md` | plan de développement et décisions |
| `docs/CAN_PROTOCOL.md` | protocole de commande CAN / USB (inspiré d'ODrive CAN Simple) |
| `App/config/` | table des paramètres (`pd_params`) : limites de courant, couple, vitesse par axe |
| `App/protocol/` | implémentation portable du protocole (`pd_proto`) et du transport USB (`pd_link`) |
| `tests/host/` | tests sur PC, sans carte : `make` (gcc) ou `make CC="zig cc"` |

## Matériel (d'après le schéma)

| Fonction | Périphérique | Détail |
|---|---|---|
| Pont moteur 1 / 2 | DRV8316C (U2 / U3) | transistors intégrés, 8 A crête, config. par **SPI2** (CS1 = PD6, CS2 = PD5), `NSLEEP1/2`, `DRVOFF1/2`, `NFAULT1/2` |
| PWM moteur 1 | **TIM1** CH1-3 | PE9 / PE11 / PE13 (mode 3×PWM : INLx tirées au 3,3 V) |
| PWM moteur 2 | **TIM8** CH1-3 | PC6 / PC7 / PC8 |
| Courant moteur 1 | SOA1 / SOB1 / SOC1 | ADC1_INP3 / ADC2_INP14 / ADC3_INP0 — une phase par ADC, lecture simultanée |
| Courant moteur 2 | SOA2 / SOB2 / SOC2 | ADC1_INP4 / ADC2_INP15 / ADC3_INP1 |
| Tension batterie | VBUS | ADC3_INP10 (PC0), pont 47 k / 6,8 k |
| Codeur moteur 1 / 2 | **SPI3** / **SPI4** | connecteurs 6 broches (CS = PD4 / PD3) |
| IMU | ICM-45686, **SPI1** | CS = PD7, INT1 = PD8 (EXTI) |
| Freinage | résistance R8 | PB5 = TIM3_CH2 (PWM `BREAK`) |
| Bus CAN | FDCAN1 + SN65HVD234 | PD0 / PD1, `FDCAN_ENABLE` = PD9 |
| Liaisons série | UART4, UART5 | connecteurs 4 broches |
| Debug | UART7_TX (PE8) | sur le connecteur SWD |
| USB | OTG FS | USB-C, DFU via bouton Boot |
| Bus externe | I2C1 | connecteur `EXT_I2C` |

Brochage complet et écarts `.ioc` ↔ schéma : `Board/STM32DRV8316/STM32DRV8316/pinout/PINOUT.md`.
Vérifier que le `.ioc` de ce projet reste conforme à la carte :

```
python Board/_tools/ioc_pinout.py STM32/PDriveFirmware/PDriveFirmware.ioc Board/STM32DRV8316/STM32DRV8316/STM32DRV8316.kicad_sch -o STM32/PDriveFirmware/PINOUT_CHECK.md --check
```
