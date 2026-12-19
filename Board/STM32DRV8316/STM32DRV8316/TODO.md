# TODO — STM32DRV8316

Revue du schéma (ERC kicad-cli + netlist) et comparaison avec `Board/Stm32PDriveBoard/SMT32PDriveBoard.ioc`.
Valeurs vérifiées contre `Datasheets/` : DRV8316C, TPS54302, AO4406, ICM-45686 (DS-000577),
STM32H743xI/G (DS12110 rev 11), SN65HVD234 (SLLS557H). `ICM-45686.pdf` n'est qu'une fiche produit.

Beaucoup d'erreurs ERC « Power output ↔ Power output » / « Power input not driven » viennent des types de pins
du symbole DRV8316 importé (OUTx, VM, CP… en « Power input ») : bruit, pas de vrais défauts.

Dernière revue : 2026-12-05 (72 violations ERC, dont la grande majorité est ce bruit).

## ✅ Corrigé

- [x] TPS54302 : EN sur le pont R1 (VBUS→EN) / R2 (EN→GND).
- [x] FB_BK1/FB_BK2 sur le nœud R_BK/C_BK.
- [x] U3 OUTA (pins 13+14) sur `MOTOR_2_A`.
- [x] UART5 : PB12 = RX, PB13 = TX.
- [x] Mesure VBUS (R25/R26/C38) reliée à `ADC3_INP10` (PC0).
- [x] USB : D+/D− dans le bon sens (PA11 → D−, PA12 → D+).
- [x] Rail analogique `VDDA` = FB1 côté MCU + VDDA + VREF+ du STM32 + VREF/ILIM des deux DRV8316
      (C7/C8, C34/C35, C17/C18). Le 3,3 V numérique est de l'autre côté de FB1.
- [x] Un seul rail 3,3 V numérique (`+3.3V`) : buck, MCU, IMU, CAN, pull-ups, INLx, connecteurs.
- [x] CAN : terminaison (cavalier `CAN_END` + R7 120 Ω entre CANH et CANL), VCC de U6 alimenté.
- [x] `FDCAN_ENABLE` sur PD9 + R27 10 kΩ vers GND (transceiver en veille tant que le firmware ne l'active pas ;
      la datasheet recommande 1–10 kΩ externe car les biais internes sont faibles). Déclaré dans le `.ioc`.
- [x] `BREAK` sur PB5 = TIM3_CH2 (PWM) dans le `.ioc`.
- [x] Pull-up 10 kΩ (R28) sur `UART4_RX`, comme R23 sur `UART5_RX`.
- [x] BOOT0 : R29 10 kΩ vers GND + bouton `Boot` vers 3,3 V (entrée dans le bootloader USB DFU).
- [x] USB : embase J1 `USB_C_Receptacle_USB2.0_14P`, GND reliée, D+ (A6+B6) et D− (A7+B7) doublées,
      blindage via R30 1 MΩ // C39 47 nF vers GND, VBUS en l'air (détection VBUS désactivée dans CubeMX),
      CC1/CC2 : R31/R32 5,1 kΩ vers GND.
- [x] UART7_TX (PE8) sur SWD1.6 avec pull-up R24 10 kΩ ; UART7_RX retiré du `.ioc`.
- [x] INT1 de l'IMU sur PD8 (EXTI8 dans le `.ioc`), pull-up R33 vers 3,3 V.
- [x] GNDA relié à GND par le net-tie NT1 (`Device:NetTie_2`, empreinte `NetTie:NetTie-2_SMD_Pad0.5mm`),
      feuille principale en (63,5 ; 193,04). Les deux réseaux gardent leur nom dans la netlist.

## 🔴 Bloquant — reste à corriger

Plus aucun défaut de câblage bloquant connu.

### Masses (routage)
- [x] NT1 placé sous VSSA du STM32 ; îlot GNDA sur In1 et F.Cu sous le coin ADC, relié à GND uniquement par NT1.
- [x] **Changé 2026-12-06** : AGND/EPAD des DRV8316, C17–C20 sur **GND** (pad thermique vers les plans GND).
      GNDA réservé au STM32 (VDDA, VREF+, filtres RC ADC, diviseur VBUS).
- [ ] Passer INT1 en push-pull (INT1_DRIVE = 0) à l'init de l'IMU ; EXTI sur front descendant
      (au reset INT1_CONFIG2 = 0x04 : open-drain, actif bas, DS-000577 §17.23).
- [ ] (cosmétique) Renommer le label `GPIO_EXTI8` en `ICM_INT1` (et le label du `.ioc`).

### USB (J1)
- [x] J1 : XKB U262-16XN-4BVC11. VBUS (A4/A9/B4/B9) regroupé sur le label `USB_VBUS`, non connecté.

## 🟠 Cosmétique schéma

- [x] Labels `GND_BK1`/`GND_BK2` remplacés par des symboles GND : la masse s'appelle `GND` dans la netlist.
- [x] Labels `VREF+` renommés `VDDA`.
- [x] `PWR_FLAG` sur VBUS, +3.3V, VDDA, GND, GNDA (PowerStage). ERC : 1 seule violation restante, VCAP×2 du STM32 (normale).

## 🟠 Cohérence `.ioc` ↔ schéma

- [ ] Référence MCU : schéma **STM32H743VG** (1 Mo) vs `.ioc` **STM32H743VI** (2 Mo). Aligner.
- [x] HSE activé dans le `.ioc` (PH0/PH1 = RCC_OSC_IN/OUT).
- [ ] **Horloges pas encore basculées sur le HSE** : PLL source = HSI, SYSCLK = 64 MHz (HSI direct),
      horloge USB = 129 MHz (doit être **exactement 48 MHz**). À faire dans « Clock Configuration » :
      - fréquence HSE = celle de Y1 (à choisir, ex. 25 MHz) ;
      - PLL1 source HSE → SYSCLK 400 MHz (480 MHz sur révision V en VOS0) ;
      - USB : HSI48 (+ CRS synchronisé sur le SOF USB) ou PLL3Q = 48 MHz ;
      - FDCAN : HSE direct ou PLL1Q (ex. 80 MHz) pour un débit précis.
- [ ] Encodeurs **TIM5 (PA0/PA1)** et **TIM2 (PA15/PB3)** présents dans le `.ioc`, absents du schéma
      → ajouter connecteurs (ABZ) ou retirer du `.ioc`.
- [ ] **I2C1 (PB6/PB7)** dans le `.ioc`, absent du schéma → connecteur + pull-ups, ou retirer.
- [ ] **PA8/PA9/PA10** GPIO_Output dans le `.ioc`, non câblés (LEDs ?).
- [ ] Ajouter le label `NSLEEP1` sur PD14 dans le `.ioc`.
- [ ] Attribuer dans le `.ioc` : ICM_INTERRUPT (BREAK et FDCAN_ENABLE : fait).
- [ ] `Board/README.md` : le firmware utilise FDCAN2 sur PB12/PB13 ; cette carte a FDCAN1 sur PD0/PD1
      et UART5 sur PB12/PB13. Choisir.

## 🟠 Avant routage

- [ ] Annoter `CAN_END?` et `Boot?`.
- [x] Empreintes toutes assignées (F1 : Keystone 3568, 10 A).
- [ ] Connecteurs de puissance : `Power1` (2 broches) et `Motor_1`/`Motor_2` (3 broches) doivent tenir le courant
      (DRV8316 : jusqu'à 8 A crête par phase). Choisir des connecteurs dimensionnés (ex. XT30 pour l'entrée).
- [x] `fp-lib-table` du projet créée : `AO4406AL`, `ICM-45686`, `footprints` (DRV8316CRRGFR, remplace la lib globale du même nom).
- [x] Bulk d'entrée : C42 470 µF entre VBUS et GND.
- [x] **C42** : symbole `Device:C_Polarized`, + (pin 1) sur VBUS.
- [ ] **C42** : choisir la référence : tension ≥ 25 V (35 V conseillé), courant d'ondulation ≥ ~2–3 A, ESR basse mais non nulle
      (alu low-ESR ou hybride polymère, pour amortir la surtension au branchement à chaud), empreinte à assigner.
      Placer près de l'entrée Power1.
- [x] Découplage local par driver : C43/C44 et C45/C46 (10 µF + 100 nF). Les placer contre les pins VM 9–11,
      boucle courte vers PGND ; tension ≥ 35 V (10 µF en 1206/1210).
      Réf. TI DRV8316xEVM (SLVUBZ9B fig. 7-4) : **1 × 100 nF 100 V + 1 × 10 µF 63 V** par driver, pas 6 × 100 nF
      (note « ensure minimal loop to PGND »). En entrée, l'EVM a 330 µF + 1 µF/0,1 µF/10 nF/1 nF et un filtre en π
      (1 µH) + un MOSFET anti-inversion de polarité (BUK9D23-40EX) (fig. 7-1).
- [x] Protection d'entrée ajoutée (PowerStage) : Power1.2 → `VBAT_IN` → F1 15 A → Q2 P-MOSFET (D côté fusible,
      S sur VBUS) ; grille par R34 10k → GND, D2 Zener 12 V grille-source (K sur VBUS) ; D3 TVS SMBJ26A VBUS → GND.
- [x] Empreintes protection : Q2 TO-252-2 (symbole local `STM32DRV8316_local:Q_PMOS_GDS_123`, G=1 D=2 S=3),
      D2 BZT52C12 SOD-123, D3 SMBJ18A SMB, D1 SS54 SMC. C1 0402 (avait une empreinte de LED), C39 1206 HV,
      CAN1 JST GH 3 broches.
- [ ] **F1** : empreinte à assigner (`Fuse:Fuseholder_Blade_Mini_Keystone_3568`, fusible lame mini 10 A).
- [ ] D3 dessinée avec un symbole Zener (KiCad n'a pas de TVS unidirectionnelle) : vérifier le sens de la bande
      (cathode = VBUS) sur l'empreinte.
- [x] **Tension d'alimentation : 3S (12,6 V chargé) ou 4S (14,8 V nominal, 16,8 V chargé)** → TPS54302 et AO4406
      (30 V) ne sont plus un point faible.
- [x] **D3 = SMBJ18A** (Vwm 18 V > 16,8 V ; clamp ≤ 29,2 V à Ipp max < 30 V du TPS54302).
- [ ] **R26 : 8,2 kΩ → 6,8 kΩ**. PC0 est une pin FT_a : en mode ADC, VIN max = **4 V** (DS12110 note 5,
      courant injecté positif interdit). Avec 8,2k, 4 V est atteint à VBUS = 26,9 V, sous le clamp max de la TVS (29,2 V).
      Avec 6,8k : pleine échelle 26,1 V, 3,69 V sur PC0 à 29,2 V. fc avec C38 ≈ 270 Hz.
- [ ] Tensions nominales sur VBUS : **35 V suffit** (≥ 2 × 16,8 V) pour C11/C12, C24/C26, C42, C43–C46.


## 🟠 PCB (version 4 couches 65 × 65, 2026-12-06)

**Révision v2 (même jour)** — sauvegarde `STM32DRV8316-backups/4couches_65x65_v2/` :
- Îlot GNDA (x 128,4–136,2, y 85–92,45) : RC des ADC et découplage VDDA rangés dans l'ordre des pins, FB1 et NT1 à cheval sur le bord.
  Aucune piste ni via numérique ne le traverse (zone interdite pendant le routage). Seuls C28/C31 (ADC1, pins 30/32 entre SPI1) restent hors îlot.
- R18/R19/R21/R22 (série SOx) passés en face avant, à gauche de l'îlot ; SOB/SOC entièrement sur F.Cu.
  SOA1 (46 mm) et SOA2 (79 mm) restent longs (F.Cu + B.Cu) vers R17/R20 sous le STM32 — à reprendre à la main si possible.
- In2 en GND sous les pads des DRV (VBUS amené par des « doigts » à gauche de chaque DRV).
- C11 (100 nF) devant C12 au plus près de VIN/GND du TPS54302 ; C43/C45 (10 µF VM) rapprochés ; vias GND ajoutés près des condensateurs.
- Freinage : Q1 décalé, D1 retourné (anode face à Q1), D1 à 8,4 mm du quartz (5,7 avant).
- DRC : 0 erreur, 0 non connecté ; restent 2 micro-segments et 1 via SOA2 « en l'air » (avertissements), sérigraphie.

**Révision v3 (2026-12-07)** — sauvegarde `STM32DRV8316-backups/4couches_65x65_v3/` :
- U7 USBLC6-2SC6 (SOT-23-6, face arrière, (155,2 ; 64,0), juste sous J1) : D+ traverse les pastilles 1→6, D- les pastilles 3→4 ; GND (pin 2) sur un via à 0,9 mm ; VBUS (pin 5) sur USB_VBUS de J1.
- H1 (134,75 ; 66,0), H2 (105,75 ; 83,75), H3 (161,25 ; 111,25) : trous M2.5 isolés (perçage 2,7 mm), zone sans cuivre de Ø 5,2 mm sur F.Cu et B.Cu sous la tête de vis.
- DRC : 0 erreur, 0 non-connecté, parité schéma 0 ; restent les avertissements v2 (2 micro-segments, via SOA2, sérigraphie, U4).
- [ ] Vérifier la référence LCSC de l'USBLC6-2SC6 et son stock au moment de la commande.
- [ ] C39 (blindage USB) : prendre un condensateur ≥ 1 kV.

État : 65 × 65 mm, **4 couches**, composants sur 2 faces, **tout routé**. DRC : 0 erreur, 0 non connecté, parité schéma OK.
Reste des avertissements de sérigraphie et la différence d'empreinte U4 avec la librairie.
Sauvegardes : `STM32DRV8316-backups/4couches_65x65/` (cette version), `6couches_70x70/` et `routage_final/` (version 6 couches 70 × 70).

Changements d'empreintes pour gagner la place : Motor_1/2 en Phoenix MKDS 1/3-3,81 (1727023), R8 en MKDS 1/2-3,81 (1727010),
F1 en fusible CMS Littelfuse NANO² 451/453 10 A. Power1 reste en MKDS 5 mm. C42 reste radial Ø10.

Empilage JLC04161H-7628 (1,6 mm) : F.Cu signaux sensibles + GND (GNDA sur le coin ADC) · In1 GND plein + îlot GNDA (relié par NT1) ·
In2 GND, avec VBUS sous la partie puissance · B.Cu signaux numériques + GND. Pas de plan +3.3V : pistes Supply 0,4 mm.
Classes : Power 1,2 mm, Supply 0,4 mm, Default 0,15 mm, isolement 0,127 mm partout. USB : paire 0,2/0,2 mm.
Entrée : VBAT_IN 2,5 mm et Net-(Q2-D) 2,2 mm sur F.Cu, VBUS 2 mm de Q2 à C42 + 4 vias vers In2.

À vérifier à la main avant commande :
- [ ] Choisir la référence exacte de F1 (NANO² 10 A) : tension DC ≥ 24 V et pouvoir de coupure suffisant sur batterie Li-ion.
- [ ] MKDS 3,81 : vérifier dans la fiche Phoenix le courant par contact et la section 18 AWG (0,82 mm², embout 0,75 mm²).
- [ ] Vue 3D : sens d'entrée des fils des bornes Power1, R8, Motor_1/2 (vers le bord) ; hauteur de C42.
- [ ] Routage Freerouting à relire : boucle du TPS54302 (C12 → VIN/GND, nœud SW), quartz Y1, paire USB (impédance non contrôlée).
- [ ] VBUS : plan In2 en 0,5 oz ; vérifier la section entre Q2 et les DRV pour 2 × 3 A. Sous U2, In2 est en VBUS (pas en GND) :
      la chaleur du pad passe par In1 et B.Cu.
- [ ] Phases moteur : pistes 1,2 mm sur F.Cu seulement (~3 A en 1 oz, +20 °C).
- [ ] Vias dans des pads (SW_BK vers R_BK1/R_BK2) : acceptable en refusion, gênant au fer.
- [ ] Trous de fixation : aucun.
- [ ] Règles fabricant JLC 4 couches : via 0,4–0,45/0,2 mm, piste/isolement min 0,1/0,127 mm ; lancer leur DFM.
- [ ] Sérigraphie : références des passifs masquées (visibles sur F.Fab), à réafficher si tu soudes à la main.

## 🟠 Valeurs des composants (audit complet 2026-12-06)

Conformes aux datasheets :
- **TPS54302** : L1 6,8 µH, 2×22 µF, 100k/22,1k → 3,29 V, C16 47 pF, R3 49,9 Ω, C13 100 nF, C11/C12
  (tableau 2 et figure 15). R1/R2 511k/105k → UVLO 6,74 V / 5,83 V (exemple TI).
- **DRV8316** : CP 1 µF/16 V (C25/C27), CFLY 47 nF (C24/C26), buck 22 Ω + 22 µF (mode résistance, 40 mA max),
  filtre CSA 330 Ω / 22 pF (valeur recommandée par TI, §9.2.1.1.6).
- **ICM-45686** : 100 nF sur VDD et sur VDDIO (tableau 11).
- **STM32H743** (figure 15, tableau 15, figures 40/41) :
  - VCAP 2×2,2 µF (ESR < 100 mΩ) ;
  - VDD 5 pins → 5×100 nF + 4,7 µF (+ C40 en plus) ;
  - VDDA/VREF+ 1 µF + 100 nF (C8/C7 et C34/C35) ; NRST 100 nF ;
  - en LQFP100, VDDLDO et VDD33USB sont reliés à VDD en interne : pas de condensateur en plus ;
  - VBAT sur VDD : correct sans pile de sauvegarde.
- **ADC** : 330 Ω en série → temps d'échantillonnage minimal 124–178 ns en 12 bits (tableau 175). OK.
- **Divers** : pont VBUS 47k/4,7k (pleine échelle 36,3 V) + C38 100 nF (fc ≈ 370 Hz), Q1 R9 33 Ω / R10 10k
  (AO4406 : RDS(on) < 26 mΩ à VGS = 2,5 V, donc 3,3 V suffit), CAN R7 120 Ω, C23 100 nF sur VCC de U6.
- **Pull-ups / pull-downs** : BOOT0 R29 10k ↓, FDCAN_EN R27 10k ↓ (SN65HVD234 : 1–10 kΩ conseillé),
  DRVOFF R13/R16 10k ↑ (sorties coupées par défaut), UART RX R23/R28 10k ↑, UART7_TX R24 10k ↑,
  INT1 IMU R33 10k ↑, nFAULT R11/R14 10k ↑.
- **USB** : CC1/CC2 R31/R32 5,1 kΩ (Rd de la norme USB-C), blindage R30 1 MΩ // C39 47 nF.

À corriger :
- [x] **C19/C20 (AVDD)** = 1 µF ; prendre X7R 0603 ≥ 10 V (capacité effective ≥ 0,7 µF à 3,3 V).
- [x] **C17/C18 (VREF/ILIM)** = 100 nF, masse sur GNDA.
- [x] C7/C8 et C34/C35 (VDDA/VREF+ du STM32) sur GNDA.
- [x] **Découplage VM** : C43–C46 (10 µF + 100 nF par driver), C11/C12 pour le TPS54302, C42 470 µF en entrée.
- [ ] **C24/C26 (CFLY 47 nF)** et C11/C12 : tension nominale ≥ 2× VM (35 V).
- [x] Filtre CSA : C28–C33 côté ADC (labels SOx/ADC échangés de part et d'autre de R17–R22), masse GNDA.
      Au routage : placer C28–C33 près du STM32.
- [x] NSLEEP R12/R15 en pull-down : drivers en veille jusqu'à l'init firmware.
- [ ] **C39 (blindage USB)** : choisir une tension nominale élevée (≥ 100 V, idéalement 1–2 kV pour l'ESD).
- [ ] **R8 3,5 Ω / 25 W** : à 16,8 V → 4,8 A et ~81 W en crête ⇒ rapport cyclique moyen ≤ 30 % pour rester
      sous 25 W. À limiter en firmware (PWM BREAK). Probablement une résistance déportée hors carte.
- [ ] **R7 120 Ω** : TI (§ application) conseille de dimensionner la puissance pour un court-circuit
      d'alimentation sur le bus ; 0,25 W (1206) mini si une alimentation passe dans le même faisceau.
- [ ] **Buck interne du DRV8316 inutilisé** (FB_BK ne sert à rien d'autre que C_BK) : le désactiver en
      firmware (BUCK_DIS = 1) pour réduire la consommation et le bruit.
- [ ] **nFAULT pull-up** 10 kΩ (R11/R14) : TI recommande 5,1 kΩ. 10 kΩ fonctionne, 4,7–5,1 kΩ conseillé.
      Doit être > 2,2 V à la mise sous tension (sinon mode test) → le rail 3,3 V doit être stable avant le DRV.
- [ ] **Y1** : pas de fréquence ni de CL. C36/C37 = 12 pF ⇒ CL ≈ 9 pF (C = 2·(CL − ~3 pF parasites)).
      HSE 4–48 MHz, gm critique du quartz ≤ 1,5 mA/V (tableau 34). Choisir le quartz
      (ex. 25 MHz, CL 8–9 pF) et recalculer (AN2867).
- [ ] **FB1** : valeur générique → ex. 600 Ω @ 100 MHz, DCR faible (BLM18PG601SN1).
- [ ] **D1** : valeur générique → Schottky ≥ 30 V, courant ≥ courant de freinage (~5 A crête à 16,8 V).
- [ ] **L1** : choisir le courant de saturation > I_charge + ondulation (≈ 0,9 A crête de ripple à 28 V d'entrée).
- [ ] **C14/C15** : 22 µF ≥ 10 V X7R (perte de capacité avec la tension DC).
- [ ] **ICM-45686 RESV (pin 7) à GND** : autorisé, mais mettre `pads_pin7_pe_trim_d2a = 0` en firmware
      (sinon le pull-up interne débite dans la masse).
- [x] **R6 (Rs) 10 kΩ conservé** : délai de boucle max 190 ns (135 ns à Rs = 0), 1 Mbit/s OK ;
      coûte ~11 m de longueur de bus max. Seul 100 kΩ (1000 ns) empêcherait 1 Mbit/s.

## 🟢 Améliorations

- [ ] Routage : C17/C18 près des pins VREF des DRV, C7/C8 et C34/C35 près du MCU.
- [ ] nFAULT aussi vers TIM1_BKIN (PE15) / TIM8_BKIN pour coupure PWM matérielle.
- [x] nSLEEP en pull-down. DRVOFF en pull-up : OK.
- [ ] INLx tirés à 3,3 V ⇒ mode 3x PWM à configurer en SPI. Optionnel : router INL vers TIM1_CHxN
      (PE8/PE10/PE12 — PE8 est pris par UART7_TX) pour pouvoir mettre une phase en Hi-Z.
- [ ] Freinage : R8 3,5 Ω @ 16,8 V ≈ 4,8 A / 81 W crête (résistance déportée ?) ; D1 dimensionnée pour ce courant.
- [ ] CAN : 2ᵉ connecteur pour le chaînage, TVS au connecteur (type PESD2CAN — la datasheet §13.1 dit que
      la protection interne ne suffit pas en environnement industriel), terminaison séparée optionnelle
      (2×60 Ω + 4,7 nF, figure 41). SN65HVD234 limité à 1 Mbit/s (pas de CAN FD rapide).
- [ ] CAN : pull-up 10 kΩ sur `FDCAN1_TX` (pin D) pour garder l'état récessif pendant le reset du STM32
      (pin en haute impédance) ; la datasheet recommande 1–10 kΩ externes car les biais internes sont faibles.
- [ ] CAN : la datasheet prévoit découplage + condensateur de bulk sur VCC (C2/C3 de la figure 41) ;
      actuellement seul C23 100 nF → ajouter ~1–4,7 µF.
- [ ] Firmware : après `FDCAN_ENABLE` = 1, attendre ≥ 1,5 µs (sortie de veille) avant d'émettre.
- [ ] USB : protection ESD (type USBLC6-2).
- [ ] LED d'état (PA8–PA10 ?). Pas de SWO (PB3 utilisé par TIM2).
- [x] Symboles DRV8316 (SPI) et AO4406 : types de pins corrigés (librairie projet `DRV8316CRRGFR` ajoutée à la sym-lib-table).

## Pins MCU libres

PA4, PB0, PB1, PB11, PC1, PC5, PC9, PC12–PC15, PD2, PE0, PE1, PE3, PE4, PE7, PE10, PE12, PE14, PE15.

## Révision v4 (2026-12-09)
- D1 SS54 passée en SMA (fait dans le schéma par Pierre), zones re-remplies.
- D3 : description corrigée → SMBJ18A, batterie 3S/4S (16,8 V max).
- LED de présence D4 (verte 0805) + R35 470 Ω sur +3.3V (~1 mA).
- LED de statut D5 (rouge 0805) + R36 680 Ω sur **PB1 (TIM3_CH4, label LED_STATUS)**, ~2 mA, active à l'état haut.
- Points de test IMU sur la face B, grille 2×3 au pas de 2,54 mm à gauche de U4 :
  TP1 SCK (U4.13), TP2 CS (U4.12), TP3 MISO (U4.1), TP4 MOSI (U4.14), TP5 INT1 (U4.4), TP6 GND. Hors BOM/CPL.
- Sérigraphie : chaque composant porte « Réf Valeur » (0,8 mm). 19 composants trop serrés ont leur étiquette sur la face opposée,
  derrière eux : R3 R4 R5 L1 FB1 NT1 C12 C14 C16 C18 C23 C24 C25 C26 C30 C33 C_BK1 CAN1 Power1.
- [ ] Firmware : configurer PB1 en sortie (ou TIM3_CH4 PWM) pour la LED de statut.
- [ ] Relire la sérigraphie en 3D avant commande.

## Révision v5 (2026-12-10) — 6 couches, 65 × 72 mm
- Carte agrandie à 65 × 72 mm : bande de 7 mm insérée à y = 107,8 (borniers moteurs, UART4/5 et H3 descendus de 7 mm), routage existant conservé.
- Empilage 6 couches 1,6 mm : F sig / In1 GND (+ îlot GNDA) / In2 signaux / In3 +3.3V + VBUS (+ îlot GNDA) / In4 GND / B sig.
  À la commande JLC : choisir l'empilage 6 couches standard (l'impédance USB n'est pas critique en Full-Speed).
- Découplage MCU : vias de plan +3.3V au ras des pins 6, 27, 75, 100 et des pads de C1–C5/C40, via GND collé au pad GND de chaque
  condensateur (connexion pleine, sans thermal). NRST, SPI1_SCK, DRVOFF1/2, TIM8_CH1/CH2 re-routés (dont In2).
  Reste : pin 11 à 3,4 mm de son via (coincée par les pistes du quartz), C3 à 2,0 mm.
- Power1 : bornier Phoenix MKDS 1/2-3,81 (pas 3,81 mm, comme R8 et les moteurs). Pad VBAT inchangé.
- [ ] Vérifier le courant admissible du bornier 3,81 mm (fiche Phoenix) face au fusible de 10 A.
- [ ] Relire en 3D avant commande.

## Révision v6 (2026-12-11) — 4 trous M2 aux coins
- 4 trous M2 (MountingHole_2.2mm_M2_Pad_Via, anneau relié à GND) à 3 mm des bords : (103,53) (162,53) (103,119) (162,119). H4 ajouté au schéma.
- J1 USB-C tourné : prise vers le bord droit. U7 (ESD), C39, R30 replacés au verso près de J1.
- Colonne de droite (CAN1, CAN_END1, SPI3, SPI4, SWD1, R7, R24/R27/R28) descendue de 5,1 mm.
- Power1 descendu de 3,1 mm, R8 de 1,5 mm (piste VBAT_IN refaite en 2,5 mm). Motor_1 décalé de 3,3 mm à droite (phases refaites en 1,2 mm).
- Re-routés (Freerouting) : USB, CC1/CC2, SPI3, SPI4, SWD, NRST, CAN, UART4_RX, UART7_TX, NFAULT2, NSLEEP1, SPI1_CS, SOA2, TIM1_CH3.
- [ ] Vérifier le passage du câble USB-C sur le côté droit dans le châssis (surplomb ~15–20 mm).
- [ ] Nouveaux entraxes de fixation : 59 × 66 mm.

## Révision v6.1 (2026-12-11)
- TIM8_CH2 (In2) ne passe plus au-dessus du coin de l'îlot GNDA : contournement à ≥ 0,5 mm (30,4 mm au lieu de 29,3).
- C40 (100 nF, pin 100) rapproché : 1,1 mm de la pin au lieu de 4,2 mm, vias plan +3.3V et GND à 0,7–0,9 mm.
- Flux de routage : la zone interdite de l'îlot GNDA couvre désormais F.Cu ET In2, avec 0,5 mm de marge.

## Révision v6.2 (2026-12-11)
- Power1 aligné sur R8 (même x, 104,56 ; les deux borniers contre le bord gauche).
- Bornier 3,81 mm validé face au fusible 10 A : IEC 13,5–17,5 A, UL 10 A ; câbler en 1,5 mm² (AWG 16). Si JLC monte un équivalent LCSC (KF128/DG128), vérifier sa cote (souvent 8–10 A).

## Révision v6.3 (2026-12-11)
- TP7 (+3V3) et TP8 (IMU pin 9 INT2/FSYNC/CLKIN, net IMU_INT2) ajoutés au verso, x = 154,91 (y 103,29 / 100,75), à droite de la grille TP1–TP6.
- Pin 9 de U4 : sortie par un via hors du boîtier (153,9 ; 100,8), plus de symbole « non connecté ».
- [ ] Premier démarrage : vérifier sur TP8 que la pin 9 ne pilote rien (état par défaut), puis ne jamais activer INT2 en sortie.
- [ ] Contrôle à l'ohmmètre avant mise sous tension : TP7–TP6 (pas de court +3V3/GND), TP1–TP2, TP1–TP4, TP3–TP4, TP5–TP7.

## Révision v6.4 (2026-12-11)
- TP9 (SOA1, U2), TP10 (SOA2, U3), TP11 (GND) au verso en rangée à y = 96,7 (x 139,5 / 142,04 / 144,58), à côté de R17/R20.
  Mesure avant le filtre RC ; sonde avec ressort de masse sur TP11 (pas de point de test sur GNDA, volontairement).

## Révision v6.5 (2026-12-11)
- Points de test du bus SPI2 des DRV8316, au verso, chacun à 1 mm d'un via existant (aucun re-routage) :
  TP12 SCK (110,0 ; 92,5) · TP13 MOSI (126,8 ; 89,2) · TP14 MISO (123,5 ; 105,9) · TP15 CS1 (142,9 ; 76,9) · TP16 CS2 (127,6 ; 81,6).
- NFAULT1 / NFAULT2 : pas de point de test (état lu par le MCU, cause dans les registres SPI). À l'oscilloscope, piquer
  le pad côté NFAULT de R14 (114,55 ; 98,25) et de R11 (130,55 ; 98,25), au verso ; masse sur TP11.

## Révision v6.6 (2026-12-12)
- Textes « réf + valeur » des condensateurs (C*) déplacés de F/B.Silkscreen vers User.Comments (texte du verso remis à l'endroit). Ne plus relancer silk8.py.

## Révision v6.7 (2026-12-12)
- Suppression des 142 textes « réf + valeur » ajoutés par silk8.py ; à leur place, le champ Value de chaque composant est affiché
  (même position, calque, taille ; condensateurs sur User.Comments). Les références restent masquées. Ne plus relancer silk8.py.

## Révision v6.8 (2026-12-12)
- Champ Value masqué sur les connecteurs, boutons, circuits intégrés et le quartz Y1 ; affiché sur les passifs/discrets (R, C, L, D, Q, FB, F, TP, H, NT, R_BK, C_BK).

## Révision v6.9 (2026-12-12)
- Champs Value replacés automatiquement à côté de chaque composant, sur sa face, en 0,8 mm (script val19.py copié dans la sauvegarde v6_9_values_place).
  Affichés partout sauf connecteurs et trous de fixation : 113/123. Sans place (masqués) : C24, C26, C30, C34, C46, FB1, NT1, R3, R4, R5.
  Les condensateurs repassent de User.Comments à la sérigraphie.

## Révision v7.0 (2026-12-12) — suite à la revue complète
- Alimentation VM des DRV renforcée (avant : 1 via 0,4 mm + piste 0,4 mm par driver) :
  - U2 : barre 1,1 mm sur les pins 9–11 → C44 ; vias VBUS 0,8/0,4 en (106,25 ; 98,95) et (105,25 ; 98,95) + via existant dans C44 ;
    C43 (10 µF) relié directement à VM en 0,8 mm (via C43 existant). Retour GND de C44 : via GND dédié (104,95 ; 96,6)
    au lieu de la piste 0,15 mm vers la pin 12.
  - U3 : barre 1,1 mm pins 9–11 → C46 ; vias VBUS en (121,79 ; 100,76) et (117,7 ; 97,75) + via existant (120,94 ; 98,56).
- Valeurs avec tension (condensateurs qui voient VBUS) : C11/C44/C46 = 100n50, C12/C43/C45 = 10u50, C24/C26 = 47n50 (suffixe 50 = 50 V, v7.1).
  C42 (470 µF) : ≥ 35 V suffit.
- Reste de la revue (non bloquant) : F1 en version temporisée (453) ; boucle d'entrée TPS54302 ; quartz 10 mm / 2 vias ;
  firmware : SPI2 ≤ 10 MHz, PWM_MODE = 3x avant DRVOFF bas, horloges USB 48 MHz / ADC ≤ 50 MHz, frein si VBUS > 18 V.

## Révision v7.3 (2026-12-12) — connecteur d'extension I2C1
- R8 renommé RBrake dans le schéma (parité schéma/PCB revenue à 0).
- Nouveau connecteur I2C1 (JST GH 4 broches vertical, recto, ≈ (136,75 ; 109), au-dessus d'UART5) : 1 GND, 2 +3V3, 3 PB6, 4 PB7.
  - PB6 = I2C1_SCL / TIM4_CH1 / USART1_TX ; PB7 = I2C1_SDA / TIM4_CH2 / USART1_RX (TIM4 CH1+CH2 = mode encodeur possible ; broches FT 5 V).
  - Pull-ups R37/R38 4,7k vers +3V3 (0402, recto) : à ne pas souder si usage PWM pur.
  - PB6/PB7 routées par Freerouting (0,15 mm, F.Cu/In2/B.Cu), tout le reste verrouillé ; ajouts parasites de Freerouting sur d'autres nets supprimés.
  - Valeur de D5 (« LED rouge ») pivotée à 90° pour libérer la place.
- DRC : 0 erreur, 0 non-connecté, parité 0 ; ERC : VCAP seul. Sauvegarde STM32DRV8316-backups/v7_3_I2C1.
