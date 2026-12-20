# PDrive — Lot A « prêt pour le jour J » — plan d'implémentation

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** à la réception des cartes, flasher un firmware qui démarre, répond en USB et en CAN avec le protocole PDrive,
configure les deux DRV8316, lit la tension batterie et les deux codeurs MT6835 — et un outil PC pour lui parler.

**Architecture:** projet STM32CubeIDE généré par CubeMX (en ligne de commande) depuis `PDriveFirmware.ioc` ; tout le code
à nous vit dans `App/`, appelé depuis les blocs `USER CODE` de CubeMX. Les modules testables (pilotes, logique de
supervision, protocole) sont en C portable sans HAL, testés sur PC ; seule une fine couche `App/board/` touche la HAL.

**Tech Stack:** STM32H743VI, STM32CubeMX 6.15 et FW_H7 V1.12.1 (fournis avec CubeIDE 1.19), FreeRTOS (CMSIS-RTOS v2),
HAL, USB Device CDC, FDCAN ; tests PC : `make CC="zig cc"` ; outil PC : Python ≥ 3.9 + pyserial (+ python-can facultatif).

**Spec:** `STM32/PDriveFirmware/PLAN.md` (architecture, étapes 0–2) et `STM32/PDriveFirmware/docs/CAN_PROTOCOL.md` (protocole v2, paramètres).

## Global Constraints

- MCU **STM32H743VI** (révision V, 480 MHz en VOS0), quartz **HSE 16 MHz**.
- Firmware limité à la **banque 1 : `0x08000000`, 1024 Ko** ; banque 2 secteurs 0–1 (`0x08100000`, `0x08120000`) réservés au stockage.
- Code à nous : `STM32/PDriveFirmware/App/` uniquement. Dans `Core/`, seulement entre `/* USER CODE BEGIN … */` et `/* USER CODE END … */`.
- Modules portables (`App/protocol`, `App/config`, `App/drivers`, `App/app`) : C11, aucun `#include` HAL, compilent sans avertissement
  avec `-Wall -Wextra -Werror -Wshadow -Wconversion -Wno-sign-conversion` (PC) et en Cortex-M7 (`-mcpu=cortex-m7 -mfpu=fpv5-d16 -mfloat-abi=hard`).
- Protocole **version 2** (`PD_PROTO_VERSION`) inchangé ; base de nœud 1–61, défaut `0x10`.
- Commentaires et docs en français, comme le reste du projet.
- `make` : `N:/ST/STM32CubeIDE_1.19.0/STM32CubeIDE/plugins/com.st.stm32cube.ide.mcu.externaltools.make.win32_*/tools/bin/make.exe`.

## Review Focus

1. **Le CRC du MT6835 ne correspond pas à notre calcul sur la vraie puce** → toutes les lectures seraient rejetées et l'axe
   en défaut. Le pilote compte les erreurs séparément et `mt6835_parse_burst_angle` renvoie l'angle brut même en cas de CRC faux
   (statut `MT6835_E_CRC`) pour pouvoir diagnostiquer. Test : Task 3 `test_mt6835_crc_error_keeps_raw_angle`.
2. **DRV8316 qui ne répond pas** (VM absent, MISO flottant → `0xFFFF` ou `0x0000`) → la configuration doit échouer proprement,
   sans rester bloquée, et la carte signaler le défaut. Test : Task 2 `test_drv8316_no_response`.
3. **Carte alimentée seulement par l'USB** (VBUS ≈ 0 V) → la carte reste en défaut « sous-tension » sans planter ; tout passage
   en boucle fermée refusé. Test : Task 4 `test_supervisor_usb_only_power`.
4. **Bus CAN sans autre nœud** (aucun acquittement, FIFO d'émission pleine) → `send()` ne doit jamais bloquer la tâche ;
   les trames perdues sont comptées. Test : Task 4 `test_proto_send_failure_never_blocks`.
5. **Terminal série qui envoie du texte / paquets coupés en morceaux sur l'USB** → le décodeur ignore et se recale ;
   deux trames dans un même bloc USB sont toutes deux décodées. Test : Task 5 `test_two_frames_in_one_chunk` (Python) —
   le décodeur C est déjà couvert par `test_pd_link_detects_errors_and_resyncs`.

---

### Task 1: Projet CubeMX réglé, génération reproductible, compilation sans IDE

**Files:**
- Modify: `STM32/PDriveFirmware/PDriveFirmware.ioc`
- Create: `STM32/PDriveFirmware/tools/cubemx_generate.py`, `STM32/PDriveFirmware/tools/build.py`
- Create (généré) : `STM32/PDriveFirmware/Core/`, `Drivers/`, `Middlewares/`, `USB_DEVICE/`, `.project`, `.cproject`, `*.ld`
- Modify: `STM32/PDriveFirmware/STM32H743VITX_FLASH.ld` (après génération), `STM32/PDriveFirmware/PLAN.md`, `.gitignore` (`Debug/`, `Release/`)

**Interfaces:**
- Produces: `MX_*_Init()` générés ; handles `hspi1..4`, `htim1`, `htim3`, `htim8`, `hadc1..3`, `hfdcan1`, `huart7` ;
  `tools/cubemx_generate.py` et `tools/build.py` (code de sortie 0 = OK), utilisés par toutes les tâches suivantes.

Réglages du `.ioc` (le reste par défaut) :

| Bloc | Réglage |
|---|---|
| Projet | `ProjectManager.TargetToolchain=STM32CubeIDE`, nom `PDriveFirmware`, un fichier `.c/.h` par périphérique, HAL (pas de LL) |
| RCC | HSE cristal 16 MHz ; PLL1 : M=4, N=240, P=2 (SYSCLK 480 MHz), Q=12 (80 MHz), R=2 ; VOS0 ; AHB /2 (240 MHz), APB1–4 /2 (120 MHz) ; PLL2 : M=4, N=100, P=8 → 50 MHz pour les ADC ; USB : HSI48 + CRS (source SOF USB) |
| SYS | timebase HAL = **TIM6** (SysTick réservé à FreeRTOS) ; debug Serial Wire |
| FREERTOS | CMSIS_V2, heap_4, 32 Ko de tas, tick 1000 Hz, `configMAX_SYSCALL_INTERRUPT_PRIORITY` = 5 ; aucune tâche définie dans CubeMX hormis `defaultTask` (vide) |
| TIM1, TIM8 | PWM CH1–3, centré mode 1, ARR = 6000 (20 kHz), sorties à 0 ; TRGO = OC4REF, CH4 « PWM generation No Output », CCR4 = 5999 ; **en phase** (même instant d'échantillonnage) |
| ADC1/2/3 | 12 bits, horloge asynchrone PLL2P /2 = 25 MHz ; groupe injecté, déclenchement externe **TIM1_TRGO**, front montant ; rang 1 = phase du moteur 1, rang 2 = phase du moteur 2 (ADC1 : INP3, INP4 ; ADC2 : INP14, INP15 ; ADC3 : INP0, INP1) ; échantillonnage 8,5 cycles ; ADC3 groupe régulier : INP10 (VBUS), logiciel, 64,5 cycles. Interruption ADC : priorité **1** (au-dessus de FreeRTOS) — désactivée en lot A |
| SPI2 | maître, 16 bits, **mode 1** (CPOL 0, CPHA 1), ≤ 10 MHz, NSS logiciel (DRV8316) |
| SPI3, SPI4 | maître, 8 bits, **mode 3** (CPOL 1, CPHA 1), ≤ 10 MHz, NSS logiciel (MT6835) |
| SPI1 | maître, 8 bits, mode 3, ≤ 10 MHz (IMU, utilisé plus tard) |
| FDCAN1 | classique, horloge PLL1Q 80 MHz, prescaler 1, NTSEG1 63, NTSEG2 16, SJW 16 → **1 Mbit/s**, point d'échantillonnage 80 % ; IT0 : RX FIFO0 ; priorité 6 |
| USB_OTG_FS | Device only, VBUS sensing désactivé ; middleware USB_DEVICE classe **CDC** ; priorité 7 |
| UART7 | TX seul, 921600 8N1 (debug) |
| TIM3 | CH2 PWM 20 kHz, rapport cyclique 0 (frein R8, inactif) |
| GPIO | sorties à l'état initial : `NSLEEP1/2` = 0, `DRVOFF1/2` = 1, `FDCAN_ENABLE` = 0, tous les `SPIx_CS` = 1 ; **ajouter** `PB1` sortie `LED_STATUS` = 0 ; label `NSLEEP1` sur PD14 ; entrées `NFAULT1/2` |
| À retirer | TIM2 (PA15/PB3), TIM5 (PA0/PA1), PA8/PA9/PA10 : non câblés sur la carte |

- [ ] **Step 1: Écrire `tools/cubemx_generate.py`** — trouve `java.exe` (`plugins/com.st.stm32cube.ide.jre.win64_*/jre/bin`) et
  `STM32CubeMX.jar` (`plugins/com.st.stm32cube.common.mx_*`) sous `N:/ST/STM32CubeIDE_1.19.0` (surchargeable par `--cubeide`),
  écrit le script `config load <ioc>` / `project generate` / `exit` et lance `java -jar STM32CubeMX.jar -q <script>`.
  Échec (code ≠ 0) si la sortie ne contient pas `OK` ou contient `[ERROR]`.
- [ ] **Step 2: Écrire `tools/build.py`** — compilation sans IDE :
  `stm32cubeidec.exe --launcher.suppressErrors -nosplash -application org.eclipse.cdt.managedbuilder.core.headlessbuild -data <espace temporaire> -import <projet> -build PDriveFirmware/Debug`,
  puis affiche `arm-none-eabi-size Debug/PDriveFirmware.elf`. Échec si le journal contient ` error` ou si l'ELF manque.
- [ ] **Step 3: Régler le `.ioc`** selon le tableau (édition du fichier texte, puis vérifiée par CubeMX à l'étape suivante).
- [ ] **Step 4: Générer** — Run: `python STM32/PDriveFirmware/tools/cubemx_generate.py` — Expected: `OK`, présence de `.cproject` et `USB_DEVICE/`.
- [ ] **Step 5: Réserver la banque 2** — dans `STM32H743VITX_FLASH.ld` : `FLASH (rx) : ORIGIN = 0x08000000, LENGTH = 1024K`.
  Vérifier qu'une seconde génération ne l'écrase pas (relancer Step 4, `grep "LENGTH = 1024K"`).
- [ ] **Step 6: Vérifier le brochage** — Run: `python Board/_tools/ioc_pinout.py STM32/PDriveFirmware/PDriveFirmware.ioc Board/STM32DRV8316/STM32DRV8316/STM32DRV8316.kicad_sch -o <tmp>/check.md --check`
  — Expected: code 0, 0 « non câblé », 0 « hors .ioc ».
- [ ] **Step 7: Compiler** — Run: `python STM32/PDriveFirmware/tools/build.py` — Expected: code 0, `text` < 1 048 576.
- [ ] **Step 8: Noter dans `PLAN.md`** (tableau des choix) : TIM1 et TIM8 **en phase**, un seul déclenchement ADC pour les deux
  moteurs (remplace « décalés d'une demi-période » : les ADC1/2/3 n'ont qu'un déclencheur injecté chacun).
- [ ] **Step 9: Commit** — `feat(pdrive): generate the CubeMX project with clocks, FreeRTOS and peripherals`

### Task 2: Pilote DRV8316 (portable, testé sur PC)

**Files:**
- Create: `STM32/PDriveFirmware/App/drivers/drv8316.h`, `drv8316.c`
- Test: `STM32/PDriveFirmware/tests/host/test_drv8316.c` ; Modify: `tests/host/Makefile`, `tests/host/test_main.c`

**Interfaces:**
- Produces:
  - `typedef bool (*drv8316_xfer_fn)(void *ctx, uint16_t tx, uint16_t *rx);` (une trame 16 bits, CS géré par l'appelant)
  - `typedef struct { drv8316_xfer_fn xfer; void *ctx; uint8_t last_stat; uint32_t spi_errors; } drv8316_t;`
  - `uint16_t drv8316_frame(bool read, uint8_t addr, uint8_t data);`
  - `bool drv8316_read(drv8316_t *d, uint8_t addr, uint8_t *val);` / `bool drv8316_write(drv8316_t *d, uint8_t addr, uint8_t val);`
  - `typedef struct { uint8_t csa_gain; uint8_t slew; bool ovp_22v; } drv8316_config_t;`
  - `typedef enum { DRV8316_OK, DRV8316_E_SPI, DRV8316_E_NO_RESPONSE, DRV8316_E_VERIFY } drv8316_result_t;`
  - `drv8316_result_t drv8316_configure(drv8316_t *d, const drv8316_config_t *cfg);`
  - `typedef struct { uint8_t ic_status, status1, status2; } drv8316_faults_t;` ; `drv8316_result_t drv8316_read_faults(drv8316_t *d, drv8316_faults_t *out);`
  - `bool drv8316_clear_faults(drv8316_t *d);`
  - Constantes : registres `DRV8316_REG_IC_STATUS 0x00`, `STATUS1 0x01`, `STATUS2 0x02`, `CTRL1 0x03` … `CTRL6 0x08` ;
    bits `IC_STATUS` : `FAULT 0x01`, `OT 0x02`, `OVP 0x04`, `NPOR 0x08`, `OCP 0x10`, `SPI_FLT 0x20`, `BK_FLT 0x40`.

Valeurs fixées par la datasheet (SLVSH07, §8.5.1.1 et §8.6) : trame = `R/W`(bit 15, 1 = lecture) · adresse 6 bits (14–9) ·
parité paire sur les 16 bits (bit 8) · données (7–0) ; réponse = état 8 bits · données 8 bits.
Configuration, dans l'ordre : `CTRL1 ← 0x03` (déverrouille) ; `CTRL2` lecture-modification-écriture : `SDO_MODE`=1, `SLEW`=cfg.slew,
`PWM_MODE`=2 (3×PWM : INLx tirées au 3,3 V), bits 7–6 conservés ; `CTRL3` RMW : `OVP_SEL`=cfg.ovp_22v, `OVP_EN`=1 ;
`CTRL5` RMW : `CSA_GAIN`=cfg.csa_gain, `EN_ASR`=`EN_AAR`=0 ; `CTRL6` RMW : `BUCK_DIS`=1 ; relire CTRL2/3/5/6 et comparer ;
`CTRL1 ← 0x06` (verrouille).

- [ ] **Step 1: Écrire les tests** avec un faux DRV (tableau de 9 registres, applique écritures/lectures, refuse une parité impaire) :

```c
void test_drv8316_frame_parity(void) {
    TEST_ASSERT(drv8316_frame(true, 0x00, 0x00) == 0x8100);   /* lecture IC_STATUS */
    TEST_ASSERT(drv8316_frame(false, 0x03, 0x03) == 0x0603);  /* déverrouillage */
    TEST_ASSERT(drv8316_frame(false, 0x03, 0x06) == 0x0606);  /* verrouillage */
    TEST_ASSERT(drv8316_frame(true, 0x07, 0x00) == 0x8E00);   /* lecture CTRL5 */
}
void test_drv8316_configure(void);       /* cfg {csa 1, slew 2, ovp_22v} → CTRL2 = 0x74, CTRL5 & 0x03 = 1, CTRL3 & 0x0C = 0x0C, CTRL6 & 0x01 = 1, dernière écriture = 0x0606 */
void test_drv8316_configure_keeps_reserved_bits(void); /* CTRL3 bit 6 (réservé, reset 1) toujours à 1 après configure */
void test_drv8316_verify_failure(void);  /* faux DRV qui ignore l'écriture de CTRL5 → DRV8316_E_VERIFY */
void test_drv8316_no_response(void);     /* xfer renvoie 0xFFFF puis 0x0000 à chaque trame → DRV8316_E_NO_RESPONSE, < 20 trames envoyées */
void test_drv8316_read_faults(void);     /* IC_STATUS = 0x11 → faults.ic_status == 0x11 (FAULT|OCP) */
void test_drv8316_clear_faults(void);    /* écrit CTRL2 avec CLR_FLT = 1 en conservant les autres bits */
```

- [ ] **Step 2: Lancer** — Run: `make CC="zig cc"` dans `tests/host` — Expected: échec de compilation (`drv8316.h` introuvable).
- [ ] **Step 3: Implémenter `App/drivers/drv8316.c`** — `NO_RESPONSE` : relecture de `CTRL2` (reset `0x60`, bits 7–6 = `01`) ;
  une valeur `0xFF` ou `0x00` à la première lecture signifie « pas de DRV » et arrête la configuration.
- [ ] **Step 4: Lancer** — Expected: `SUMMARY 38/38 PASS` (31 existants + 7). Compiler aussi pour Cortex-M7 (commande des Global Constraints).
- [ ] **Step 5: Commit** — `feat(pdrive): add a HAL-free DRV8316 SPI driver`

### Task 3: Pilote MT6835 (portable, testé sur PC)

**Files:**
- Create: `STM32/PDriveFirmware/App/drivers/mt6835.h`, `mt6835.c`
- Test: `STM32/PDriveFirmware/tests/host/test_mt6835.c` ; Modify: `Makefile`, `test_main.c`

**Interfaces:**
- Produces:
  - `typedef bool (*mt6835_xfer_fn)(void *ctx, const uint8_t *tx, uint8_t *rx, size_t n);` (CS géré par l'appelant)
  - `typedef struct { mt6835_xfer_fn xfer; void *ctx; uint32_t angle; uint8_t status; uint32_t crc_errors; uint32_t consecutive_errors; uint32_t max_consecutive_errors; bool fault; } mt6835_t;`
  - `typedef enum { MT6835_OK, MT6835_E_SPI, MT6835_E_CRC, MT6835_E_STATUS } mt6835_result_t;`
  - `uint8_t mt6835_crc8(const uint8_t *d, size_t n);`
  - `void mt6835_build_burst_angle(uint8_t tx[6]);`
  - `mt6835_result_t mt6835_parse_burst_angle(mt6835_t *m, const uint8_t rx[6], uint32_t *angle21);` (séparé de l'échange pour le DMA du lot B)
  - `mt6835_result_t mt6835_read_angle(mt6835_t *m, uint32_t *angle21);`
  - `bool mt6835_read_reg(mt6835_t *m, uint16_t addr, uint8_t *val);`
  - `float mt6835_angle_to_turns(uint32_t angle21);` (angle / 2²¹)

Valeurs (datasheet MT6835, absente du dépôt — disposition des bits confirmée par `ESP32FOC/src/mt6835.cpp`) :
commande 4 bits + adresse 12 bits ; lecture registre `0x3`, lecture en rafale de l'angle `0xA` à l'adresse `0x003`.
Rafale : `tx = {0xA0, 0x03, 0, 0, 0, 0}` ; `rx[2]` = ANGLE[20:13], `rx[3]` = ANGLE[12:5], `rx[4]` = ANGLE[4:0]<<3 | STATUS[2:0],
`rx[5]` = CRC-8 (polynôme `0x07`, init `0x00`) sur `rx[2..4]`. STATUS : bit 0 survitesse, bit 1 champ magnétique faible, bit 2 sous-tension.
`max_consecutive_errors` défaut 3 (paramètre `encoder_max_errors` en phase 2).

- [ ] **Step 1: Écrire les tests** :

```c
void test_mt6835_crc8_check_value(void) { const uint8_t s[] = "123456789"; TEST_ASSERT(mt6835_crc8(s, 9) == 0xF4); }
void test_mt6835_burst_frame(void);       /* tx == {0xA0,0x03,0,0,0,0} */
void test_mt6835_parse_angle(void);       /* angle 0x155555, status 0 : rx[2..4] = {0xAA,0xAA,0xA8}, rx[5] = crc8 → OK, angle == 0x155555 */
void test_mt6835_crc_error_keeps_raw_angle(void); /* rx[5] faux → MT6835_E_CRC, *angle21 == angle brut, crc_errors == 1, m->angle inchangé */
void test_mt6835_fault_after_consecutive_errors(void); /* 3 CRC faux → fault == false ; 4e → fault == true ; une lecture OK remet consecutive_errors à 0 sans effacer fault */
void test_mt6835_status_bits(void);       /* status = 0x2 (champ faible) → MT6835_E_STATUS, angle mis à jour quand même */
void test_mt6835_turns(void);             /* mt6835_angle_to_turns(1u << 20) == 0,5 */
```

- [ ] **Step 2: Lancer** — Expected: échec de compilation (`mt6835.h` introuvable).
- [ ] **Step 3: Implémenter `App/drivers/mt6835.c`** (CRC bit à bit, comme `pd_crc16`).
- [ ] **Step 4: Lancer** — Expected: `SUMMARY 45/45 PASS` ; compile en Cortex-M7.
- [ ] **Step 5: Commit** — `feat(pdrive): add a HAL-free MT6835 driver with burst read and CRC`

### Task 4: Firmware de mise en route : tâches, supervision, CAN, USB, debug

**Files:**
- Create: `App/app/pd_supervisor.h`, `pd_supervisor.c` (portable) ; `App/board/pd_board.h`, `pd_board.c`, `pd_can_fdcan.c`,
  `pd_usb_cdc.c`, `pd_app.c`, `pd_app.h` (HAL)
- Modify: `App/config/pd_params.[ch]` (paramètres phase 1 utiles ici), `Core/Src/main.c`, `Core/Src/freertos.c`,
  `USB_DEVICE/App/usbd_cdc_if.c`, `Core/Src/stm32h7xx_it.c` (blocs USER CODE seulement), `.cproject` (chemins `App/…`)
- Test: `tests/host/test_pd_supervisor.c`, ajout dans `tests/host/test_pd_proto.c`

**Interfaces:**
- Consumes: Task 1 (handles), Task 2 (`drv8316_configure`, `drv8316_read_faults`), Task 3 (`mt6835_read_angle`), protocole existant.
- Produces:
  - `App/app/pd_supervisor.h` :
    `typedef enum { PD_BOARD_BOOT = 0, PD_BOARD_IDLE = 1, PD_BOARD_FAULT = 2 } pd_board_state_t;`
    bits d'erreur `PD_BERR_VBUS_UNDER 0x01`, `PD_BERR_VBUS_OVER 0x02`, `PD_BERR_DRV0_FAULT 0x04`, `PD_BERR_DRV1_FAULT 0x08`,
    `PD_BERR_DRV0_NO_RESPONSE 0x10`, `PD_BERR_DRV1_NO_RESPONSE 0x20`, `PD_BERR_ENC0_FAULT 0x40`, `PD_BERR_ENC1_FAULT 0x80` ;
    `typedef struct { float vbus; bool drv_present[2]; uint8_t drv_ic_status[2]; bool enc_fault[2]; } pd_sup_inputs_t;`
    `uint32_t pd_supervisor_errors(const pd_sup_inputs_t *in, float uv_trip, float ov_trip);`
    `pd_board_state_t pd_supervisor_state(uint32_t errors);`
    `float pd_vbus_from_adc(uint32_t raw12);` (= raw / 4095 × 3,3 × (47 k + 6,8 k) / 6,8 k)
  - `App/board/pd_app.h` : `void pd_app_start(void);` (crée les tâches ; appelé dans `USER CODE BEGIN RTOS_THREADS`)
  - Paramètres ajoutés à la table (spec §6) : `0x0020 power.vbus_overvoltage_trip` (18,0), `0x0021 power.vbus_undervoltage_trip` (12,0),
    règle `undervoltage < overvoltage` dans `pd_params_check` ; par axe `0x31 drv_csa_gain` (u32 0–3, défaut 0, moteurs désarmés).

Comportement :
- `task_supervisor` (osPriorityNormal, 100 Hz) : au démarrage `FDCAN_ENABLE`=1, `NSLEEP1/2`=1, 2 ms d'attente, `drv8316_configure`
  pour chaque axe (`csa_gain` du paramètre, `slew`=1, `ovp_22v`=true) ; `DRVOFF` restent à 1 (ponts coupés en lot A).
  À chaque cycle : VBUS (ADC3 régulier), défauts DRV, angle des deux codeurs, calcul `errors`/`state`, LED (1 Hz au repos, 5 Hz en défaut),
  publication dans une structure partagée (copie sous section critique).
- `task_comms` (osPriorityAboveNormal) : file de trames reçues (FDCAN IT FIFO0 + USB CDC via `pd_link_feed`), attente ≤ 1 ms,
  `pd_proto_handle_rx` puis `pd_proto_poll(HAL_GetTick())`. `send` : FIFO TX FDCAN si libre (jamais d'attente) **et** USB si le port est ouvert ;
  vrai si au moins un a accepté.
- Backend : `get_axis` → état `IDLE`, `pos`/`vel` depuis le codeur (vitesse : différence d'angle sur 10 ms) ; `set_state` → `PD_OK` pour `IDLE`,
  `PD_E_UNSUPPORTED` sinon ; `estop` → `DRVOFF`=1 ; `storage` → `PD_E_UNSUPPORTED` (lot C) ; `reboot` normal → `NVIC_SystemReset()`, DFU ignoré ;
  `param_check` → `pd_params_check` ; `param_changed` sur `can.base_node` → reprogrammer le filtre FDCAN.
- Filtre FDCAN : identifiants standard `[base << 5, ((base + 3) << 5) − 1]` → FIFO0, le reste rejeté.
- Debug : `_write` → UART7 ; au démarrage, bannière `PDrive fw x.y.z proto 2, reset=<cause>`.

- [ ] **Step 1: Écrire les tests portables** :

```c
void test_supervisor_nominal(void);        /* vbus 15,0, DRV présents sans défaut → errors 0, état IDLE */
void test_supervisor_usb_only_power(void); /* vbus 0,2 → PD_BERR_VBUS_UNDER, état FAULT */
void test_supervisor_overvoltage(void);    /* vbus 18,5 → PD_BERR_VBUS_OVER */
void test_supervisor_drv_faults(void);     /* drv_present[1] = false → DRV1_NO_RESPONSE ; drv_ic_status[0] = 0x01 → DRV0_FAULT */
void test_vbus_from_adc(void);             /* raw 4095 → 26,11 V ± 0,01 ; raw 2368 → 15,10 V ± 0,05 */
void test_params_vbus_rule(void);          /* undervoltage 19 alors que overvoltage 18 → PD_E_RANGE */
void test_proto_send_failure_never_blocks(void); /* backend.send renvoie toujours false : 100 poll avec cycliques actifs → retour immédiat, stats.tx_dropped > 0, stats.tx_frames == 0 */
```

- [ ] **Step 2: Lancer** — Expected: échec (symboles absents).
- [ ] **Step 3: Implémenter `pd_supervisor.c` et les ajouts de `pd_params`** — Run: `make CC="zig cc"` — Expected: `SUMMARY 52/52 PASS`.
- [ ] **Step 4: Implémenter la couche `App/board/`** et les appels dans les blocs USER CODE ; ajouter `App/protocol`, `App/config`,
  `App/drivers`, `App/app`, `App/board` aux sources et chemins d'inclusion du `.cproject`.
- [ ] **Step 5: Régénérer puis compiler** — Run: `python tools/cubemx_generate.py && python tools/build.py` — Expected: code 0
  (le code à nous survit à la régénération), aucun avertissement dans `App/`.
- [ ] **Step 6: Commit** — `feat(pdrive): bring-up firmware with comms, supervision and drivers wired in`

### Task 5: Outil PC `pdrive` et procédure du jour J

**Files:**
- Create: `STM32/PDriveFirmware/tools/pdrive/__init__.py`, `protocol.py`, `link.py`, `params.py`, `transport.py`, `__main__.py`
- Create: `STM32/PDriveFirmware/tools/tests/test_pdrive.py`, `STM32/PDriveFirmware/docs/BRINGUP.md`
- Modify: `STM32/PDriveFirmware/README.md`

**Interfaces:**
- Consumes: spec `docs/CAN_PROTOCOL.md` (numéros, formats, table §6).
- Produces:
  - `link.crc16(data: bytes) -> int`, `link.encode(frame_id: int, data: bytes) -> bytes`, `class link.Decoder: feed(chunk: bytes) -> list[tuple[int, bytes]]`
  - `protocol.can_id(node: int, cmd: int) -> int`, constantes `AX_*` / `SYS_*` identiques à `pd_proto.h`,
    `protocol.pack_param_access(op, param_id, ptype, value) -> bytes`, `protocol.unpack(frame_id, data) -> dict`
  - `params.PARAMS: dict[str, tuple[int, str]]` (nom → identifiant, type), généré à la main depuis la spec §6 (implémentés + phase 1 de la Task 4)
  - `transport.SerialTransport(port)`, `transport.CanTransport(channel, interface="socketcan")` (python-can importé seulement si utilisé) — tous deux `send(frame_id, data)` / `recv(timeout) -> (frame_id, data) | None`
  - CLI : `python -m pdrive --port COM5 [--base 0x10] {version, status, monitor, get NAME, set NAME VALUE, save, estop, clear}`

- [ ] **Step 1: Écrire les tests** (pytest, sans matériel) :

```python
def test_crc16_check_value():      assert link.crc16(b"123456789") == 0x29B1
def test_encode_matches_firmware():
    assert link.encode(0x248, struct.pack("<f", 0.75)) == bytes.fromhex("04 48 02 04 01 05 40 3F B9 77 00")
    assert link.encode(0x205, b"") == bytes.fromhex("03 05 02 03 0E 41 00")
def test_two_frames_in_one_chunk():  # deux trames + texte parasite dans un seul bloc
    d = link.Decoder(); out = d.feed(b"hello\r\n\x00" + link.encode(0x248, b"\x00" * 4) + link.encode(0x205, b""))
    assert [f[0] for f in out] == [0x248, 0x205]
def test_split_chunks():           # une trame coupée en 3 morceaux → décodée une fois
def test_can_ids():                assert protocol.can_id(0x12, protocol.AX_SET_INPUT_TORQUE) == 0x248
def test_param_names():            assert params.PARAMS["axis1.current_limit"] == (0x1100, "f32")
def test_param_access_packing():   # écriture f32 1,5 sur 0x1100 → b"\x01\x00\x11\x02" + struct.pack("<f", 1.5)
```

- [ ] **Step 2: Lancer** — Run: `python -m pytest STM32/PDriveFirmware/tools/tests -q` — Expected: échec (module absent).
- [ ] **Step 3: Implémenter le paquet `pdrive`** — `status` affiche heartbeat système + axes, VBUS, erreurs décodées par nom ;
  `monitor` affiche les trames reçues décodées en continu.
- [ ] **Step 4: Lancer** — Expected: tous les tests passent.
- [ ] **Step 5: Écrire `docs/BRINGUP.md`** — procédure du jour J, étape par étape, chacune avec son résultat attendu :
  alimentation de labo limitée à 0,2 A, USB seul (attendu : bannière UART7, `status` → `VBUS_UNDER`), puis 14,8 V
  (attendu : VBUS ± 2 %, DRV8316 présents sans défaut, LED 1 Hz), codeurs (angle qui suit la roue tournée à la main, 0 erreur CRC),
  CAN (trames visibles depuis la Jetson avec `candump`). Que faire si un attendu manque (renvoi aux Review Focus 1–3).
- [ ] **Step 6: Commit** — `feat(pdrive): add the pdrive PC tool and the bring-up procedure`
