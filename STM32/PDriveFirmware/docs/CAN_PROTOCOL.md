# Protocole PDrive (CAN et USB) — version 2

Protocole de commande de la carte PDrive, **inspiré d'ODrive « CAN Simple »** : même découpage des
identifiants, mêmes formats pour les commandes d'axe ; numéros rangés par section (§3).
Version 2 : commandes renumérotées par section et par urgence (la version 1 reprenait les numéros de CAN Simple). Le code de référence est
`App/protocol/pd_proto.[ch]` (trames) et `App/protocol/pd_link.[ch]` (transport USB), testé par
`tests/host/test_pd_proto.c`.

## 1. Bus

- **CAN 2.0A classique**, identifiants standard 11 bits, trames de 0 à 8 octets.
  Pas de CAN FD : le transceiver de la carte (SN65HVD234) ne le supporte pas.
- Débit : **1 Mbit/s** (500 kbit/s possible ; réglage à faire côté FDCAN).
- Valeurs en **petit-boutiste** (octet de poids faible en premier), réels en IEEE-754 32 bits.
- Unités : positions en **tours** de moteur, vitesses en **tours/s**, couples en **N·m**, courants en **A**.

## 2. Identifiants

```
id (11 bits) = node_id (6 bits) << 5 | cmd (5 bits)        (comme CAN Simple)
```

Une carte occupe **3 nœuds consécutifs** à partir de sa base `B` (1 à 61, défaut `0x10`, paramètre persistant ;
0 est interdit pour qu'aucune trame ne prenne l'identifiant `0x000`, réservé au NMT CANopen) :

| Nœud | Rôle |
|---|---|
| `B` | **système** : carte entière (alimentation, paramètres, sauvegarde, commandes des deux roues) |
| `B+1` | **axe 0** (moteur 1, TIM1, codeur SPI3) |
| `B+2` | **axe 1** (moteur 2, TIM8, codeur SPI4) |

Exemple, base `0x10` : consigne de couple de l'axe 1 = `(0x12 << 5) | 0x08` = `0x248`.

**Demander une valeur** : envoyer l'identifiant du message voulu avec **0 octet de données**.
La carte répond par ce message. (CAN Simple utilisait des trames RTR, abandonnées depuis par ODrive.)

## 3. Organisation des commandes

Sur un bus CAN, **l'identifiant le plus petit gagne l'arbitrage** : à numéro de nœud égal, une commande
de numéro plus faible passe avant. Les numéros sont donc rangés par **sections, de la plus urgente à la moins urgente**,
avec la même organisation sur les trois nœuds :

| Plage | Section | Contenu |
|---|---|---|
| `0x00`–`0x07` | **Sécurité et état** | arrêt d'urgence, effacement des défauts, état, heartbeat, erreurs |
| `0x08`–`0x0F` | **Consignes** | couple, vitesse, position, mode de commande |
| `0x10`–`0x17` | **Mesures** | codeur, courant, tension batterie, vitesses des roues |
| `0x18`–`0x1F` | **Réglages et maintenance** | limites, gains, paramètres, sauvegarde, redémarrage |

Entre nœuds, le numéro de nœud prime : le nœud système (`B`) passe avant les axes, donc son ESTOP
et ses consignes des deux roues sont les trames les plus prioritaires de la carte.
Les numéros libres de chaque plage sont réservés pour des ajouts de la même section.

## 4. Commandes d'axe (nœuds `B+1`, `B+2`)

Formats repris de CAN Simple ; numéros propres à PDrive (§3).

| cmd | Nom | Sens | Contenu |
|---|---|---|---|
| | **Sécurité et état** | | |
| `0x00` | ESTOP | → carte | vide : arrêt immédiat de l'axe |
| `0x01` | CLEAR_ERRORS | → carte | vide |
| `0x02` | SET_STATE | → carte | `state u32` (§7) |
| `0x03` | HEARTBEAT | carte → / demande | `error u32` · `state u8` · `control_mode u8` · `flags u8` · `seq u8` |
| `0x04` | ERROR | carte → / demande | `active_errors u32` · `disarm_reason u32` |
| `0x05`–`0x07` | — | | réservés |
| | **Consignes** | | |
| `0x08` | SET_INPUT_TORQUE | → carte | `torque f32` |
| `0x09` | SET_INPUT_VEL | → carte | `vel f32` · `torque_ff f32` |
| `0x0A` | SET_INPUT_POS | → carte | `pos f32` · `vel_ff i16` (×0,001 tr/s) · `torque_ff i16` (×0,001 N·m) |
| `0x0B` | SET_CONTROLLER_MODE | → carte | `control_mode u32` · `input_mode u32` (§7) |
| `0x0C`–`0x0F` | — | | réservés |
| | **Mesures** | | |
| `0x10` | ENCODER_ESTIMATES | carte → / demande | `pos f32` · `vel f32` |
| `0x11` | IQ | carte → / demande | `iq_setpoint f32` · `iq_measured f32` |
| `0x12`–`0x17` | — | | réservés |
| | **Réglages** | | |
| `0x18` | SET_LIMITS | → carte | `vel_limit f32` · `current_limit f32` |
| `0x19` | SET_VEL_GAINS | → carte | `vel_gain f32` · `vel_integrator_gain f32` |
| `0x1A` | SET_POS_GAIN | → carte | `pos_gain f32` |
| `0x1B`–`0x1F` | — | | réservés |

## 5. Commandes système (nœud `B`)

| cmd | Nom | Sens | Contenu |
|---|---|---|---|
| | **Sécurité et état** | | |
| `0x00` | ESTOP | → carte | vide : arrêt des deux axes |
| `0x01` | CLEAR_ERRORS | → carte | vide : tous les axes |
| `0x02` | — | | réservé |
| `0x03` | HEARTBEAT | carte → / demande | `board_error u32` · `board_state u8` · `axis0_state u8` · `axis1_state u8` · `seq u8` |
| `0x04` | ERROR | carte → / demande | `board_errors u32` · `last_disarm_reason u32` |
| `0x05` | VERSION | carte → / demande | `proto u8` · `hw u8` · `fw_major u8` · `fw_minor u8` · `fw_patch u8` · `git_hash` (24 bits) |
| `0x06`–`0x07` | — | | réservés |
| | **Consignes** | | |
| `0x08` | SET_TORQUE_BOTH | → carte | `torque0 f32` · `torque1 f32` — les deux roues dans la même trame |
| `0x09` | SET_VEL_BOTH | → carte | `vel0 f32` · `vel1 f32` |
| `0x0A`–`0x0F` | — | | réservés |
| | **Mesures** | | |
| `0x10` | BUS | carte → / demande | `vbus f32` · `ibus f32` |
| `0x11` | WHEEL_VEL | carte → / demande | `vel0 f32` · `vel1 f32` |
| `0x12` | WHEEL_POS | carte → / demande | `pos0 f32` · `pos1 f32` |
| `0x13`–`0x17` | — | | réservés : IMU, équilibrage |
| | **Réglages et maintenance** | | |
| `0x18` | PARAM_ACCESS | → carte | `opcode u8` · `param_id u16` · `type u8` · `value[4]` (§6) |
| `0x19` | PARAM_REPLY | carte → | `status u8` · `param_id u16` · `type u8` · `value[4]` |
| `0x1A` | STORAGE | → carte | `op u8` (1 = sauvegarder, 2 = revenir aux défauts) · 3 octets nuls · `key u32` |
| `0x1B` | STORAGE_RESULT | carte → | `op u8` · `status u8` |
| `0x1C` | REBOOT | → carte | `action u8` (0 = normal, 1 = bootloader USB DFU) · 3 octets nuls · `key u32` |
| `0x1D`–`0x1F` | — | | réservés : transfert de blocs (poids du réseau) |

`key` = `0x56524450` (octets `'P' 'D' 'R' 'V'`) : évite qu'une trame erronée efface ou redémarre la carte.
STORAGE et REBOOT sont **refusés si un axe est en boucle fermée**.

## 6. Paramètres

Accès générique à la configuration (gains, limites, périodes, base CAN…), à la manière des messages SDO d'ODrive.

- `opcode` : 0 = lire, 1 = écrire.
- `type` : 0 = `u32`, 1 = `i32`, 2 = `f32`, 3 = `bool` (0 ou 1 sur 4 octets). À l'écriture, il doit correspondre au type du paramètre.
- La réponse `PARAM_REPLY` porte **toujours la valeur en vigueur** (relue après écriture, ancienne valeur si refus).
- Les écritures ne sont pas sauvegardées : envoyer `STORAGE` op 1 pour les rendre persistantes.

Codes `status` (communs à PARAM_REPLY et STORAGE_RESULT) :

| Code | Sens |
|---|---|
| 0 | OK |
| 1 | paramètre inconnu |
| 2 | lecture seule |
| 3 | hors bornes (ou valeur non finie) |
| 4 | type incorrect |
| 5 | refusé : un axe est armé |
| 6 | opcode inconnu |
| 7 | clé incorrecte |
| 8 | échec |
| 9 | non supporté |

### Table (`App/config/pd_params.[ch]`)

Tous les paramètres sont sauvegardables (STORAGE op 1). Colonne **Phase** :

- ✅ : **implémenté** (table, accès, règles, tests PC) ;
- **1** : à faire en **phase 1** — nécessaire à la première rotation en boucle fermée
  (étapes 0 à 8 de `PLAN.md` : calibration, boucle de courant, vitesse, sécurité de base) ;
- **2** : **phase 2** — une fois les moteurs connus et mesurés (confort, réglage fin, protections avancées).

« calibré » : rempli par la calibration (écrivable aussi à la main), « — » : pas de défaut utile tant qu'il n'est pas calibré.

**Carte**

| id | Nom | Type | Unité | Bornes | Défaut | Phase | Note |
|---|---|---|---|---|---|---|---|
| `0x0001` | `can.base_node` | u32 | | 1–61 | 16 (`0x10`) | ✅ | effet immédiat ; moteurs désarmés |
| `0x0002` | `can.cmd_timeout_ms` | u32 | ms | 0–10000 | 200 | ✅ | watchdog des consignes, 0 = désactivé |
| `0x0010` | `period.sys_heartbeat_ms` | u32 | ms | 0–60000 | 100 | ✅ | 0 = désactivé (idem pour toutes les périodes) |
| `0x0011` | `period.axis_heartbeat_ms` | u32 | ms | 0–60000 | 100 | ✅ | |
| `0x0012` | `period.encoder_ms` | u32 | ms | 0–60000 | 10 | ✅ | |
| `0x0013` | `period.iq_ms` | u32 | ms | 0–60000 | 0 | ✅ | |
| `0x0014` | `period.bus_ms` | u32 | ms | 0–60000 | 100 | ✅ | |
| `0x0015` | `period.wheel_vel_ms` | u32 | ms | 0–60000 | 0 | ✅ | |
| `0x0020` | `power.vbus_overvoltage_trip` | f32 | V | 0–30 | 18,0 | **1** | tension batterie au-delà → défaut, axes désarmés (4S : 16,8 V chargée) |
| `0x0021` | `power.vbus_undervoltage_trip` | f32 | V | 0–30 | 12,0 | **1** | en dessous → défaut (4S : 3,0 V/élément) ; < overvoltage_trip |
| `0x0022` | `power.regen_current_limit` | f32 | A | 0–20 | 1,0 | **1** | courant max renvoyé à la batterie au freinage (somme des deux axes) |
| `0x0023` | `power.brake_enable` | bool | | | non | 2 | résistance de freinage R8 (PB5) |
| `0x0024` | `power.brake_resistance` | f32 | Ω | 0,5–100 | 3,5 | 2 | |
| `0x0025` | `power.brake_voltage_threshold` | f32 | V | 0–30 | 17,5 | 2 | tension à partir de laquelle R8 dissipe ; < overvoltage_trip |
| `0x0026` | `power.brake_duty_max` | f32 | | 0–1 | 0,3 | 2 | rapport cyclique max de R8 (25 W à 16,8 V → ≤ 30 %, cf. TODO de la carte) |
| `0x0030` | `pwm.frequency` | u32 | Hz | 10000–50000 | 20000 | 2 | les deux moteurs ; moteurs désarmés (fixe à 20 kHz en phase 1) |

**Axes** : id = `0x1000` + 0x100 × axe + n (axe 0 : `0x10nn`, axe 1 : `0x11nn`)

| n | Nom | Type | Unité | Bornes | Défaut | Phase | Effet |
|---|---|---|---|---|---|---|---|
| | **Limites** `0x0n` | | | | | | |
| `0x00` | `current_limit` | f32 | A | 0–8 | 3,0 | ✅ | **limite de courant** : la consigne Iq est écrêtée |
| `0x01` | `current_trip` | f32 | A | 0–8 | 7,0 | ✅ | courant mesuré au-delà → **défaut, axe désarmé** |
| `0x02` | `torque_limit` | f32 | N·m | 0–20 | 0,5 | ✅ | **limite de couple** : la consigne de couple est écrêtée |
| `0x03` | `vel_limit` | f32 | tr/s | 0–300 | 10 | ✅ | **limite de vitesse** : le couple est réduit au-delà |
| `0x04` | `vel_trip` | f32 | tr/s | 0–300 | 15 | ✅ | vitesse au-delà → **défaut, axe désarmé** |
| `0x05` | `torque_constant` | f32 | N·m/A | 0–1 | 0 | ✅ | Kt ≈ 8,27 / KV ; 0 = inconnue ; moteurs désarmés |
| `0x06` | `i2t_continuous_current` | f32 | A | 0–8 | 2,0 | 2 | courant moyen admissible en continu (modèle thermique I²t, faute de sonde de température) |
| `0x07` | `i2t_time_constant` | f32 | s | 0–600 | 0 | 2 | constante de temps thermique ; 0 = I²t désactivé |
| | **Moteur** `0x1n` | | | | | | |
| `0x10` | `pole_pairs` | u32 | | 0–64 | 0 | **1** | paires de pôles ; 0 = inconnu (calibration refusée en boucle fermée) ; moteurs désarmés |
| `0x11` | `phase_resistance` | f32 | Ω | 0–100 | calibré | **1** | mesurée à la calibration ; sert aux gains de courant |
| `0x12` | `phase_inductance` | f32 | H | 0–0,1 | calibré | **1** | mesurée à la calibration ; sert aux gains de courant |
| `0x13` | `calibration_current` | f32 | A | 0–8 | 1,0 | **1** | courant injecté pendant la calibration |
| `0x14` | `calibration_voltage_max` | f32 | V | 0–12 | 2,0 | **1** | tension max pendant la calibration (protège un moteur gimbal à forte résistance) |
| `0x15` | `direction` | i32 | | −1, +1 | +1 | 2 | sens positif de la roue (montage en miroir des deux moteurs) |
| | **Codeur MT6835** `0x2n` | | | | | | |
| `0x20` | `encoder_offset` | f32 | rad élec. | 0–2π | calibré | **1** | décalage zéro codeur ↔ rotor, indispensable au FOC ; moteurs désarmés |
| `0x21` | `encoder_direction` | i32 | | −1, +1 | calibré | **1** | sens du codeur par rapport aux phases ; moteurs désarmés |
| `0x22` | `encoder_bandwidth` | f32 | rad/s | 10–20000 | 1000 | 2 | filtre de l'estimation de vitesse (bruit ↔ retard) |
| `0x23` | `encoder_max_errors` | u32 | trames | 1–100 | 3 | 2 | trames fausses (CRC) consécutives tolérées avant défaut (phase 1 : fixe à 3) |
| | **Courant et étage de puissance** `0x3n` | | | | | | |
| `0x30` | `current_bandwidth` | f32 | rad/s | 50–10000 | 1000 | **1** | bande passante de la boucle de courant → Kp = L·bw, Ki = R·bw |
| `0x31` | `drv_csa_gain` | u32 | | 0–3 | 0 | **1** | gain des amplis de courant du DRV8316 : 0 = 0,15 V/A (±11 A), 1 = 0,3 (±5,5 A), 2 = 0,6, 3 = 1,2 V/A ; moteurs désarmés |
| `0x32` | `drv_slew_rate` | u32 | | 0–3 | 1 | 2 | vitesse de commutation : 0 = 25, 1 = 50, 2 = 125, 3 = 200 V/µs ; moteurs désarmés |
| `0x33` | `max_modulation` | f32 | | 0,5–1,0 | 0,95 | 2 | part de la tension batterie utilisable (marge pour la mesure de courant) |
| | **Vitesse et position** `0x4n` | | | | | | |
| `0x40` | `vel_gain` | f32 | N·m/(tr/s) | 0–100 | 0,05 | **1** | aussi écrit par SET_VEL_GAINS |
| `0x41` | `vel_integrator_gain` | f32 | N·m/tr | 0–1000 | 0,1 | **1** | aussi écrit par SET_VEL_GAINS |
| `0x42` | `vel_integrator_limit` | f32 | N·m | 0–20 | 0 | 2 | plafond de l'intégrateur (roue bloquée) ; 0 = `torque_limit` |
| `0x43` | `pos_gain` | f32 | (tr/s)/tr | 0–1000 | 20 | 2 | aussi écrit par SET_POS_GAIN |
| `0x44` | `vel_ramp_rate` | f32 | tr/s² | 0–1000 | 10 | 2 | mode d'entrée « rampe de vitesse » |
| `0x45` | `torque_ramp_rate` | f32 | N·m/s | 0–100 | 1,0 | 2 | |
| `0x46` | `startup_closed_loop` | bool | | | non | 2 | armer l'axe à la mise sous tension |
| | **Comportement** `0x5n` | | | | | | |
| `0x50` | `disarm_mode` | u32 | | 0–1 | 0 | 2 | au désarmement : 0 = roue libre, 1 = phases en court-circuit (freinage) |
| `0x51` | `anticogging_enable` | bool | | | non | 2 | compensation du crantage ; la table va dans le stockage flash (section dédiée) |

Règles :
- **Un seuil de défaut reste strictement au-dessus de sa limite** (`current_trip > current_limit`,
  `vel_trip > vel_limit`) ; une écriture qui casserait la règle est refusée (code 3).
  Pour tout monter : écrire d'abord le seuil, puis la limite.
- Courant Iq maximal effectif = min(`current_limit`, `torque_limit` / `torque_constant`) ;
  si `torque_constant` = 0, seule `current_limit` s'applique.
- Les limites se changent à chaud (moteur armé) ; `torque_constant` et `can.base_node` non.
- `SET_LIMITS` (§4) écrit `vel_limit` et `current_limit` de l'axe, avec les mêmes règles ;
  `SET_VEL_GAINS` et `SET_POS_GAIN` écrivent `vel_gain`, `vel_integrator_gain`, `pos_gain`.
- Autres règles à ajouter avec leurs paramètres : `vbus_undervoltage_trip < brake_voltage_threshold < vbus_overvoltage_trip`,
  `i2t_continuous_current ≤ current_limit`, `calibration_current ≤ current_trip`.
- Tant qu'un paramètre « calibré » de phase 1 est inconnu (`pole_pairs` = 0, offset non mesuré…),
  le passage en boucle fermée est refusé.
- Les défauts sont prudents, en attendant de connaître les moteurs (8 A = crête du DRV8316).

## 7. Valeurs

États d'axe (valeurs d'ODrive) : 1 = repos, 3 = calibration complète, 4 = calibration moteur,
7 = calibration du décalage codeur, 8 = boucle fermée.

`control_mode` : 0 = tension, 1 = couple, 2 = vitesse, 3 = position.
`input_mode` : 0 = inactif, 1 = direct, 2 = rampe de vitesse.

## 8. Messages cycliques

Émis par la carte sans demande, période réglable par paramètre (0 = désactivé).

| Message | Défaut |
|---|---|
| HEARTBEAT système | 100 ms |
| HEARTBEAT des axes | 100 ms |
| ENCODER_ESTIMATES des axes | 10 ms |
| IQ des axes | désactivé |
| BUS | 100 ms |
| WHEEL_VEL | désactivé |

Avec les défauts : ~250 trames/s, moins de 4 % d'un bus à 1 Mbit/s.

## 9. Sécurité

- **Watchdog des consignes** : un axe en boucle fermée qui ne reçoit plus de consigne
  (SET_INPUT_*, SET_*_BOTH ou passage en boucle fermée) pendant `cmd_timeout_ms` (défaut **200 ms**) est désarmé
  et lève une erreur. 0 = désactivé (à réserver aux essais).
- Consigne contenant NaN ou infini : ignorée. Limites et gains négatifs : ignorés.
- Trame de longueur inattendue : ignorée (comptée dans les statistiques).
- Les commandes ne sont pas acquittées (comme CAN Simple), sauf PARAM_ACCESS et STORAGE.
  Pour vérifier l'effet : HEARTBEAT ou une demande.

## 10. Transport USB (CDC, port série virtuel)

Exactement les mêmes trames, encapsulées :

```
paquet = id u16 · len u8 · data[len] · crc16 u16        (CRC-16/CCITT-FALSE sur id..data)
flux   = COBS(paquet) · 0x00
```

Le `0x00` final délimite chaque paquet : après des octets perdus ou parasites, le récepteur se
resynchronise au délimiteur suivant. Un paquet fait au plus 16 octets sur le fil.

## 11. Différences avec CAN Simple

| | CAN Simple (ODrive) | PDrive |
|---|---|---|
| Nœuds | 1 par axe | 3 par carte (système + 2 axes) |
| Numéros de commande | historiques | rangés par section et par urgence (§3) ; formats des commandes d'axe identiques |
| Demande d'une valeur | trame RTR | trame de données vide |
| Deux roues à la fois | non | SET_TORQUE_BOTH, SET_VEL_BOTH |
| Configuration | SDO par point de terminaison | PARAM_ACCESS par identifiant de paramètre |
| Sauvegarde, redémarrage | sans protection | clé + moteurs désarmés |
| Watchdog des consignes | réglage d'axe | dans le protocole, actif par défaut |
| USB | protocole différent (ASCII / natif) | mêmes trames (COBS + CRC) |
