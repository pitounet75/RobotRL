# Protocole PDrive (CAN et USB) — version 1

Protocole de commande de la carte PDrive, **inspiré d'ODrive « CAN Simple »** : même découpage des
identifiants, mêmes numéros et formats pour les commandes d'axe. Le code de référence est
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

Une carte occupe **3 nœuds consécutifs** à partir de sa base `B` (défaut `0x10`, paramètre persistant) :

| Nœud | Rôle |
|---|---|
| `B` | **système** : carte entière (alimentation, paramètres, sauvegarde, commandes des deux roues) |
| `B+1` | **axe 0** (moteur 1, TIM1, codeur SPI3) |
| `B+2` | **axe 1** (moteur 2, TIM8, codeur SPI4) |

Exemple, base `0x10` : consigne de couple de l'axe 1 = `(0x12 << 5) | 0x0E` = `0x24E`.

**Demander une valeur** : envoyer l'identifiant du message voulu avec **0 octet de données**.
La carte répond par ce message. (CAN Simple utilisait des trames RTR, abandonnées depuis par ODrive.)

## 3. Commandes d'axe (nœuds `B+1`, `B+2`)

Numéros et formats identiques à CAN Simple.

| cmd | Nom | Sens | Contenu |
|---|---|---|---|
| `0x01` | HEARTBEAT | carte → / demande | `error u32` · `state u8` · `control_mode u8` · `flags u8` · `seq u8` |
| `0x02` | ESTOP | → carte | vide : arrêt immédiat de l'axe |
| `0x03` | ERROR | carte → / demande | `active_errors u32` · `disarm_reason u32` |
| `0x07` | SET_STATE | → carte | `state u32` (§6) |
| `0x09` | ENCODER_ESTIMATES | carte → / demande | `pos f32` · `vel f32` |
| `0x0B` | SET_CONTROLLER_MODE | → carte | `control_mode u32` · `input_mode u32` (§6) |
| `0x0C` | SET_INPUT_POS | → carte | `pos f32` · `vel_ff i16` (×0,001 tr/s) · `torque_ff i16` (×0,001 N·m) |
| `0x0D` | SET_INPUT_VEL | → carte | `vel f32` · `torque_ff f32` |
| `0x0E` | SET_INPUT_TORQUE | → carte | `torque f32` |
| `0x0F` | SET_LIMITS | → carte | `vel_limit f32` · `current_limit f32` |
| `0x14` | IQ | carte → / demande | `iq_setpoint f32` · `iq_measured f32` |
| `0x18` | CLEAR_ERRORS | → carte | vide |
| `0x1A` | SET_POS_GAIN | → carte | `pos_gain f32` |
| `0x1B` | SET_VEL_GAINS | → carte | `vel_gain f32` · `vel_integrator_gain f32` |

## 4. Commandes système (nœud `B`)

| cmd | Nom | Sens | Contenu |
|---|---|---|---|
| `0x01` | HEARTBEAT | carte → / demande | `board_error u32` · `board_state u8` · `axis0_state u8` · `axis1_state u8` · `seq u8` |
| `0x02` | ESTOP | → carte | vide : arrêt des deux axes |
| `0x03` | ERROR | carte → / demande | `board_errors u32` · `last_disarm_reason u32` |
| `0x04` | PARAM_ACCESS | → carte | `opcode u8` · `param_id u16` · `type u8` · `value[4]` (§5) |
| `0x05` | PARAM_REPLY | carte → | `status u8` · `param_id u16` · `type u8` · `value[4]` |
| `0x06` | VERSION | carte → / demande | `proto u8` · `hw u8` · `fw_major u8` · `fw_minor u8` · `fw_patch u8` · `git_hash` (24 bits) |
| `0x08` | SET_TORQUE_BOTH | → carte | `torque0 f32` · `torque1 f32` — les deux roues dans la même trame |
| `0x09` | SET_VEL_BOTH | → carte | `vel0 f32` · `vel1 f32` |
| `0x0A` | WHEEL_VEL | carte → / demande | `vel0 f32` · `vel1 f32` |
| `0x0B` | WHEEL_POS | carte → / demande | `pos0 f32` · `pos1 f32` |
| `0x10` | BUS | carte → / demande | `vbus f32` · `ibus f32` |
| `0x11`–`0x17` | — | | réservés : IMU, équilibrage |
| `0x18` | CLEAR_ERRORS | → carte | vide : tous les axes |
| `0x19` | STORAGE | → carte | `op u8` (1 = sauvegarder, 2 = revenir aux défauts) · 3 octets nuls · `key u32` |
| `0x1A` | STORAGE_RESULT | carte → | `op u8` · `status u8` |
| `0x1D` | REBOOT | → carte | `action u8` (0 = normal, 1 = bootloader USB DFU) · 3 octets nuls · `key u32` |
| `0x1E`–`0x1F` | — | | réservés : transfert de blocs (poids du réseau) |

`key` = `0x56524450` (octets `'P' 'D' 'R' 'V'`) : évite qu'une trame erronée efface ou redémarre la carte.
STORAGE et REBOOT sont **refusés si un axe est en boucle fermée**.

## 5. Paramètres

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

Tous les paramètres ci-dessous sont sauvegardables (STORAGE op 1).

**Carte**

| id | Nom | Type | Unité | Bornes | Défaut | Note |
|---|---|---|---|---|---|---|
| `0x0001` | `can.base_node` | u32 | | 0–61 | 16 (`0x10`) | effet immédiat ; moteurs désarmés |
| `0x0002` | `can.cmd_timeout_ms` | u32 | ms | 0–10000 | 200 | watchdog des consignes, 0 = désactivé |
| `0x0010` | `period.sys_heartbeat_ms` | u32 | ms | 0–60000 | 100 | 0 = désactivé (idem pour toutes les périodes) |
| `0x0011` | `period.axis_heartbeat_ms` | u32 | ms | 0–60000 | 100 | |
| `0x0012` | `period.encoder_ms` | u32 | ms | 0–60000 | 10 | |
| `0x0013` | `period.iq_ms` | u32 | ms | 0–60000 | 0 | |
| `0x0014` | `period.bus_ms` | u32 | ms | 0–60000 | 100 | |
| `0x0015` | `period.wheel_vel_ms` | u32 | ms | 0–60000 | 0 | |

**Axes** : id = `0x1000` + 0x100 × axe + n (axe 0 : `0x10nn`, axe 1 : `0x11nn`)

| n | Nom | Type | Unité | Bornes | Défaut | Effet |
|---|---|---|---|---|---|---|
| `0x00` | `current_limit` | f32 | A | 0–8 | 3,0 | **limite de courant** : la consigne Iq est écrêtée |
| `0x01` | `current_trip` | f32 | A | 0–8 | 7,0 | courant mesuré au-delà → **défaut, axe désarmé** |
| `0x02` | `torque_limit` | f32 | N·m | 0–20 | 0,5 | **limite de couple** : la consigne de couple est écrêtée |
| `0x03` | `vel_limit` | f32 | tr/s | 0–300 | 10 | **limite de vitesse** : le couple est réduit au-delà |
| `0x04` | `vel_trip` | f32 | tr/s | 0–300 | 15 | vitesse au-delà → **défaut, axe désarmé** |
| `0x05` | `torque_constant` | f32 | N·m/A | 0–1 | 0 | Kt ≈ 8,27 / KV ; 0 = inconnue ; moteurs désarmés |

Règles :
- **Un seuil de défaut reste strictement au-dessus de sa limite** (`current_trip > current_limit`,
  `vel_trip > vel_limit`) ; une écriture qui casserait la règle est refusée (code 3).
  Pour tout monter : écrire d'abord le seuil, puis la limite.
- Courant Iq maximal effectif = min(`current_limit`, `torque_limit` / `torque_constant`) ;
  si `torque_constant` = 0, seule `current_limit` s'applique.
- Les limites se changent à chaud (moteur armé) ; `torque_constant` et `can.base_node` non.
- `SET_LIMITS` (§3) écrit `vel_limit` et `current_limit` de l'axe, avec les mêmes règles.
- Les défauts sont prudents, en attendant de connaître les moteurs (8 A = crête du DRV8316).

## 6. Valeurs

États d'axe (valeurs d'ODrive) : 1 = repos, 3 = calibration complète, 4 = calibration moteur,
7 = calibration du décalage codeur, 8 = boucle fermée.

`control_mode` : 0 = tension, 1 = couple, 2 = vitesse, 3 = position.
`input_mode` : 0 = inactif, 1 = direct, 2 = rampe de vitesse.

## 7. Messages cycliques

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

## 8. Sécurité

- **Watchdog des consignes** : un axe en boucle fermée qui ne reçoit plus de consigne
  (SET_INPUT_*, SET_*_BOTH ou passage en boucle fermée) pendant `cmd_timeout_ms` (défaut **200 ms**) est désarmé
  et lève une erreur. 0 = désactivé (à réserver aux essais).
- Consigne contenant NaN ou infini : ignorée. Limites et gains négatifs : ignorés.
- Trame de longueur inattendue : ignorée (comptée dans les statistiques).
- Les commandes ne sont pas acquittées (comme CAN Simple), sauf PARAM_ACCESS et STORAGE.
  Pour vérifier l'effet : HEARTBEAT ou une demande.

## 9. Transport USB (CDC, port série virtuel)

Exactement les mêmes trames, encapsulées :

```
paquet = id u16 · len u8 · data[len] · crc16 u16        (CRC-16/CCITT-FALSE sur id..data)
flux   = COBS(paquet) · 0x00
```

Le `0x00` final délimite chaque paquet : après des octets perdus ou parasites, le récepteur se
resynchronise au délimiteur suivant. Un paquet fait au plus 16 octets sur le fil.

## 10. Différences avec CAN Simple

| | CAN Simple (ODrive) | PDrive |
|---|---|---|
| Nœuds | 1 par axe | 3 par carte (système + 2 axes) |
| Demande d'une valeur | trame RTR | trame de données vide |
| Deux roues à la fois | non | SET_TORQUE_BOTH, SET_VEL_BOTH |
| Configuration | SDO par point de terminaison | PARAM_ACCESS par identifiant de paramètre |
| Sauvegarde, redémarrage | sans protection | clé + moteurs désarmés |
| Watchdog des consignes | réglage d'axe | dans le protocole, actif par défaut |
| USB | protocole différent (ASCII / natif) | mêmes trames (COBS + CRC) |
