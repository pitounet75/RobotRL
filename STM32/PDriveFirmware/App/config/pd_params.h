/**
 * @file pd_params.h
 * @brief Table des paramètres de la carte PDrive (accessibles par PARAM_ACCESS, voir docs/CAN_PROTOCOL.md §6).
 *
 * Identifiants :
 *   0x00xx       carte (adresse CAN, watchdog, périodes des messages cycliques)
 *   0x1000+a·0x100+n   axe a (0 ou 1) : limites et constante de couple
 *
 * Utilisation :
 *   pd_proto_init(&proto, &cfg, &backend, ctx);
 *   pd_params_init(&params, &proto);   // la table pointe dans proto.cfg et params.axis[]
 *   backend.param_check doit appeler pd_params_check().
 */
#ifndef PD_PARAMS_H
#define PD_PARAMS_H

#include "pd_proto.h"

#ifdef __cplusplus
extern "C" {
#endif

/* --- carte --- */
#define PD_PID_BASE_NODE       0x0001u /* u32, nœud système ; effet immédiat ; moteurs désarmés */
#define PD_PID_CMD_TIMEOUT_MS  0x0002u /* u32 [ms], watchdog des consignes, 0 = désactivé */
#define PD_PID_PERIOD_BASE     0x0010u /* u32 [ms] : 0x0010 + pd_cyclic_t, 0 = désactivé */

/* --- axes --- */
#define PD_PID_AXIS(axis, n)   ((uint16_t)(0x1000u + (unsigned)(axis) * 0x100u + (n)))
#define PD_AXP_CURRENT_LIMIT   0x00u /* f32 [A]   écrêtage de la consigne de courant (Iq) */
#define PD_AXP_CURRENT_TRIP    0x01u /* f32 [A]   défaut + désarmement si |I| mesuré dépasse ; > CURRENT_LIMIT */
#define PD_AXP_TORQUE_LIMIT    0x02u /* f32 [N·m] écrêtage de la consigne de couple */
#define PD_AXP_VEL_LIMIT       0x03u /* f32 [tr/s] vitesse max : le couple est réduit au-delà */
#define PD_AXP_VEL_TRIP        0x04u /* f32 [tr/s] défaut + désarmement au-delà ; > VEL_LIMIT */
#define PD_AXP_TORQUE_CONSTANT 0x05u /* f32 [N·m/A] Kt (≈ 8,27 / KV) ; 0 = inconnue ; moteurs désarmés */

/* Bornes physiques (DRV8316 : 8 A crête par phase) */
#define PD_CURRENT_MAX_A       8.0f
#define PD_TORQUE_MAX_NM       20.0f
#define PD_VEL_MAX_TPS         300.0f

typedef struct {
    float current_limit;   /* [A] */
    float current_trip;    /* [A] */
    float torque_limit;    /* [N·m] */
    float vel_limit;       /* [tr/s] */
    float vel_trip;        /* [tr/s] */
    float torque_constant; /* [N·m/A], 0 = inconnue */
} pd_axis_limits_t;

#define PD_PARAMS_SYS_COUNT  (2u + PD_CYC_COUNT)
#define PD_PARAMS_AXIS_COUNT 6u
#define PD_PARAMS_COUNT      (PD_PARAMS_SYS_COUNT + PD_NUM_AXES * PD_PARAMS_AXIS_COUNT)

typedef struct {
    pd_axis_limits_t axis[PD_NUM_AXES];
    pd_param_t       table[PD_PARAMS_COUNT];
} pd_params_t;

/** Valeurs par défaut prudentes (moteur non encore caractérisé). */
void pd_axis_limits_default(pd_axis_limits_t *lim);

/** Remplit la table (limites par défaut) et l'installe dans proto->cfg. */
void pd_params_init(pd_params_t *ps, pd_proto_t *proto);

/** Règles de cohérence entre paramètres (à appeler depuis backend.param_check). */
pd_status_t pd_params_check(const pd_params_t *ps, const pd_param_t *prm, const void *new_value);

/** Courant Iq maximal effectif : min(limite de courant, limite de couple / Kt) ; Kt = 0 → limite de courant seule. */
float pd_axis_iq_limit(const pd_axis_limits_t *lim);

#ifdef __cplusplus
}
#endif

#endif /* PD_PARAMS_H */
