/**
 * @file pd_params.c
 * @brief Table des paramètres PDrive : limites de courant, couple et vitesse par axe.
 */
#include "pd_params.h"

#include <stddef.h>

void pd_axis_limits_default(pd_axis_limits_t *lim)
{
    lim->current_limit = 3.0f;   /* courant continu raisonnable pour le DRV8316 */
    lim->current_trip = 7.0f;    /* sous les 8 A crête du DRV8316 */
    lim->torque_limit = 0.5f;
    lim->vel_limit = 10.0f;      /* 600 tr/min */
    lim->vel_trip = 15.0f;
    lim->torque_constant = 0.0f; /* inconnue tant que le moteur n'est pas caractérisé */
}

static pd_param_t entry(uint16_t id, uint8_t type, uint8_t flags, void *ptr, double min, double max, const char *name)
{
    pd_param_t p = {id, type, flags, ptr, min, max, name};
    return p;
}

void pd_params_init(pd_params_t *ps, pd_proto_t *proto)
{
    static const char *const PERIOD_NAMES[PD_CYC_COUNT] = {
        "period.sys_heartbeat_ms", "period.axis_heartbeat_ms", "period.encoder_ms",
        "period.iq_ms", "period.bus_ms", "period.wheel_vel_ms",
    };
    static const char *const AXIS_NAMES[PD_NUM_AXES][PD_PARAMS_AXIS_COUNT] = {
        {"axis0.current_limit", "axis0.current_trip", "axis0.torque_limit",
         "axis0.vel_limit", "axis0.vel_trip", "axis0.torque_constant"},
        {"axis1.current_limit", "axis1.current_trip", "axis1.torque_limit",
         "axis1.vel_limit", "axis1.vel_trip", "axis1.torque_constant"},
    };
    const uint8_t P = PD_PF_PERSIST;
    size_t n = 0;

    ps->table[n++] = entry(PD_PID_BASE_NODE, PD_T_U32, P | PD_PF_DISARMED_ONLY,
                           &proto->cfg.base_node, PD_BASE_NODE_MIN, PD_BASE_NODE_MAX, "can.base_node");
    ps->table[n++] = entry(PD_PID_CMD_TIMEOUT_MS, PD_T_U32, P,
                           &proto->cfg.cmd_timeout_ms, 0, 10000, "can.cmd_timeout_ms");
    for (unsigned c = 0; c < PD_CYC_COUNT; c++) {
        ps->table[n++] = entry((uint16_t)(PD_PID_PERIOD_BASE + c), PD_T_U32, P,
                               &proto->cfg.period_ms[c], 0, 60000, PERIOD_NAMES[c]);
    }
    for (unsigned a = 0; a < PD_NUM_AXES; a++) {
        pd_axis_limits_t *l = &ps->axis[a];
        const char *const *nm = AXIS_NAMES[a];
        pd_axis_limits_default(l);
        ps->table[n++] = entry(PD_PID_AXIS(a, PD_AXP_CURRENT_LIMIT), PD_T_F32, P,
                               &l->current_limit, 0, PD_CURRENT_MAX_A, nm[0]);
        ps->table[n++] = entry(PD_PID_AXIS(a, PD_AXP_CURRENT_TRIP), PD_T_F32, P,
                               &l->current_trip, 0, PD_CURRENT_MAX_A, nm[1]);
        ps->table[n++] = entry(PD_PID_AXIS(a, PD_AXP_TORQUE_LIMIT), PD_T_F32, P,
                               &l->torque_limit, 0, PD_TORQUE_MAX_NM, nm[2]);
        ps->table[n++] = entry(PD_PID_AXIS(a, PD_AXP_VEL_LIMIT), PD_T_F32, P,
                               &l->vel_limit, 0, PD_VEL_MAX_TPS, nm[3]);
        ps->table[n++] = entry(PD_PID_AXIS(a, PD_AXP_VEL_TRIP), PD_T_F32, P,
                               &l->vel_trip, 0, PD_VEL_MAX_TPS, nm[4]);
        ps->table[n++] = entry(PD_PID_AXIS(a, PD_AXP_TORQUE_CONSTANT), PD_T_F32, P | PD_PF_DISARMED_ONLY,
                               &l->torque_constant, 0, 1.0, nm[5]);
    }
    proto->cfg.params = ps->table;
    proto->cfg.n_params = n;
}

pd_status_t pd_params_check(const pd_params_t *ps, const pd_param_t *prm, const void *new_value)
{
    for (unsigned a = 0; a < PD_NUM_AXES; a++) {
        const pd_axis_limits_t *l = &ps->axis[a];
        if (prm->type != PD_T_F32) break;
        const float v = *(const float *)new_value;
        /* Un seuil de défaut reste strictement au-dessus de sa limite : sinon l'axe se mettrait
         * en défaut en fonctionnement normal, à la limite. */
        if (prm->ptr == &l->current_limit && !(v < l->current_trip)) return PD_E_RANGE;
        if (prm->ptr == &l->current_trip && !(v > l->current_limit)) return PD_E_RANGE;
        if (prm->ptr == &l->vel_limit && !(v < l->vel_trip)) return PD_E_RANGE;
        if (prm->ptr == &l->vel_trip && !(v > l->vel_limit)) return PD_E_RANGE;
    }
    return PD_OK;
}

float pd_axis_iq_limit(const pd_axis_limits_t *lim)
{
    float iq = lim->current_limit;
    if (lim->torque_constant > 0.0f) {
        const float from_torque = lim->torque_limit / lim->torque_constant;
        if (from_torque < iq) iq = from_torque;
    }
    return iq;
}
