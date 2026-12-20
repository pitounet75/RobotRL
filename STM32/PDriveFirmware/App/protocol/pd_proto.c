/**
 * @file pd_proto.c
 * @brief Protocole de commande PDrive : décodage, réponses, messages cycliques, watchdog.
 */
#include "pd_proto.h"

#include <string.h>

/* ------------------------------------------------------------------ outils */

/* Vrai si x est fini (ni NaN ni infini), sans dépendre de math.h. */
static bool finite_f(float x)
{
    const float d = x - x;
    return d == 0.0f;
}

static bool due(uint32_t now, uint32_t when)
{
    return (int32_t)(now - when) >= 0;
}

static void frame_init(pd_frame_t *f, uint8_t node, uint8_t cmd, uint8_t len)
{
    memset(f, 0, sizeof(*f));
    f->id = PD_CAN_ID(node, cmd);
    f->len = len;
}

static uint8_t sys_node(const pd_proto_t *p) { return (uint8_t)p->cfg.base_node; }
static uint8_t axis_node(const pd_proto_t *p, uint8_t axis) { return (uint8_t)(p->cfg.base_node + 1u + axis); }

static void send(pd_proto_t *p, const pd_frame_t *f)
{
    if (p->be && p->be->send && p->be->send(p->ctx, f)) {
        p->stats.tx_frames++;
    } else {
        p->stats.tx_dropped++;
    }
}

static void get_axis(pd_proto_t *p, uint8_t axis, pd_axis_status_t *s)
{
    memset(s, 0, sizeof(*s));
    if (p->be && p->be->get_axis) {
        p->be->get_axis(p->ctx, axis, s);
    }
}

static void get_board(pd_proto_t *p, pd_board_status_t *s)
{
    memset(s, 0, sizeof(*s));
    if (p->be && p->be->get_board) {
        p->be->get_board(p->ctx, s);
    }
}

static bool any_axis_armed(pd_proto_t *p)
{
    for (uint8_t a = 0; a < PD_NUM_AXES; a++) {
        pd_axis_status_t s;
        get_axis(p, a, &s);
        if (s.state == PD_STATE_CLOSED_LOOP) {
            return true;
        }
    }
    return false;
}

static void wd_feed(pd_proto_t *p, uint8_t axis, uint32_t now)
{
    p->wd_active[axis] = true;
    p->wd_last_ms[axis] = now;
}

/* ------------------------------------------------------------------ configuration */

void pd_proto_default_config(pd_proto_config_t *cfg)
{
    memset(cfg, 0, sizeof(*cfg));
    cfg->base_node = PD_DEFAULT_BASE_NODE;
    cfg->period_ms[PD_CYC_SYS_HEARTBEAT] = 100u;
    cfg->period_ms[PD_CYC_AXIS_HEARTBEAT] = 100u;
    cfg->period_ms[PD_CYC_ENCODER] = 10u;
    cfg->period_ms[PD_CYC_IQ] = 0u;
    cfg->period_ms[PD_CYC_BUS] = 100u;
    cfg->period_ms[PD_CYC_WHEEL_VEL] = 0u;
    cfg->cmd_timeout_ms = 200u;
}

void pd_proto_init(pd_proto_t *p, const pd_proto_config_t *cfg, const pd_backend_t *be, void *ctx)
{
    memset(p, 0, sizeof(*p));
    if (cfg) {
        p->cfg = *cfg;
    } else {
        pd_proto_default_config(&p->cfg);
    }
    if (p->cfg.base_node < PD_BASE_NODE_MIN || p->cfg.base_node > PD_BASE_NODE_MAX) {
        p->cfg.base_node = PD_DEFAULT_BASE_NODE;
    }
    p->be = be;
    p->ctx = ctx;
}

const pd_param_t *pd_proto_find_param(const pd_proto_t *p, uint16_t id)
{
    for (size_t i = 0; i < p->cfg.n_params; i++) {
        if (p->cfg.params[i].id == id) {
            return &p->cfg.params[i];
        }
    }
    return NULL;
}

/* ------------------------------------------------------------------ messages émis */

bool pd_proto_build_axis_msg(pd_proto_t *p, uint8_t axis, uint8_t cmd, pd_frame_t *out)
{
    if (axis >= PD_NUM_AXES) {
        return false;
    }
    pd_axis_status_t s;
    const uint8_t node = axis_node(p, axis);

    switch (cmd) {
    case PD_AX_HEARTBEAT:
        get_axis(p, axis, &s);
        frame_init(out, node, cmd, 8);
        pd_put_u32(&out->data[0], s.error);
        out->data[4] = s.state;
        out->data[5] = s.control_mode;
        out->data[6] = s.flags;
        out->data[7] = p->axis_seq[axis]++;
        return true;
    case PD_AX_ERROR:
        get_axis(p, axis, &s);
        frame_init(out, node, cmd, 8);
        pd_put_u32(&out->data[0], s.error);
        pd_put_u32(&out->data[4], s.disarm_reason);
        return true;
    case PD_AX_ENCODER_ESTIMATES:
        get_axis(p, axis, &s);
        frame_init(out, node, cmd, 8);
        pd_put_f32(&out->data[0], s.pos);
        pd_put_f32(&out->data[4], s.vel);
        return true;
    case PD_AX_IQ:
        get_axis(p, axis, &s);
        frame_init(out, node, cmd, 8);
        pd_put_f32(&out->data[0], s.iq_setpoint);
        pd_put_f32(&out->data[4], s.iq_measured);
        return true;
    default:
        return false;
    }
}

bool pd_proto_build_sys_msg(pd_proto_t *p, uint8_t cmd, pd_frame_t *out)
{
    pd_board_status_t b;
    pd_axis_status_t a0, a1;
    const uint8_t node = sys_node(p);

    switch (cmd) {
    case PD_SYS_HEARTBEAT:
        get_board(p, &b);
        get_axis(p, 0, &a0);
        get_axis(p, 1, &a1);
        frame_init(out, node, cmd, 8);
        pd_put_u32(&out->data[0], b.error);
        out->data[4] = b.state;
        out->data[5] = a0.state;
        out->data[6] = a1.state;
        out->data[7] = p->sys_seq++;
        return true;
    case PD_SYS_ERROR:
        get_board(p, &b);
        frame_init(out, node, cmd, 8);
        pd_put_u32(&out->data[0], b.error);
        pd_put_u32(&out->data[4], b.last_disarm_reason);
        return true;
    case PD_SYS_VERSION:
        frame_init(out, node, cmd, 8);
        out->data[0] = (uint8_t)PD_PROTO_VERSION;
        out->data[1] = p->cfg.version.hw_rev;
        out->data[2] = p->cfg.version.fw_major;
        out->data[3] = p->cfg.version.fw_minor;
        out->data[4] = p->cfg.version.fw_patch;
        out->data[5] = (uint8_t)(p->cfg.version.git_hash);
        out->data[6] = (uint8_t)(p->cfg.version.git_hash >> 8);
        out->data[7] = (uint8_t)(p->cfg.version.git_hash >> 16);
        return true;
    case PD_SYS_WHEEL_VEL:
    case PD_SYS_WHEEL_POS:
        get_axis(p, 0, &a0);
        get_axis(p, 1, &a1);
        frame_init(out, node, cmd, 8);
        pd_put_f32(&out->data[0], cmd == PD_SYS_WHEEL_VEL ? a0.vel : a0.pos);
        pd_put_f32(&out->data[4], cmd == PD_SYS_WHEEL_VEL ? a1.vel : a1.pos);
        return true;
    case PD_SYS_BUS:
        get_board(p, &b);
        frame_init(out, node, cmd, 8);
        pd_put_f32(&out->data[0], b.vbus);
        pd_put_f32(&out->data[4], b.ibus);
        return true;
    default:
        return false;
    }
}

/* ------------------------------------------------------------------ paramètres */

static pd_status_t param_read(const pd_param_t *prm, uint8_t value[4])
{
    switch (prm->type) {
    case PD_T_U32: pd_put_u32(value, *(const uint32_t *)prm->ptr); return PD_OK;
    case PD_T_I32: pd_put_u32(value, (uint32_t)*(const int32_t *)prm->ptr); return PD_OK;
    case PD_T_F32: pd_put_f32(value, *(const float *)prm->ptr); return PD_OK;
    case PD_T_BOOL: pd_put_u32(value, *(const bool *)prm->ptr ? 1u : 0u); return PD_OK;
    default: return PD_E_TYPE;
    }
}

static pd_status_t check(pd_proto_t *p, const pd_param_t *prm, const void *v)
{
    return (p->be && p->be->param_check) ? p->be->param_check(p->ctx, prm, v) : PD_OK;
}

static pd_status_t param_write(pd_proto_t *p, const pd_param_t *prm, uint8_t type, const uint8_t value[4])
{
    pd_status_t st;
    if (prm->flags & PD_PF_RO) {
        return PD_E_READ_ONLY;
    }
    if (type != prm->type) {
        return PD_E_TYPE;
    }
    if ((prm->flags & PD_PF_DISARMED_ONLY) && any_axis_armed(p)) {
        return PD_E_BUSY;
    }
    switch (prm->type) {
    case PD_T_U32: {
        const uint32_t v = pd_get_u32(value);
        if ((double)v < prm->min || (double)v > prm->max) return PD_E_RANGE;
        if ((st = check(p, prm, &v)) != PD_OK) return st;
        *(uint32_t *)prm->ptr = v;
        break;
    }
    case PD_T_I32: {
        const int32_t v = (int32_t)pd_get_u32(value);
        if ((double)v < prm->min || (double)v > prm->max) return PD_E_RANGE;
        if ((st = check(p, prm, &v)) != PD_OK) return st;
        *(int32_t *)prm->ptr = v;
        break;
    }
    case PD_T_F32: {
        const float v = pd_get_f32(value);
        if (!finite_f(v) || (double)v < prm->min || (double)v > prm->max) return PD_E_RANGE;
        if ((st = check(p, prm, &v)) != PD_OK) return st;
        *(float *)prm->ptr = v;
        break;
    }
    case PD_T_BOOL: {
        const uint32_t v = pd_get_u32(value);
        if (v > 1u) return PD_E_RANGE;
        const bool bv = (v != 0u);
        if ((st = check(p, prm, &bv)) != PD_OK) return st;
        *(bool *)prm->ptr = bv;
        break;
    }
    default:
        return PD_E_TYPE;
    }
    if (p->be && p->be->param_changed) {
        p->be->param_changed(p->ctx, prm);
    }
    return PD_OK;
}

static void handle_param_access(pd_proto_t *p, const pd_frame_t *f)
{
    const uint8_t op = f->data[0];
    const uint16_t id = pd_get_u16(&f->data[1]);
    const uint8_t type = f->data[3];
    const pd_param_t *prm = pd_proto_find_param(p, id);

    pd_frame_t r;
    frame_init(&r, sys_node(p), PD_SYS_PARAM_REPLY, 8);
    pd_put_u16(&r.data[1], id);
    r.data[3] = type;

    pd_status_t st;
    if (prm == NULL) {
        st = PD_E_UNKNOWN_ID;
    } else if (op == PD_PARAM_OP_READ) {
        st = PD_OK;
    } else if (op == PD_PARAM_OP_WRITE) {
        st = param_write(p, prm, type, &f->data[4]);
    } else {
        st = PD_E_OPCODE;
    }
    /* La réponse porte toujours la valeur courante (relue après une écriture). */
    if (prm != NULL) {
        r.data[3] = prm->type;
        (void)param_read(prm, &r.data[4]);
    }
    r.data[0] = (uint8_t)st;
    send(p, &r);
}

/* ------------------------------------------------------------------ réception */

static bool expect_len(pd_proto_t *p, const pd_frame_t *f, uint8_t len)
{
    if (f->len != len) {
        p->stats.rx_bad_len++;
        return false;
    }
    return true;
}

static void reply_axis(pd_proto_t *p, uint8_t axis, uint8_t cmd)
{
    pd_frame_t r;
    if (pd_proto_build_axis_msg(p, axis, cmd, &r)) {
        send(p, &r);
    }
}

static void reply_sys(pd_proto_t *p, uint8_t cmd)
{
    pd_frame_t r;
    if (pd_proto_build_sys_msg(p, cmd, &r)) {
        send(p, &r);
    }
}

static void handle_axis(pd_proto_t *p, uint8_t axis, uint8_t cmd, const pd_frame_t *f, uint32_t now)
{
    const pd_backend_t *be = p->be;
    const uint8_t *d = f->data;

    switch (cmd) {
    /* Demandes : la trame vide demande le message correspondant. */
    case PD_AX_HEARTBEAT:
    case PD_AX_ERROR:
    case PD_AX_ENCODER_ESTIMATES:
    case PD_AX_IQ:
        if (expect_len(p, f, 0)) reply_axis(p, axis, cmd);
        return;

    case PD_AX_ESTOP:
        p->wd_active[axis] = false;
        if (be->estop) be->estop(p->ctx, axis);
        return;
    case PD_AX_CLEAR_ERRORS:
        if (be->clear_errors) be->clear_errors(p->ctx, axis);
        return;

    case PD_AX_SET_STATE: {
        if (!expect_len(p, f, 4)) return;
        const uint32_t state = pd_get_u32(d);
        const pd_status_t st = be->set_state ? be->set_state(p->ctx, axis, state) : PD_E_UNSUPPORTED;
        if (st == PD_OK && state == PD_STATE_CLOSED_LOOP) {
            wd_feed(p, axis, now);
        } else if (st == PD_OK) {
            p->wd_active[axis] = false;
        }
        return;
    }
    case PD_AX_SET_CONTROLLER_MODE:
        if (!expect_len(p, f, 8)) return;
        if (be->set_controller_mode) (void)be->set_controller_mode(p->ctx, axis, pd_get_u32(d), pd_get_u32(d + 4));
        return;

    case PD_AX_SET_INPUT_POS: {
        if (!expect_len(p, f, 8)) return;
        const float pos = pd_get_f32(d);
        const float vel_ff = (float)(int16_t)pd_get_u16(d + 4) * 0.001f;
        const float torque_ff = (float)(int16_t)pd_get_u16(d + 6) * 0.001f;
        if (!finite_f(pos)) { p->stats.rx_invalid++; return; }
        wd_feed(p, axis, now);
        if (be->set_input_pos) be->set_input_pos(p->ctx, axis, pos, vel_ff, torque_ff);
        return;
    }
    case PD_AX_SET_INPUT_VEL: {
        if (!expect_len(p, f, 8)) return;
        const float vel = pd_get_f32(d), torque_ff = pd_get_f32(d + 4);
        if (!finite_f(vel) || !finite_f(torque_ff)) { p->stats.rx_invalid++; return; }
        wd_feed(p, axis, now);
        if (be->set_input_vel) be->set_input_vel(p->ctx, axis, vel, torque_ff);
        return;
    }
    case PD_AX_SET_INPUT_TORQUE: {
        if (!expect_len(p, f, 4)) return;
        const float torque = pd_get_f32(d);
        if (!finite_f(torque)) { p->stats.rx_invalid++; return; }
        wd_feed(p, axis, now);
        if (be->set_input_torque) be->set_input_torque(p->ctx, axis, torque);
        return;
    }
    case PD_AX_SET_LIMITS: {
        if (!expect_len(p, f, 8)) return;
        const float vl = pd_get_f32(d), cl = pd_get_f32(d + 4);
        if (!finite_f(vl) || !finite_f(cl) || vl < 0.0f || cl < 0.0f) { p->stats.rx_invalid++; return; }
        if (be->set_limits) be->set_limits(p->ctx, axis, vl, cl);
        return;
    }
    case PD_AX_SET_POS_GAIN: {
        if (!expect_len(p, f, 4)) return;
        const float g = pd_get_f32(d);
        if (!finite_f(g) || g < 0.0f) { p->stats.rx_invalid++; return; }
        if (be->set_pos_gain) be->set_pos_gain(p->ctx, axis, g);
        return;
    }
    case PD_AX_SET_VEL_GAINS: {
        if (!expect_len(p, f, 8)) return;
        const float g = pd_get_f32(d), gi = pd_get_f32(d + 4);
        if (!finite_f(g) || !finite_f(gi) || g < 0.0f || gi < 0.0f) { p->stats.rx_invalid++; return; }
        if (be->set_vel_gains) be->set_vel_gains(p->ctx, axis, g, gi);
        return;
    }
    default:
        p->stats.rx_unknown++;
        return;
    }
}

static void handle_sys(pd_proto_t *p, uint8_t cmd, const pd_frame_t *f, uint32_t now)
{
    const pd_backend_t *be = p->be;
    const uint8_t *d = f->data;

    switch (cmd) {
    case PD_SYS_HEARTBEAT:
    case PD_SYS_ERROR:
    case PD_SYS_VERSION:
    case PD_SYS_WHEEL_VEL:
    case PD_SYS_WHEEL_POS:
    case PD_SYS_BUS:
        if (expect_len(p, f, 0)) reply_sys(p, cmd);
        return;

    case PD_SYS_ESTOP:
        p->wd_active[0] = p->wd_active[1] = false;
        if (be->estop) be->estop(p->ctx, -1);
        return;
    case PD_SYS_CLEAR_ERRORS:
        if (be->clear_errors) be->clear_errors(p->ctx, -1);
        return;

    case PD_SYS_PARAM_ACCESS:
        if (expect_len(p, f, 8)) handle_param_access(p, f);
        return;

    case PD_SYS_SET_TORQUE_BOTH:
    case PD_SYS_SET_VEL_BOTH: {
        if (!expect_len(p, f, 8)) return;
        const float v0 = pd_get_f32(d), v1 = pd_get_f32(d + 4);
        if (!finite_f(v0) || !finite_f(v1)) { p->stats.rx_invalid++; return; }
        wd_feed(p, 0, now);
        wd_feed(p, 1, now);
        if (cmd == PD_SYS_SET_TORQUE_BOTH) {
            if (be->set_input_torque) { be->set_input_torque(p->ctx, 0, v0); be->set_input_torque(p->ctx, 1, v1); }
        } else {
            if (be->set_input_vel) { be->set_input_vel(p->ctx, 0, v0, 0.0f); be->set_input_vel(p->ctx, 1, v1, 0.0f); }
        }
        return;
    }

    case PD_SYS_STORAGE: {
        if (!expect_len(p, f, 8)) return;
        const uint8_t op = d[0];
        pd_status_t st;
        if (pd_get_u32(d + 4) != PD_KEY) {
            st = PD_E_KEY;
        } else if (op != PD_STORAGE_SAVE && op != PD_STORAGE_ERASE) {
            st = PD_E_OPCODE;
        } else if (any_axis_armed(p)) {
            st = PD_E_BUSY;
        } else {
            st = be->storage ? be->storage(p->ctx, op) : PD_E_UNSUPPORTED;
        }
        pd_frame_t r;
        frame_init(&r, sys_node(p), PD_SYS_STORAGE_RESULT, 2);
        r.data[0] = op;
        r.data[1] = (uint8_t)st;
        send(p, &r);
        return;
    }

    case PD_SYS_REBOOT:
        if (!expect_len(p, f, 8)) return;
        if (pd_get_u32(d + 4) != PD_KEY || any_axis_armed(p)) return;
        if (be->reboot) be->reboot(p->ctx, d[0]);
        return;

    default:
        p->stats.rx_unknown++;
        return;
    }
}

bool pd_proto_handle_rx(pd_proto_t *p, const pd_frame_t *f, uint32_t now_ms)
{
    if (f == NULL || f->id > 0x7FFu || f->len > 8u || p->be == NULL) {
        return false;
    }
    const uint8_t node = PD_CAN_NODE(f->id);
    const uint8_t cmd = PD_CAN_CMD(f->id);
    const uint32_t base = p->cfg.base_node;
    if (node < base || node >= base + PD_NODES_PER_BOARD) {
        return false;
    }
    p->stats.rx_frames++;
    if (node == base) {
        handle_sys(p, cmd, f, now_ms);
    } else {
        handle_axis(p, (uint8_t)(node - base - 1u), cmd, f, now_ms);
    }
    return true;
}

/* ------------------------------------------------------------------ cycle */

static void emit_cyclic(pd_proto_t *p, pd_cyclic_t c)
{
    switch (c) {
    case PD_CYC_SYS_HEARTBEAT: reply_sys(p, PD_SYS_HEARTBEAT); break;
    case PD_CYC_BUS:           reply_sys(p, PD_SYS_BUS); break;
    case PD_CYC_WHEEL_VEL:     reply_sys(p, PD_SYS_WHEEL_VEL); break;
    case PD_CYC_AXIS_HEARTBEAT:
    case PD_CYC_ENCODER:
    case PD_CYC_IQ: {
        const uint8_t cmd = (c == PD_CYC_AXIS_HEARTBEAT) ? PD_AX_HEARTBEAT
                          : (c == PD_CYC_ENCODER)        ? PD_AX_ENCODER_ESTIMATES
                                                         : PD_AX_IQ;
        for (uint8_t a = 0; a < PD_NUM_AXES; a++) reply_axis(p, a, cmd);
        break;
    }
    default: break;
    }
}

void pd_proto_poll(pd_proto_t *p, uint32_t now_ms)
{
    if (p->be == NULL) {
        return;
    }
    if (!p->started) {
        for (int c = 0; c < PD_CYC_COUNT; c++) p->next_due[c] = now_ms;
        p->started = true;
    }

    /* Watchdog d'abord : un axe dont les consignes ont cessé est arrêté avant tout envoi. */
    if (p->cfg.cmd_timeout_ms > 0u) {
        for (uint8_t a = 0; a < PD_NUM_AXES; a++) {
            if (!p->wd_active[a] || (now_ms - p->wd_last_ms[a]) <= p->cfg.cmd_timeout_ms) continue;
            p->wd_active[a] = false;
            pd_axis_status_t s;
            get_axis(p, a, &s);
            if (s.state == PD_STATE_CLOSED_LOOP) {
                p->stats.watchdog_trips++;
                if (p->be->watchdog_expired) p->be->watchdog_expired(p->ctx, a);
            }
        }
    }

    for (int c = 0; c < PD_CYC_COUNT; c++) {
        const uint32_t period = p->cfg.period_ms[c];
        if (period == 0u) {
            p->next_due[c] = now_ms; /* réactivé plus tard : part tout de suite */
            continue;
        }
        if (!due(now_ms, p->next_due[c])) continue;
        emit_cyclic(p, (pd_cyclic_t)c);
        p->next_due[c] += period;
        if (due(now_ms, p->next_due[c])) {
            p->next_due[c] = now_ms + period; /* retard (poll trop lent) : on ne rattrape pas en rafale */
        }
    }
}
