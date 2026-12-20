/**
 * @file test_pd_proto.c
 * @brief Tests PC du protocole PDrive (pd_proto.c, pd_link.c).
 */
#include <string.h>

#include "pd_link.h"
#include "pd_proto.h"
#include "test_harness.h"

/* ------------------------------------------------------------------ faux backend */

#define MAX_SENT 64

typedef struct {
    pd_frame_t sent[MAX_SENT];
    int n_sent;
    pd_axis_status_t axis[2];
    pd_board_status_t board;
    /* dernières consignes reçues */
    int last_axis;
    float a, b, c;
    int calls_torque, calls_vel, calls_pos, estop_axis, estops, clears, wd_axis, wd_trips;
    uint32_t last_state;
    uint8_t storage_op, reboot_action;
    int storage_calls, reboot_calls, param_changes;
} fake_t;

static fake_t F;

static bool fk_send(void *ctx, const pd_frame_t *f)
{
    fake_t *k = ctx;
    if (k->n_sent < MAX_SENT) k->sent[k->n_sent++] = *f;
    return true;
}
static void fk_get_axis(void *ctx, uint8_t axis, pd_axis_status_t *out) { *out = ((fake_t *)ctx)->axis[axis]; }
static void fk_get_board(void *ctx, pd_board_status_t *out) { *out = ((fake_t *)ctx)->board; }
static pd_status_t fk_set_state(void *ctx, uint8_t axis, uint32_t state)
{
    fake_t *k = ctx;
    k->last_axis = axis;
    k->last_state = state;
    k->axis[axis].state = (uint8_t)state;
    return PD_OK;
}
static void fk_pos(void *ctx, uint8_t axis, float p, float v, float t)
{
    fake_t *k = ctx; k->last_axis = axis; k->a = p; k->b = v; k->c = t; k->calls_pos++;
}
static void fk_vel(void *ctx, uint8_t axis, float v, float t)
{
    fake_t *k = ctx; k->last_axis = axis; k->a = v; k->b = t; k->calls_vel++;
}
static void fk_torque(void *ctx, uint8_t axis, float t)
{
    fake_t *k = ctx; k->last_axis = axis; k->a = t; k->calls_torque++;
}
static void fk_estop(void *ctx, int axis) { fake_t *k = ctx; k->estop_axis = axis; k->estops++; }
static void fk_clear(void *ctx, int axis) { fake_t *k = ctx; k->last_axis = axis; k->clears++; }
static void fk_wd(void *ctx, uint8_t axis)
{
    fake_t *k = ctx; k->wd_axis = axis; k->wd_trips++; k->axis[axis].state = PD_STATE_IDLE;
}
static pd_status_t fk_storage(void *ctx, uint8_t op)
{
    fake_t *k = ctx; k->storage_op = op; k->storage_calls++; return PD_OK;
}
static void fk_reboot(void *ctx, uint8_t action) { fake_t *k = ctx; k->reboot_action = action; k->reboot_calls++; }
static void fk_param_changed(void *ctx, const pd_param_t *prm) { (void)prm; ((fake_t *)ctx)->param_changes++; }

static const pd_backend_t BE = {
    .send = fk_send, .get_axis = fk_get_axis, .get_board = fk_get_board, .set_state = fk_set_state,
    .set_input_pos = fk_pos, .set_input_vel = fk_vel, .set_input_torque = fk_torque,
    .estop = fk_estop, .clear_errors = fk_clear, .watchdog_expired = fk_wd,
    .storage = fk_storage, .reboot = fk_reboot, .param_changed = fk_param_changed,
};

/* paramètres de test */
static uint32_t P_U32 = 5;
static float P_F32 = 1.5f;
static bool P_BOOL = false;
static uint32_t P_RO = 42;
static float P_ARMED = 0.0f;
static const pd_param_t PARAMS[] = {
    {0x0001, PD_T_U32, PD_PF_PERSIST, &P_U32, 0, 100, "u32"},
    {0x0002, PD_T_F32, 0, &P_F32, -10, 10, "f32"},
    {0x0003, PD_T_BOOL, 0, &P_BOOL, 0, 1, "bool"},
    {0x0004, PD_T_U32, PD_PF_RO, &P_RO, 0, 1000, "ro"},
    {0x0005, PD_T_F32, PD_PF_DISARMED_ONLY, &P_ARMED, 0, 100, "disarmed_only"},
};

static pd_proto_t P;
#define BASE 0x10u

static void setup(void)
{
    memset(&F, 0, sizeof(F));
    F.axis[0].state = F.axis[1].state = PD_STATE_IDLE;
    P_U32 = 5; P_F32 = 1.5f; P_BOOL = false; P_ARMED = 0.0f;
    pd_proto_config_t cfg;
    pd_proto_default_config(&cfg);
    cfg.base_node = BASE;
    for (int i = 0; i < PD_CYC_COUNT; i++) cfg.period_ms[i] = 0; /* silencieux sauf test dédié */
    cfg.cmd_timeout_ms = 100;
    cfg.params = PARAMS;
    cfg.n_params = sizeof(PARAMS) / sizeof(PARAMS[0]);
    cfg.version = (pd_version_t){.hw_rev = 2, .fw_major = 0, .fw_minor = 3, .fw_patch = 7, .git_hash = 0xABCDEF12u};
    pd_proto_init(&P, &cfg, &BE, &F);
}

static pd_frame_t mk(uint8_t node, uint8_t cmd, uint8_t len)
{
    pd_frame_t f;
    memset(&f, 0, sizeof(f));
    f.id = PD_CAN_ID(node, cmd);
    f.len = len;
    return f;
}

static bool rx(pd_frame_t f, uint32_t now) { return pd_proto_handle_rx(&P, &f, now); }

/* ------------------------------------------------------------------ identifiants */

void test_pd_id_layout(void)
{
    TEST_ASSERT(PD_CAN_ID(0x10, 0x0D) == ((0x10 << 5) | 0x0D));
    TEST_ASSERT(PD_CAN_ID(0x3F, 0x1F) == 0x7FF);
    TEST_ASSERT(PD_CAN_NODE(0x7FF) == 0x3F && PD_CAN_CMD(0x7FF) == 0x1F);
    TEST_ASSERT(PD_CAN_NODE(PD_CAN_ID(0x11, 0x0E)) == 0x11);
}

void test_pd_ignores_other_nodes(void)
{
    setup();
    TEST_ASSERT(!rx(mk(BASE - 1, PD_AX_SET_INPUT_TORQUE, 4), 0));
    TEST_ASSERT(!rx(mk(BASE + 3, PD_AX_SET_INPUT_TORQUE, 4), 0));
    TEST_ASSERT(rx(mk(BASE + 2, PD_AX_HEARTBEAT, 0), 0));
    TEST_ASSERT(P.stats.rx_frames == 1);
}

/* ------------------------------------------------------------------ consignes d'axe */

void test_pd_set_input_vel(void)
{
    setup();
    pd_frame_t f = mk(BASE + 2, PD_AX_SET_INPUT_VEL, 8);
    pd_put_f32(f.data, 3.25f);
    pd_put_f32(f.data + 4, -0.5f);
    TEST_ASSERT(rx(f, 0));
    TEST_ASSERT(F.calls_vel == 1 && F.last_axis == 1);
    TEST_ASSERT_NEAR(3.25f, F.a, 1e-6f);
    TEST_ASSERT_NEAR(-0.5f, F.b, 1e-6f);
}

void test_pd_set_input_pos_scaling(void)
{
    setup();
    pd_frame_t f = mk(BASE + 1, PD_AX_SET_INPUT_POS, 8);
    pd_put_f32(f.data, 12.5f);
    pd_put_u16(f.data + 4, (uint16_t)(int16_t)-1500); /* -1,5 tr/s */
    pd_put_u16(f.data + 6, (uint16_t)(int16_t)250);   /* 0,25 N·m */
    rx(f, 0);
    TEST_ASSERT(F.calls_pos == 1 && F.last_axis == 0);
    TEST_ASSERT_NEAR(12.5f, F.a, 1e-6f);
    TEST_ASSERT_NEAR(-1.5f, F.b, 1e-6f);
    TEST_ASSERT_NEAR(0.25f, F.c, 1e-6f);
}

void test_pd_rejects_bad_len_and_nan(void)
{
    setup();
    pd_frame_t f = mk(BASE + 1, PD_AX_SET_INPUT_TORQUE, 3);
    rx(f, 0);
    TEST_ASSERT(F.calls_torque == 0 && P.stats.rx_bad_len == 1);
    f = mk(BASE + 1, PD_AX_SET_INPUT_TORQUE, 4);
    pd_put_u32(f.data, 0x7FC00000u); /* NaN */
    rx(f, 0);
    TEST_ASSERT(F.calls_torque == 0 && P.stats.rx_invalid == 1);
    pd_put_u32(f.data, 0x7F800000u); /* +inf */
    rx(f, 0);
    TEST_ASSERT(F.calls_torque == 0 && P.stats.rx_invalid == 2);
    rx(mk(BASE + 1, 0x1C, 0), 0); /* commande inconnue */
    TEST_ASSERT(P.stats.rx_unknown == 1);
}

void test_pd_torque_both(void)
{
    setup();
    pd_frame_t f = mk(BASE, PD_SYS_SET_TORQUE_BOTH, 8);
    pd_put_f32(f.data, 0.1f);
    pd_put_f32(f.data + 4, -0.2f);
    rx(f, 0);
    TEST_ASSERT(F.calls_torque == 2);
    TEST_ASSERT(F.last_axis == 1);
    TEST_ASSERT_NEAR(-0.2f, F.a, 1e-6f);
}

void test_pd_estop_and_clear(void)
{
    setup();
    rx(mk(BASE + 2, PD_AX_ESTOP, 0), 0);
    TEST_ASSERT(F.estops == 1 && F.estop_axis == 1);
    rx(mk(BASE, PD_SYS_ESTOP, 0), 0);
    TEST_ASSERT(F.estops == 2 && F.estop_axis == -1);
    rx(mk(BASE, PD_SYS_CLEAR_ERRORS, 0), 0);
    TEST_ASSERT(F.clears == 1 && F.last_axis == -1);
}

/* ------------------------------------------------------------------ demandes */

void test_pd_request_heartbeat(void)
{
    setup();
    F.axis[1].error = 0x01020304u;
    F.axis[1].state = PD_STATE_CLOSED_LOOP;
    F.axis[1].control_mode = PD_CTRL_TORQUE;
    rx(mk(BASE + 2, PD_AX_HEARTBEAT, 0), 0);
    rx(mk(BASE + 2, PD_AX_HEARTBEAT, 0), 0);
    TEST_ASSERT(F.n_sent == 2);
    const pd_frame_t *r = &F.sent[0];
    TEST_ASSERT(r->id == PD_CAN_ID(BASE + 2, PD_AX_HEARTBEAT) && r->len == 8);
    TEST_ASSERT(pd_get_u32(r->data) == 0x01020304u);
    TEST_ASSERT(r->data[4] == PD_STATE_CLOSED_LOOP && r->data[5] == PD_CTRL_TORQUE);
    TEST_ASSERT(F.sent[1].data[7] == (uint8_t)(r->data[7] + 1)); /* compteur de séquence */
    /* une demande avec des données est refusée */
    rx(mk(BASE + 2, PD_AX_HEARTBEAT, 2), 0);
    TEST_ASSERT(F.n_sent == 2 && P.stats.rx_bad_len == 1);
}

void test_pd_request_version_and_bus(void)
{
    setup();
    F.board.vbus = 15.2f;
    F.board.ibus = 1.25f;
    rx(mk(BASE, PD_SYS_VERSION, 0), 0);
    rx(mk(BASE, PD_SYS_BUS, 0), 0);
    TEST_ASSERT(F.n_sent == 2);
    const uint8_t *v = F.sent[0].data;
    TEST_ASSERT(v[0] == PD_PROTO_VERSION && v[1] == 2 && v[2] == 0 && v[3] == 3 && v[4] == 7);
    TEST_ASSERT(v[5] == 0x12 && v[6] == 0xEF && v[7] == 0xCD);
    TEST_ASSERT_NEAR(15.2f, pd_get_f32(F.sent[1].data), 1e-6f);
    TEST_ASSERT_NEAR(1.25f, pd_get_f32(F.sent[1].data + 4), 1e-6f);
}

/* ------------------------------------------------------------------ paramètres */

static const pd_frame_t *param_access(uint8_t op, uint16_t id, uint8_t type, uint32_t value)
{
    pd_frame_t f = mk(BASE, PD_SYS_PARAM_ACCESS, 8);
    f.data[0] = op;
    pd_put_u16(f.data + 1, id);
    f.data[3] = type;
    pd_put_u32(f.data + 4, value);
    const int before = F.n_sent;
    rx(f, 0);
    return (F.n_sent == before + 1) ? &F.sent[F.n_sent - 1] : NULL;
}

static uint32_t f2u(float x) { uint8_t b[4]; pd_put_f32(b, x); return pd_get_u32(b); }

void test_pd_param_read_write(void)
{
    setup();
    const pd_frame_t *r = param_access(PD_PARAM_OP_READ, 0x0001, PD_T_U32, 0);
    TEST_ASSERT(r && r->id == PD_CAN_ID(BASE, PD_SYS_PARAM_REPLY));
    TEST_ASSERT(r && r->data[0] == PD_OK && pd_get_u16(r->data + 1) == 1 && pd_get_u32(r->data + 4) == 5);

    r = param_access(PD_PARAM_OP_WRITE, 0x0001, PD_T_U32, 77);
    TEST_ASSERT(r && r->data[0] == PD_OK && pd_get_u32(r->data + 4) == 77 && P_U32 == 77);
    TEST_ASSERT(F.param_changes == 1);

    r = param_access(PD_PARAM_OP_WRITE, 0x0002, PD_T_F32, f2u(-2.5f));
    TEST_ASSERT(r && r->data[0] == PD_OK);
    TEST_ASSERT_NEAR(-2.5f, P_F32, 1e-6f);

    r = param_access(PD_PARAM_OP_WRITE, 0x0003, PD_T_BOOL, 1);
    TEST_ASSERT(r && r->data[0] == PD_OK && P_BOOL);
}

void test_pd_param_refusals(void)
{
    setup();
    const pd_frame_t *r = param_access(PD_PARAM_OP_READ, 0x0999, PD_T_U32, 0);
    TEST_ASSERT(r && r->data[0] == PD_E_UNKNOWN_ID);
    r = param_access(PD_PARAM_OP_WRITE, 0x0004, PD_T_U32, 1);
    TEST_ASSERT(r && r->data[0] == PD_E_READ_ONLY && P_RO == 42);
    r = param_access(PD_PARAM_OP_WRITE, 0x0001, PD_T_U32, 101);
    TEST_ASSERT(r && r->data[0] == PD_E_RANGE && P_U32 == 5 && pd_get_u32(r->data + 4) == 5);
    r = param_access(PD_PARAM_OP_WRITE, 0x0001, PD_T_F32, f2u(3.0f));
    TEST_ASSERT(r && r->data[0] == PD_E_TYPE && P_U32 == 5);
    r = param_access(PD_PARAM_OP_WRITE, 0x0002, PD_T_F32, 0x7FC00000u);
    TEST_ASSERT(r && r->data[0] == PD_E_RANGE);
    r = param_access(PD_PARAM_OP_WRITE, 0x0003, PD_T_BOOL, 2);
    TEST_ASSERT(r && r->data[0] == PD_E_RANGE);
    r = param_access(9, 0x0001, PD_T_U32, 0);
    TEST_ASSERT(r && r->data[0] == PD_E_OPCODE);
    F.axis[0].state = PD_STATE_CLOSED_LOOP;
    r = param_access(PD_PARAM_OP_WRITE, 0x0005, PD_T_F32, f2u(5.0f));
    TEST_ASSERT(r && r->data[0] == PD_E_BUSY && P_ARMED == 0.0f);
    TEST_ASSERT(F.param_changes == 0);
}

/* ------------------------------------------------------------------ stockage, redémarrage */

static pd_frame_t keyed(uint8_t cmd, uint8_t op, uint32_t key)
{
    pd_frame_t f = mk(BASE, cmd, 8);
    f.data[0] = op;
    pd_put_u32(f.data + 4, key);
    return f;
}

void test_pd_storage(void)
{
    setup();
    rx(keyed(PD_SYS_STORAGE, PD_STORAGE_SAVE, 0x12345678u), 0);
    TEST_ASSERT(F.storage_calls == 0 && F.sent[0].data[1] == PD_E_KEY);
    rx(keyed(PD_SYS_STORAGE, PD_STORAGE_SAVE, PD_KEY), 0);
    TEST_ASSERT(F.storage_calls == 1 && F.storage_op == PD_STORAGE_SAVE);
    TEST_ASSERT(F.sent[1].id == PD_CAN_ID(BASE, PD_SYS_STORAGE_RESULT) && F.sent[1].len == 2);
    TEST_ASSERT(F.sent[1].data[0] == PD_STORAGE_SAVE && F.sent[1].data[1] == PD_OK);
    F.axis[1].state = PD_STATE_CLOSED_LOOP;
    rx(keyed(PD_SYS_STORAGE, PD_STORAGE_SAVE, PD_KEY), 0);
    TEST_ASSERT(F.storage_calls == 1 && F.sent[2].data[1] == PD_E_BUSY);
}

void test_pd_reboot_needs_key_and_disarmed(void)
{
    setup();
    rx(keyed(PD_SYS_REBOOT, PD_REBOOT_DFU, 0), 0);
    TEST_ASSERT(F.reboot_calls == 0);
    F.axis[0].state = PD_STATE_CLOSED_LOOP;
    rx(keyed(PD_SYS_REBOOT, PD_REBOOT_DFU, PD_KEY), 0);
    TEST_ASSERT(F.reboot_calls == 0);
    F.axis[0].state = PD_STATE_IDLE;
    rx(keyed(PD_SYS_REBOOT, PD_REBOOT_DFU, PD_KEY), 0);
    TEST_ASSERT(F.reboot_calls == 1 && F.reboot_action == PD_REBOOT_DFU);
}

/* ------------------------------------------------------------------ watchdog */

static pd_frame_t torque_frame(uint8_t axis, float t)
{
    pd_frame_t f = mk(BASE + 1 + axis, PD_AX_SET_INPUT_TORQUE, 4);
    pd_put_f32(f.data, t);
    return f;
}

void test_pd_watchdog(void)
{
    setup();
    pd_frame_t s = mk(BASE + 1, PD_AX_SET_STATE, 4);
    pd_put_u32(s.data, PD_STATE_CLOSED_LOOP);
    rx(s, 1000);
    TEST_ASSERT(F.axis[0].state == PD_STATE_CLOSED_LOOP);
    pd_proto_poll(&P, 1050);
    rx(torque_frame(0, 0.1f), 1080);  /* consigne : relance le délai */
    pd_proto_poll(&P, 1150);          /* 70 ms depuis la consigne */
    TEST_ASSERT(F.wd_trips == 0);
    pd_proto_poll(&P, 1181);          /* 101 ms : expiré */
    TEST_ASSERT(F.wd_trips == 1 && F.wd_axis == 0 && P.stats.watchdog_trips == 1);
    pd_proto_poll(&P, 1500);          /* ne se redéclenche pas */
    TEST_ASSERT(F.wd_trips == 1);
}

void test_pd_watchdog_idle_axis_not_tripped(void)
{
    setup();
    rx(torque_frame(1, 0.1f), 0);   /* consigne alors que l'axe est au repos */
    pd_proto_poll(&P, 500);
    TEST_ASSERT(F.wd_trips == 0 && P.stats.watchdog_trips == 0);
}

void test_pd_watchdog_disabled(void)
{
    setup();
    P.cfg.cmd_timeout_ms = 0;
    F.axis[0].state = PD_STATE_CLOSED_LOOP;
    rx(torque_frame(0, 0.1f), 0);
    pd_proto_poll(&P, 10000);
    TEST_ASSERT(F.wd_trips == 0);
}

/* ------------------------------------------------------------------ messages cycliques */

static int count_id(uint16_t id)
{
    int n = 0;
    for (int i = 0; i < F.n_sent; i++) n += (F.sent[i].id == id);
    return n;
}

void test_pd_cyclic(void)
{
    setup();
    P.cfg.period_ms[PD_CYC_SYS_HEARTBEAT] = 100;
    P.cfg.period_ms[PD_CYC_ENCODER] = 10;
    for (uint32_t t = 0; t < 100; t++) pd_proto_poll(&P, t);
    TEST_ASSERT(count_id(PD_CAN_ID(BASE, PD_SYS_HEARTBEAT)) == 1);
    TEST_ASSERT(count_id(PD_CAN_ID(BASE + 1, PD_AX_ENCODER_ESTIMATES)) == 10);
    TEST_ASSERT(count_id(PD_CAN_ID(BASE + 2, PD_AX_ENCODER_ESTIMATES)) == 10);
    TEST_ASSERT(count_id(PD_CAN_ID(BASE, PD_SYS_BUS)) == 0); /* période 0 : désactivé */
}

void test_pd_cyclic_wraparound_and_no_burst(void)
{
    setup();
    P.cfg.period_ms[PD_CYC_SYS_HEARTBEAT] = 100;
    const uint32_t t0 = 0xFFFFFF00u; /* passage par 0 de l'horloge ms */
    for (uint32_t k = 0; k < 400; k++) pd_proto_poll(&P, t0 + k);
    TEST_ASSERT(count_id(PD_CAN_ID(BASE, PD_SYS_HEARTBEAT)) == 4);
    /* poll bloqué 1 s : un seul message au réveil, pas une rafale de 10 */
    F.n_sent = 0;
    pd_proto_poll(&P, t0 + 1400);
    TEST_ASSERT(count_id(PD_CAN_ID(BASE, PD_SYS_HEARTBEAT)) == 1);
}

/* ------------------------------------------------------------------ transport USB */

void test_pd_link_roundtrip(void)
{
    pd_frame_t f = mk(BASE + 1, PD_AX_SET_INPUT_VEL, 8);
    const uint8_t payload[8] = {0x00, 0x11, 0x00, 0x00, 0xFF, 0x00, 0x7F, 0x00}; /* beaucoup de zéros */
    memcpy(f.data, payload, 8);
    uint8_t buf[PD_LINK_ENCODED_MAX];
    const size_t n = pd_link_encode(&f, buf, sizeof(buf));
    TEST_ASSERT(n > 0 && n <= PD_LINK_ENCODED_MAX && buf[n - 1] == 0x00);
    for (size_t i = 0; i + 1 < n; i++) TEST_ASSERT(buf[i] != 0x00);

    pd_link_rx_t rxs;
    pd_link_rx_init(&rxs);
    pd_frame_t out;
    int got = 0;
    for (size_t i = 0; i < n; i++) got += pd_link_feed(&rxs, buf[i], &out);
    TEST_ASSERT(got == 1 && out.id == f.id && out.len == 8 && memcmp(out.data, payload, 8) == 0);

    pd_frame_t e = mk(BASE, PD_SYS_HEARTBEAT, 0); /* trame vide (demande) */
    const size_t m = pd_link_encode(&e, buf, sizeof(buf));
    got = 0;
    for (size_t i = 0; i < m; i++) got += pd_link_feed(&rxs, buf[i], &out);
    TEST_ASSERT(got == 1 && out.id == e.id && out.len == 0);
}

void test_pd_link_detects_errors_and_resyncs(void)
{
    pd_frame_t f = mk(BASE + 2, PD_AX_SET_INPUT_TORQUE, 4);
    pd_put_f32(f.data, 0.75f);
    uint8_t buf[PD_LINK_ENCODED_MAX];
    const size_t n = pd_link_encode(&f, buf, sizeof(buf));

    pd_link_rx_t rxs;
    pd_link_rx_init(&rxs);
    pd_frame_t out;

    /* chaque bit de chaque octet inversé tour à tour : aucune trame altérée ne doit passer */
    int got = 0, tried = 0;
    for (size_t i = 0; i + 1 < n; i++) {
        for (int bit = 0; bit < 8; bit++) {
            uint8_t bad[PD_LINK_ENCODED_MAX];
            memcpy(bad, buf, n);
            bad[i] ^= (uint8_t)(1u << bit);
            if (bad[i] == 0) continue; /* deviendrait un délimiteur : autre cas */
            tried++;
            for (size_t k = 0; k < n; k++) got += pd_link_feed(&rxs, bad[k], &out);
        }
    }
    TEST_ASSERT(tried > 40 && got == 0);
    TEST_ASSERT(rxs.crc_errors > 0 && (int)(rxs.crc_errors + rxs.format_errors) == tried);

    /* octets parasites puis une bonne trame : resynchronisation */
    const uint8_t junk[] = {0x55, 0x13, 0x99};
    for (size_t i = 0; i < sizeof(junk); i++) got += pd_link_feed(&rxs, junk[i], &out);
    got += pd_link_feed(&rxs, 0x00, &out); /* fin du paquet parasite */
    for (size_t i = 0; i < n; i++) got += pd_link_feed(&rxs, buf[i], &out);
    TEST_ASSERT(got == 1 && out.id == f.id);
    TEST_ASSERT_NEAR(0.75f, pd_get_f32(out.data), 1e-6f);

    /* paquet trop long sans délimiteur → rejeté, puis reprise */
    for (int i = 0; i < 100; i++) got += pd_link_feed(&rxs, 0x42, &out);
    got += pd_link_feed(&rxs, 0x00, &out);
    for (size_t i = 0; i < n; i++) got += pd_link_feed(&rxs, buf[i], &out);
    TEST_ASSERT(got == 2);
}

void test_pd_crc16_known_value(void)
{
    /* CRC-16/CCITT-FALSE de "123456789" = 0x29B1 */
    const uint8_t s[] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
    TEST_ASSERT(pd_crc16(s, sizeof(s)) == 0x29B1u);
}

/* ------------------------------------------------------------------ numérotation (spec §3–§5) */

void test_pd_command_numbers_match_spec(void)
{
    /* Figé : changer un numéro casse la compatibilité avec les autres équipements du bus. */
    TEST_ASSERT(PD_AX_ESTOP == 0x00 && PD_AX_CLEAR_ERRORS == 0x01 && PD_AX_SET_STATE == 0x02);
    TEST_ASSERT(PD_AX_HEARTBEAT == 0x03 && PD_AX_ERROR == 0x04);
    TEST_ASSERT(PD_AX_SET_INPUT_TORQUE == 0x08 && PD_AX_SET_INPUT_VEL == 0x09);
    TEST_ASSERT(PD_AX_SET_INPUT_POS == 0x0A && PD_AX_SET_CONTROLLER_MODE == 0x0B);
    TEST_ASSERT(PD_AX_ENCODER_ESTIMATES == 0x10 && PD_AX_IQ == 0x11);
    TEST_ASSERT(PD_AX_SET_LIMITS == 0x18 && PD_AX_SET_VEL_GAINS == 0x19 && PD_AX_SET_POS_GAIN == 0x1A);
    TEST_ASSERT(PD_SYS_ESTOP == 0x00 && PD_SYS_CLEAR_ERRORS == 0x01 && PD_SYS_HEARTBEAT == 0x03);
    TEST_ASSERT(PD_SYS_ERROR == 0x04 && PD_SYS_VERSION == 0x05);
    TEST_ASSERT(PD_SYS_SET_TORQUE_BOTH == 0x08 && PD_SYS_SET_VEL_BOTH == 0x09);
    TEST_ASSERT(PD_SYS_BUS == 0x10 && PD_SYS_WHEEL_VEL == 0x11 && PD_SYS_WHEEL_POS == 0x12);
    TEST_ASSERT(PD_SYS_PARAM_ACCESS == 0x18 && PD_SYS_PARAM_REPLY == 0x19 && PD_SYS_STORAGE == 0x1A);
    TEST_ASSERT(PD_SYS_STORAGE_RESULT == 0x1B && PD_SYS_REBOOT == 0x1C);
    TEST_ASSERT(PD_PROTO_VERSION == 2);
}

void test_pd_estop_has_top_priority(void)
{
    /* Plus petit identifiant = gagne l'arbitrage CAN : l'ESTOP système passe avant toute autre trame de la carte. */
    const uint16_t estop = PD_CAN_ID(BASE, PD_SYS_ESTOP);
    for (uint8_t node = BASE; node < BASE + PD_NODES_PER_BOARD; node++)
        for (uint8_t cmd = 0; cmd <= PD_CMD_MASK; cmd++)
            if (!(node == BASE && cmd == PD_SYS_ESTOP)) TEST_ASSERT(estop < PD_CAN_ID(node, cmd));
    /* et les consignes passent avant les mesures et les réglages */
    TEST_ASSERT(PD_CAN_ID(BASE + 1, PD_AX_SET_INPUT_TORQUE) < PD_CAN_ID(BASE + 1, PD_AX_ENCODER_ESTIMATES));
    TEST_ASSERT(PD_CAN_ID(BASE, PD_SYS_SET_TORQUE_BOTH) < PD_CAN_ID(BASE, PD_SYS_PARAM_ACCESS));
}

void test_pd_base_node_zero_refused(void)
{
    pd_proto_config_t cfg;
    pd_proto_default_config(&cfg);
    cfg.base_node = 0;
    pd_proto_t q;
    pd_proto_init(&q, &cfg, &BE, &F);
    TEST_ASSERT(q.cfg.base_node == PD_DEFAULT_BASE_NODE); /* jamais d'identifiant 0x000 */
}
