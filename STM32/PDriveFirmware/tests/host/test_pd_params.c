/**
 * @file test_pd_params.c
 * @brief Tests PC de la table des paramètres (limites de courant, couple, vitesse).
 */
#include <string.h>

#include "pd_params.h"
#include "pd_proto.h"
#include "test_harness.h"

static pd_proto_t P;
static pd_params_t PS;
static pd_frame_t LAST;
static int N_SENT;
static uint8_t STATE[2];

static bool k_send(void *ctx, const pd_frame_t *f) { (void)ctx; LAST = *f; N_SENT++; return true; }
static void k_get_axis(void *ctx, uint8_t axis, pd_axis_status_t *out)
{
    (void)ctx; memset(out, 0, sizeof(*out)); out->state = STATE[axis];
}
static pd_status_t k_check(void *ctx, const pd_param_t *prm, const void *v)
{
    (void)ctx; return pd_params_check(&PS, prm, v);
}
static const pd_backend_t BE = {.send = k_send, .get_axis = k_get_axis, .param_check = k_check};

static void setup(void)
{
    N_SENT = 0;
    STATE[0] = STATE[1] = PD_STATE_IDLE;
    pd_proto_init(&P, NULL, &BE, NULL); /* base 0x10 */
    pd_params_init(&PS, &P);
}

static uint8_t write_f32(uint16_t id, float v)
{
    pd_frame_t f;
    memset(&f, 0, sizeof(f));
    f.id = PD_CAN_ID(PD_DEFAULT_BASE_NODE, PD_SYS_PARAM_ACCESS);
    f.len = 8;
    f.data[0] = PD_PARAM_OP_WRITE;
    pd_put_u16(f.data + 1, id);
    f.data[3] = PD_T_F32;
    pd_put_f32(f.data + 4, v);
    pd_proto_handle_rx(&P, &f, 0);
    return LAST.data[0];
}

void test_params_table_complete(void)
{
    setup();
    TEST_ASSERT(P.cfg.n_params == PD_PARAMS_COUNT);
    for (unsigned a = 0; a < PD_NUM_AXES; a++) {
        for (unsigned n = 0; n < PD_PARAMS_AXIS_COUNT; n++) {
            const pd_param_t *prm = pd_proto_find_param(&P, PD_PID_AXIS(a, n));
            TEST_ASSERT(prm != NULL && prm->type == PD_T_F32 && (prm->flags & PD_PF_PERSIST));
        }
    }
    /* identifiants uniques */
    for (size_t i = 0; i < P.cfg.n_params; i++)
        for (size_t j = i + 1; j < P.cfg.n_params; j++)
            TEST_ASSERT(P.cfg.params[i].id != P.cfg.params[j].id);
    /* les défauts respectent les règles */
    for (unsigned a = 0; a < PD_NUM_AXES; a++) {
        TEST_ASSERT(PS.axis[a].current_limit < PS.axis[a].current_trip);
        TEST_ASSERT(PS.axis[a].vel_limit < PS.axis[a].vel_trip);
        TEST_ASSERT(PS.axis[a].current_trip <= PD_CURRENT_MAX_A);
    }
}

void test_params_write_limits(void)
{
    setup();
    TEST_ASSERT(write_f32(PD_PID_AXIS(1, PD_AXP_CURRENT_LIMIT), 2.0f) == PD_OK);
    TEST_ASSERT_NEAR(2.0f, PS.axis[1].current_limit, 1e-6f);
    TEST_ASSERT_NEAR(3.0f, PS.axis[0].current_limit, 1e-6f); /* l'autre axe n'a pas bougé */
    TEST_ASSERT(write_f32(PD_PID_AXIS(0, PD_AXP_TORQUE_LIMIT), 0.25f) == PD_OK);
    TEST_ASSERT_NEAR(0.25f, PS.axis[0].torque_limit, 1e-6f);
    TEST_ASSERT(write_f32(PD_PID_AXIS(0, PD_AXP_VEL_LIMIT), 12.0f) == PD_OK);
    TEST_ASSERT_NEAR(12.0f, PS.axis[0].vel_limit, 1e-6f);
}

void test_params_trip_above_limit(void)
{
    setup(); /* courant 3 / 7 A, vitesse 10 / 15 tr/s */
    TEST_ASSERT(write_f32(PD_PID_AXIS(0, PD_AXP_CURRENT_LIMIT), 7.0f) == PD_E_RANGE);  /* = seuil */
    TEST_ASSERT(write_f32(PD_PID_AXIS(0, PD_AXP_CURRENT_TRIP), 2.5f) == PD_E_RANGE);   /* < limite */
    TEST_ASSERT(write_f32(PD_PID_AXIS(0, PD_AXP_VEL_LIMIT), 20.0f) == PD_E_RANGE);
    TEST_ASSERT(write_f32(PD_PID_AXIS(0, PD_AXP_VEL_TRIP), 10.0f) == PD_E_RANGE);
    TEST_ASSERT_NEAR(3.0f, PS.axis[0].current_limit, 1e-6f);
    TEST_ASSERT_NEAR(15.0f, PS.axis[0].vel_trip, 1e-6f);
    /* dans le bon ordre, on peut monter les deux */
    TEST_ASSERT(write_f32(PD_PID_AXIS(0, PD_AXP_VEL_TRIP), 30.0f) == PD_OK);
    TEST_ASSERT(write_f32(PD_PID_AXIS(0, PD_AXP_VEL_LIMIT), 20.0f) == PD_OK);
}

void test_params_physical_bounds(void)
{
    setup();
    TEST_ASSERT(write_f32(PD_PID_AXIS(0, PD_AXP_CURRENT_TRIP), 9.0f) == PD_E_RANGE); /* > 8 A */
    TEST_ASSERT(write_f32(PD_PID_AXIS(0, PD_AXP_TORQUE_LIMIT), -1.0f) == PD_E_RANGE);
}

void test_params_torque_constant_disarmed_only(void)
{
    setup();
    STATE[1] = PD_STATE_CLOSED_LOOP;
    TEST_ASSERT(write_f32(PD_PID_AXIS(0, PD_AXP_TORQUE_CONSTANT), 0.05f) == PD_E_BUSY);
    TEST_ASSERT(write_f32(PD_PID_AXIS(0, PD_AXP_CURRENT_LIMIT), 2.0f) == PD_OK); /* limites : à chaud */
    STATE[1] = PD_STATE_IDLE;
    TEST_ASSERT(write_f32(PD_PID_AXIS(0, PD_AXP_TORQUE_CONSTANT), 0.05f) == PD_OK);
}

void test_params_iq_limit(void)
{
    pd_axis_limits_t l;
    pd_axis_limits_default(&l);
    TEST_ASSERT_NEAR(3.0f, pd_axis_iq_limit(&l), 1e-6f);   /* Kt inconnue : courant seul */
    l.torque_constant = 0.1f;                              /* 0,5 N·m / 0,1 = 5 A > 3 A */
    TEST_ASSERT_NEAR(3.0f, pd_axis_iq_limit(&l), 1e-6f);
    l.torque_limit = 0.2f;                                 /* 2 A < 3 A : le couple limite */
    TEST_ASSERT_NEAR(2.0f, pd_axis_iq_limit(&l), 1e-6f);
}

void test_params_cmd_timeout_and_period(void)
{
    setup();
    pd_frame_t f;
    memset(&f, 0, sizeof(f));
    f.id = PD_CAN_ID(PD_DEFAULT_BASE_NODE, PD_SYS_PARAM_ACCESS);
    f.len = 8;
    f.data[0] = PD_PARAM_OP_WRITE;
    pd_put_u16(f.data + 1, (uint16_t)(PD_PID_PERIOD_BASE + PD_CYC_ENCODER));
    f.data[3] = PD_T_U32;
    pd_put_u32(f.data + 4, 5);
    pd_proto_handle_rx(&P, &f, 0);
    TEST_ASSERT(LAST.data[0] == PD_OK && P.cfg.period_ms[PD_CYC_ENCODER] == 5);
    pd_put_u16(f.data + 1, PD_PID_CMD_TIMEOUT_MS);
    pd_put_u32(f.data + 4, 50);
    pd_proto_handle_rx(&P, &f, 0);
    TEST_ASSERT(LAST.data[0] == PD_OK && P.cfg.cmd_timeout_ms == 50);
}
