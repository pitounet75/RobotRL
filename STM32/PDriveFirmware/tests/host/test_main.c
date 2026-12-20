/**
 * @file test_main.c
 * @brief Tests PC de PDriveFirmware (sans carte).
 */
#include "test_harness.h"

void test_pd_id_layout(void);
void test_pd_ignores_other_nodes(void);
void test_pd_set_input_vel(void);
void test_pd_set_input_pos_scaling(void);
void test_pd_rejects_bad_len_and_nan(void);
void test_pd_torque_both(void);
void test_pd_estop_and_clear(void);
void test_pd_request_heartbeat(void);
void test_pd_request_version_and_bus(void);
void test_pd_param_read_write(void);
void test_pd_param_refusals(void);
void test_pd_storage(void);
void test_pd_reboot_needs_key_and_disarmed(void);
void test_pd_watchdog(void);
void test_pd_watchdog_idle_axis_not_tripped(void);
void test_pd_watchdog_disabled(void);
void test_pd_cyclic(void);
void test_pd_cyclic_wraparound_and_no_burst(void);
void test_pd_link_roundtrip(void);
void test_pd_link_detects_errors_and_resyncs(void);
void test_pd_crc16_known_value(void);
void test_pd_command_numbers_match_spec(void);
void test_pd_estop_has_top_priority(void);
void test_pd_base_node_zero_refused(void);

void test_params_table_complete(void);
void test_params_write_limits(void);
void test_params_trip_above_limit(void);
void test_params_physical_bounds(void);
void test_params_torque_constant_disarmed_only(void);
void test_params_iq_limit(void);
void test_params_cmd_timeout_and_period(void);


int g_tests_run;
int g_tests_failed;

int main(void)
{
    TEST_RUN(test_pd_id_layout);
    TEST_RUN(test_pd_ignores_other_nodes);
    TEST_RUN(test_pd_set_input_vel);
    TEST_RUN(test_pd_set_input_pos_scaling);
    TEST_RUN(test_pd_rejects_bad_len_and_nan);
    TEST_RUN(test_pd_torque_both);
    TEST_RUN(test_pd_estop_and_clear);
    TEST_RUN(test_pd_request_heartbeat);
    TEST_RUN(test_pd_request_version_and_bus);
    TEST_RUN(test_pd_param_read_write);
    TEST_RUN(test_pd_param_refusals);
    TEST_RUN(test_pd_storage);
    TEST_RUN(test_pd_reboot_needs_key_and_disarmed);
    TEST_RUN(test_pd_watchdog);
    TEST_RUN(test_pd_watchdog_idle_axis_not_tripped);
    TEST_RUN(test_pd_watchdog_disabled);
    TEST_RUN(test_pd_cyclic);
    TEST_RUN(test_pd_cyclic_wraparound_and_no_burst);
    TEST_RUN(test_pd_link_roundtrip);
    TEST_RUN(test_pd_link_detects_errors_and_resyncs);
    TEST_RUN(test_pd_crc16_known_value);
    TEST_RUN(test_pd_command_numbers_match_spec);
    TEST_RUN(test_pd_estop_has_top_priority);
    TEST_RUN(test_pd_base_node_zero_refused);

    TEST_RUN(test_params_table_complete);
    TEST_RUN(test_params_write_limits);
    TEST_RUN(test_params_trip_above_limit);
    TEST_RUN(test_params_physical_bounds);
    TEST_RUN(test_params_torque_constant_disarmed_only);
    TEST_RUN(test_params_iq_limit);
    TEST_RUN(test_params_cmd_timeout_and_period);

    return test_harness_summary();
}
