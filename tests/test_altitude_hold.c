/* test_altitude_hold.c
 *
 * Unity tests for the altitude-hold controller in
 * firmware-c/altitude_hold.c, traced to requirements.csv.
 *
 * Every test function has a REQ comment in the exact form
 * "REQ: LLR-xxx" immediately above it. Helpers and the run
 * function below are not tests and carry no REQ tag.
 *
 * Rules kept here:
 *   - Every test creates its own local AltHoldState and
 *     config. No shared global controller state.
 *   - Floats are compared with TEST_ASSERT_FLOAT_WITHIN,
 *     never with ==, except for exact 0.0 / 1.0 limits
 *     checked with a small tolerance as well.
 *   - Timestamps increase by 20 ms between samples unless
 *     a test is deliberately checking a gap, so no test
 *     accidentally trips the 100 ms stale rule.
 *   - Identical measured values are only repeated when a
 *     test is checking stuck counting; other tests vary
 *     the measurement so the stuck counter stays below 10.
 */

#include "unity.h"

#include "altitude_hold.h"

#include <stdint.h>

/* ---- helpers (not tests) ---- */

static AltHoldConfig MakeConfig(float kp, float ki, float kd,
                                float integrator_limit,
                                float output_min, float output_max)
{
    AltHoldConfig config;
    config.kp_1_per_m = kp;
    config.ki_1_per_m_s = ki;
    config.kd_s_per_m = kd;
    config.integrator_limit_m_s = integrator_limit;
    config.output_min_norm = output_min;
    config.output_max_norm = output_max;
    return config;
}

/* A config with wide output limits, for PID arithmetic tests
 * where the raw output must be observable, not clamped. */
static AltHoldConfig MakeWideConfig(float kp, float ki, float kd,
                                    float integrator_limit)
{
    return MakeConfig(kp, ki, kd, integrator_limit, -100.0f, 100.0f);
}

/* Feed `count` identical in-range, timely samples, 20 ms apart.
 * On return, *last_status holds the status of the last sample
 * and *out holds its output. */
static void FeedIdentical(AltHoldState *state,
                          const AltHoldConfig *config,
                          float setpoint_m, float measured_m,
                          uint32_t first_ts_ms, int count,
                          SensorStatus *last_status, float *out)
{
    int i;
    for (i = 0; i < count; i++) {
        *last_status = AltHold_Update(state, config, setpoint_m,
                                      measured_m,
                                      first_ts_ms + (uint32_t)(i * 20),
                                      out);
    }
}

/* Drive a controller that is already ACTIVE to FAILSAFE with
 * five consecutive out-of-range samples, 20 ms apart. */
static void DriveToFailsafe(AltHoldState *state,
                            const AltHoldConfig *config, float *out)
{
    SensorStatus status;
    int i;
    status = AltHold_Update(state, config, 100.0f, 90.0f, 0U, out);
    TEST_ASSERT_EQUAL_INT(SENSOR_OK, status);
    TEST_ASSERT_EQUAL_INT(ALT_MODE_ACTIVE, state->mode);
    for (i = 0; i < 5; i++) {
        status = AltHold_Update(state, config, 100.0f, -1.0f,
                                (uint32_t)(20 + i * 20), out);
        TEST_ASSERT_EQUAL_INT(SENSOR_OUT_OF_RANGE, status);
    }
    TEST_ASSERT_EQUAL_INT(ALT_MODE_FAILSAFE, state->mode);
}

/* ---- LLR-005: altitude range ---- */

/* REQ: LLR-005 */
void test_range_below_zero_returns_out_of_range(void)
{
    AltHoldState state;
    AltHoldConfig config = MakeWideConfig(0.1f, 0.0f, 0.0f, 10.0f);
    float out = 0.0f;
    SensorStatus status;

    AltHold_Init(&state);
    status = AltHold_Update(&state, &config, 100.0f, -1.0f, 0U, &out);
    TEST_ASSERT_EQUAL_INT(SENSOR_OUT_OF_RANGE, status);
    TEST_ASSERT_EQUAL_INT(ALT_MODE_INIT, state.mode);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.0f, out);
}

/* REQ: LLR-005 */
void test_range_above_1000_returns_out_of_range(void)
{
    AltHoldState state;
    AltHoldConfig config = MakeWideConfig(0.1f, 0.0f, 0.0f, 10.0f);
    float out = 0.0f;
    SensorStatus status;

    AltHold_Init(&state);
    status = AltHold_Update(&state, &config, 100.0f, 1001.0f, 0U, &out);
    TEST_ASSERT_EQUAL_INT(SENSOR_OUT_OF_RANGE, status);
    TEST_ASSERT_EQUAL_INT(ALT_MODE_INIT, state.mode);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.0f, out);
}

/* REQ: LLR-005 */
void test_range_exactly_zero_is_accepted(void)
{
    AltHoldState state;
    AltHoldConfig config = MakeWideConfig(0.1f, 0.0f, 0.0f, 10.0f);
    float out = 0.0f;
    SensorStatus status;

    AltHold_Init(&state);
    status = AltHold_Update(&state, &config, 0.0f, 0.0f, 0U, &out);
    TEST_ASSERT_EQUAL_INT(SENSOR_OK, status);
    TEST_ASSERT_EQUAL_INT(ALT_MODE_ACTIVE, state.mode);
}

/* REQ: LLR-005 */
void test_range_exactly_1000_is_accepted(void)
{
    AltHoldState state;
    AltHoldConfig config = MakeWideConfig(0.1f, 0.0f, 0.0f, 10.0f);
    float out = 0.0f;
    SensorStatus status;

    AltHold_Init(&state);
    status = AltHold_Update(&state, &config, 1000.0f, 1000.0f, 0U, &out);
    TEST_ASSERT_EQUAL_INT(SENSOR_OK, status);
    TEST_ASSERT_EQUAL_INT(ALT_MODE_ACTIVE, state.mode);
}

/* ---- LLR-006: stale detection ---- */

/* REQ: LLR-006 */
void test_stale_exactly_100_ms_is_accepted(void)
{
    AltHoldState state;
    AltHoldConfig config = MakeWideConfig(0.1f, 0.0f, 0.0f, 10.0f);
    float out = 0.0f;
    SensorStatus status;

    AltHold_Init(&state);
    status = AltHold_Update(&state, &config, 100.0f, 90.0f, 0U, &out);
    TEST_ASSERT_EQUAL_INT(SENSOR_OK, status);
    /* Exactly 100 ms later: not stale (> 100 ms is the rule). */
    status = AltHold_Update(&state, &config, 100.0f, 91.0f, 100U, &out);
    TEST_ASSERT_EQUAL_INT(SENSOR_OK, status);
    TEST_ASSERT_EQUAL_INT(ALT_MODE_ACTIVE, state.mode);
}

/* REQ: LLR-006 */
void test_stale_101_ms_returns_stale(void)
{
    AltHoldState state;
    AltHoldConfig config = MakeWideConfig(0.1f, 0.0f, 0.0f, 10.0f);
    float out = 0.0f;
    SensorStatus status;

    AltHold_Init(&state);
    status = AltHold_Update(&state, &config, 100.0f, 90.0f, 0U, &out);
    TEST_ASSERT_EQUAL_INT(SENSOR_OK, status);
    status = AltHold_Update(&state, &config, 100.0f, 91.0f, 101U, &out);
    TEST_ASSERT_EQUAL_INT(SENSOR_STALE, status);
    TEST_ASSERT_EQUAL_INT(ALT_MODE_DEGRADED, state.mode);
}

/* REQ: LLR-006 */
void test_stale_timestamp_wraparound_is_handled(void)
{
    AltHoldState state;
    AltHoldConfig config = MakeWideConfig(0.1f, 0.0f, 0.0f, 10.0f);
    float out = 0.0f;
    SensorStatus status;

    AltHold_Init(&state);
    /* First sample just before the uint32_t counter wraps. */
    status = AltHold_Update(&state, &config, 100.0f, 90.0f,
                            4294967285U, &out);
    TEST_ASSERT_EQUAL_INT(SENSOR_OK, status);
    /* 31 ms later, after the wrap: unsigned difference is 31 ms. */
    status = AltHold_Update(&state, &config, 100.0f, 91.0f, 20U, &out);
    TEST_ASSERT_EQUAL_INT(SENSOR_OK, status);
    TEST_ASSERT_EQUAL_INT(ALT_MODE_ACTIVE, state.mode);
    /* 180 ms after that wrapped timestamp: stale, not a wrap bug. */
    status = AltHold_Update(&state, &config, 100.0f, 92.0f, 200U, &out);
    TEST_ASSERT_EQUAL_INT(SENSOR_STALE, status);
}

/* ---- LLR-007: timestamp recovery ---- */

/* REQ: LLR-007 */
void test_recovery_stale_sample_updates_timestamp_tracking(void)
{
    AltHoldState state;
    AltHoldConfig config = MakeWideConfig(0.1f, 0.0f, 0.0f, 10.0f);
    float out = 0.0f;
    SensorStatus status;

    AltHold_Init(&state);
    status = AltHold_Update(&state, &config, 100.0f, 90.0f, 0U, &out);
    TEST_ASSERT_EQUAL_INT(SENSOR_OK, status);
    status = AltHold_Update(&state, &config, 100.0f, 91.0f, 200U, &out);
    TEST_ASSERT_EQUAL_INT(SENSOR_STALE, status);
    /* The stale sample's own timestamp was recorded. */
    TEST_ASSERT_EQUAL_UINT32(200U, state.last_received_ms);
    TEST_ASSERT_TRUE(state.has_last_received_ms);
}

/* REQ: LLR-007 */
void test_recovery_timely_sample_after_stale_recovers(void)
{
    AltHoldState state;
    AltHoldConfig config = MakeWideConfig(0.1f, 0.0f, 0.0f, 10.0f);
    float out = 0.0f;
    SensorStatus status;

    AltHold_Init(&state);
    status = AltHold_Update(&state, &config, 100.0f, 90.0f, 0U, &out);
    TEST_ASSERT_EQUAL_INT(SENSOR_OK, status);
    status = AltHold_Update(&state, &config, 100.0f, 91.0f, 200U, &out);
    TEST_ASSERT_EQUAL_INT(SENSOR_STALE, status);
    TEST_ASSERT_EQUAL_INT(ALT_MODE_DEGRADED, state.mode);
    /* 20 ms after the stale sample: timely, so it recovers. */
    status = AltHold_Update(&state, &config, 100.0f, 92.0f, 220U, &out);
    TEST_ASSERT_EQUAL_INT(SENSOR_OK, status);
    TEST_ASSERT_EQUAL_INT(ALT_MODE_ACTIVE, state.mode);
}

/* REQ: LLR-007 */
void test_recovery_out_of_range_sample_updates_timestamp_tracking(void)
{
    AltHoldState state;
    AltHoldConfig config = MakeWideConfig(0.1f, 0.0f, 0.0f, 10.0f);
    float out = 0.0f;
    SensorStatus status;

    AltHold_Init(&state);
    status = AltHold_Update(&state, &config, 100.0f, 90.0f, 0U, &out);
    TEST_ASSERT_EQUAL_INT(SENSOR_OK, status);
    status = AltHold_Update(&state, &config, 100.0f, -1.0f, 200U, &out);
    TEST_ASSERT_EQUAL_INT(SENSOR_OUT_OF_RANGE, status);
    TEST_ASSERT_EQUAL_UINT32(200U, state.last_received_ms);
}

/* REQ: LLR-007 */
void test_recovery_timely_sample_after_out_of_range_recovers(void)
{
    AltHoldState state;
    AltHoldConfig config = MakeWideConfig(0.1f, 0.0f, 0.0f, 10.0f);
    float out = 0.0f;
    SensorStatus status;

    AltHold_Init(&state);
    status = AltHold_Update(&state, &config, 100.0f, 90.0f, 0U, &out);
    TEST_ASSERT_EQUAL_INT(SENSOR_OK, status);
    status = AltHold_Update(&state, &config, 100.0f, -1.0f, 200U, &out);
    TEST_ASSERT_EQUAL_INT(SENSOR_OUT_OF_RANGE, status);
    TEST_ASSERT_EQUAL_INT(ALT_MODE_DEGRADED, state.mode);
    /* 20 ms after the out-of-range sample: no false stale. */
    status = AltHold_Update(&state, &config, 100.0f, 91.0f, 220U, &out);
    TEST_ASSERT_EQUAL_INT(SENSOR_OK, status);
    TEST_ASSERT_EQUAL_INT(ALT_MODE_ACTIVE, state.mode);
}

/* ---- LLR-008: stuck-run counting ---- */

/* REQ: LLR-008 */
void test_stuck_first_qualifying_sample_starts_count_at_1(void)
{
    AltHoldState state;
    AltHoldConfig config = MakeWideConfig(0.1f, 0.0f, 0.0f, 10.0f);
    float out = 0.0f;
    SensorStatus status;

    AltHold_Init(&state);
    status = AltHold_Update(&state, &config, 100.0f, 90.0f, 0U, &out);
    TEST_ASSERT_EQUAL_INT(SENSOR_OK, status);
    TEST_ASSERT_EQUAL_UINT32(1U, state.stuck_count);
}

/* REQ: LLR-008 */
void test_stuck_identical_readings_increment_count(void)
{
    AltHoldState state;
    AltHoldConfig config = MakeWideConfig(0.1f, 0.0f, 0.0f, 10.0f);
    float out = 0.0f;
    SensorStatus status = SENSOR_OK;

    AltHold_Init(&state);
    FeedIdentical(&state, &config, 100.0f, 90.0f, 0U, 3, &status, &out);
    TEST_ASSERT_EQUAL_INT(SENSOR_OK, status);
    TEST_ASSERT_EQUAL_UINT32(3U, state.stuck_count);
}

/* REQ: LLR-008 */
void test_stuck_different_reading_resets_count_to_1(void)
{
    AltHoldState state;
    AltHoldConfig config = MakeWideConfig(0.1f, 0.0f, 0.0f, 10.0f);
    float out = 0.0f;
    SensorStatus status = SENSOR_OK;

    AltHold_Init(&state);
    FeedIdentical(&state, &config, 100.0f, 90.0f, 0U, 3, &status, &out);
    TEST_ASSERT_EQUAL_UINT32(3U, state.stuck_count);
    status = AltHold_Update(&state, &config, 100.0f, 91.0f, 60U, &out);
    TEST_ASSERT_EQUAL_INT(SENSOR_OK, status);
    TEST_ASSERT_EQUAL_UINT32(1U, state.stuck_count);
}

/* REQ: LLR-008 */
void test_stuck_out_of_range_does_not_change_count(void)
{
    AltHoldState state;
    AltHoldConfig config = MakeWideConfig(0.1f, 0.0f, 0.0f, 10.0f);
    float out = 0.0f;
    SensorStatus status = SENSOR_OK;

    AltHold_Init(&state);
    FeedIdentical(&state, &config, 100.0f, 90.0f, 0U, 3, &status, &out);
    TEST_ASSERT_EQUAL_UINT32(3U, state.stuck_count);
    status = AltHold_Update(&state, &config, 100.0f, -1.0f, 60U, &out);
    TEST_ASSERT_EQUAL_INT(SENSOR_OUT_OF_RANGE, status);
    TEST_ASSERT_EQUAL_UINT32(3U, state.stuck_count);
    /* Next identical reading is the 4th of the run, not a reset. */
    status = AltHold_Update(&state, &config, 100.0f, 90.0f, 80U, &out);
    TEST_ASSERT_EQUAL_INT(SENSOR_OK, status);
    TEST_ASSERT_EQUAL_UINT32(4U, state.stuck_count);
}

/* REQ: LLR-008 */
void test_stuck_stale_does_not_change_count(void)
{
    AltHoldState state;
    AltHoldConfig config = MakeWideConfig(0.1f, 0.0f, 0.0f, 10.0f);
    float out = 0.0f;
    SensorStatus status = SENSOR_OK;

    AltHold_Init(&state);
    FeedIdentical(&state, &config, 100.0f, 90.0f, 0U, 3, &status, &out);
    TEST_ASSERT_EQUAL_UINT32(3U, state.stuck_count);
    status = AltHold_Update(&state, &config, 100.0f, 90.0f, 200U, &out);
    TEST_ASSERT_EQUAL_INT(SENSOR_STALE, status);
    TEST_ASSERT_EQUAL_UINT32(3U, state.stuck_count);
    /* Next identical reading is the 4th of the run. */
    status = AltHold_Update(&state, &config, 100.0f, 90.0f, 220U, &out);
    TEST_ASSERT_EQUAL_INT(SENSOR_OK, status);
    TEST_ASSERT_EQUAL_UINT32(4U, state.stuck_count);
}

/* ---- LLR-009: stuck detection ---- */

/* REQ: LLR-009 */
void test_stuck_first_nine_identical_do_not_return_stuck(void)
{
    AltHoldState state;
    AltHoldConfig config = MakeWideConfig(0.1f, 0.0f, 0.0f, 10.0f);
    float out = 0.0f;
    SensorStatus status = SENSOR_OK;

    AltHold_Init(&state);
    FeedIdentical(&state, &config, 100.0f, 90.0f, 0U, 9, &status, &out);
    TEST_ASSERT_EQUAL_INT(SENSOR_OK, status);
    TEST_ASSERT_EQUAL_UINT32(9U, state.stuck_count);
    TEST_ASSERT_EQUAL_INT(ALT_MODE_ACTIVE, state.mode);
}

/* REQ: LLR-009 */
void test_stuck_tenth_identical_returns_stuck(void)
{
    AltHoldState state;
    AltHoldConfig config = MakeWideConfig(0.1f, 0.0f, 0.0f, 10.0f);
    float out = 0.0f;
    SensorStatus status = SENSOR_OK;

    AltHold_Init(&state);
    FeedIdentical(&state, &config, 100.0f, 90.0f, 0U, 10, &status, &out);
    TEST_ASSERT_EQUAL_INT(SENSOR_STUCK, status);
    TEST_ASSERT_EQUAL_UINT32(10U, state.stuck_count);
    TEST_ASSERT_EQUAL_INT(ALT_MODE_DEGRADED, state.mode);
}

/* REQ: LLR-009 */
void test_stuck_detection_out_of_range_does_not_change_count(void)
{
    AltHoldState state;
    AltHoldConfig config = MakeWideConfig(0.1f, 0.0f, 0.0f, 10.0f);
    float out = 0.0f;
    SensorStatus status = SENSOR_OK;

    AltHold_Init(&state);
    FeedIdentical(&state, &config, 100.0f, 90.0f, 0U, 9, &status, &out);
    TEST_ASSERT_EQUAL_UINT32(9U, state.stuck_count);
    status = AltHold_Update(&state, &config, 100.0f, -1.0f, 180U, &out);
    TEST_ASSERT_EQUAL_INT(SENSOR_OUT_OF_RANGE, status);
    TEST_ASSERT_EQUAL_UINT32(9U, state.stuck_count);
    /* The next identical reading is still the 10th qualifying one. */
    status = AltHold_Update(&state, &config, 100.0f, 90.0f, 200U, &out);
    TEST_ASSERT_EQUAL_INT(SENSOR_STUCK, status);
}

/* REQ: LLR-009 */
void test_stuck_detection_stale_does_not_change_count(void)
{
    AltHoldState state;
    AltHoldConfig config = MakeWideConfig(0.1f, 0.0f, 0.0f, 10.0f);
    float out = 0.0f;
    SensorStatus status = SENSOR_OK;

    AltHold_Init(&state);
    FeedIdentical(&state, &config, 100.0f, 90.0f, 0U, 9, &status, &out);
    TEST_ASSERT_EQUAL_UINT32(9U, state.stuck_count);
    status = AltHold_Update(&state, &config, 100.0f, 90.0f, 300U, &out);
    TEST_ASSERT_EQUAL_INT(SENSOR_STALE, status);
    TEST_ASSERT_EQUAL_UINT32(9U, state.stuck_count);
    /* The next identical reading is still the 10th qualifying one. */
    status = AltHold_Update(&state, &config, 100.0f, 90.0f, 320U, &out);
    TEST_ASSERT_EQUAL_INT(SENSOR_STUCK, status);
}

/* ---- LLR-010: INIT to ACTIVE ---- */

/* REQ: LLR-010 */
void test_init_first_valid_sample_moves_to_active(void)
{
    AltHoldState state;
    AltHoldConfig config = MakeConfig(0.1f, 0.0f, 0.0f, 10.0f, -1.0f, 1.0f);
    float out = 0.0f;
    SensorStatus status;

    AltHold_Init(&state);
    TEST_ASSERT_EQUAL_INT(ALT_MODE_INIT, state.mode);
    /* Error 10 m, kp 0.1: raw output 1.0, so output is non-zero. */
    status = AltHold_Update(&state, &config, 100.0f, 90.0f, 0U, &out);
    TEST_ASSERT_EQUAL_INT(SENSOR_OK, status);
    TEST_ASSERT_EQUAL_INT(ALT_MODE_ACTIVE, state.mode);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 1.0f, out);
}

/* REQ: LLR-010 */
void test_init_invalid_first_sample_stays_in_init(void)
{
    AltHoldState state;
    AltHoldConfig config = MakeWideConfig(0.1f, 0.0f, 0.0f, 10.0f);
    float out = 0.0f;
    SensorStatus status;

    AltHold_Init(&state);
    status = AltHold_Update(&state, &config, 100.0f, -1.0f, 0U, &out);
    TEST_ASSERT_EQUAL_INT(SENSOR_OUT_OF_RANGE, status);
    TEST_ASSERT_EQUAL_INT(ALT_MODE_INIT, state.mode);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.0f, out);
}

/* REQ: LLR-010 */
void test_init_output_remains_zero(void)
{
    AltHoldState state;
    AltHoldConfig config = MakeWideConfig(0.1f, 0.0f, 0.0f, 10.0f);
    float out = 99.0f;
    SensorStatus status;

    AltHold_Init(&state);
    /* Two invalid first samples: output stays 0 in INIT. */
    status = AltHold_Update(&state, &config, 100.0f, -1.0f, 0U, &out);
    TEST_ASSERT_EQUAL_INT(SENSOR_OUT_OF_RANGE, status);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.0f, out);
    status = AltHold_Update(&state, &config, 100.0f, 2000.0f, 20U, &out);
    TEST_ASSERT_EQUAL_INT(SENSOR_OUT_OF_RANGE, status);
    TEST_ASSERT_EQUAL_INT(ALT_MODE_INIT, state.mode);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.0f, out);
}

/* ---- LLR-011: DEGRADED recovery ---- */

/* REQ: LLR-011 */
void test_degraded_active_moves_to_degraded_on_invalid(void)
{
    AltHoldState state;
    AltHoldConfig config = MakeWideConfig(0.1f, 0.0f, 0.0f, 10.0f);
    float out = 0.0f;
    SensorStatus status;

    AltHold_Init(&state);
    status = AltHold_Update(&state, &config, 100.0f, 90.0f, 0U, &out);
    TEST_ASSERT_EQUAL_INT(ALT_MODE_ACTIVE, state.mode);
    status = AltHold_Update(&state, &config, 100.0f, -1.0f, 20U, &out);
    TEST_ASSERT_EQUAL_INT(SENSOR_OUT_OF_RANGE, status);
    TEST_ASSERT_EQUAL_INT(ALT_MODE_DEGRADED, state.mode);
}

/* REQ: LLR-011 */
void test_degraded_moves_back_to_active_on_valid(void)
{
    AltHoldState state;
    AltHoldConfig config = MakeWideConfig(0.1f, 0.0f, 0.0f, 10.0f);
    float out = 0.0f;
    SensorStatus status;

    AltHold_Init(&state);
    status = AltHold_Update(&state, &config, 100.0f, 90.0f, 0U, &out);
    TEST_ASSERT_EQUAL_INT(ALT_MODE_ACTIVE, state.mode);
    status = AltHold_Update(&state, &config, 100.0f, -1.0f, 20U, &out);
    TEST_ASSERT_EQUAL_INT(ALT_MODE_DEGRADED, state.mode);
    status = AltHold_Update(&state, &config, 100.0f, 91.0f, 40U, &out);
    TEST_ASSERT_EQUAL_INT(SENSOR_OK, status);
    TEST_ASSERT_EQUAL_INT(ALT_MODE_ACTIVE, state.mode);
}

/* ---- LLR-012: FAILSAFE transition ---- */

/* REQ: LLR-012 */
void test_failsafe_first_invalid_counts_as_one(void)
{
    AltHoldState state;
    AltHoldConfig config = MakeWideConfig(0.1f, 0.0f, 0.0f, 10.0f);
    float out = 0.0f;
    SensorStatus status;

    AltHold_Init(&state);
    status = AltHold_Update(&state, &config, 100.0f, 90.0f, 0U, &out);
    TEST_ASSERT_EQUAL_INT(ALT_MODE_ACTIVE, state.mode);
    status = AltHold_Update(&state, &config, 100.0f, -1.0f, 20U, &out);
    TEST_ASSERT_EQUAL_INT(SENSOR_OUT_OF_RANGE, status);
    TEST_ASSERT_EQUAL_INT(ALT_MODE_DEGRADED, state.mode);
    TEST_ASSERT_EQUAL_UINT32(1U, state.invalid_count);
}

/* REQ: LLR-012 */
void test_failsafe_after_five_consecutive_invalid_updates(void)
{
    AltHoldState state;
    AltHoldConfig config = MakeWideConfig(0.1f, 0.0f, 0.0f, 10.0f);
    float out = 0.0f;
    SensorStatus status;
    int i;

    AltHold_Init(&state);
    status = AltHold_Update(&state, &config, 100.0f, 90.0f, 0U, &out);
    TEST_ASSERT_EQUAL_INT(ALT_MODE_ACTIVE, state.mode);
    for (i = 0; i < 4; i++) {
        status = AltHold_Update(&state, &config, 100.0f, -1.0f,
                                (uint32_t)(20 + i * 20), &out);
        TEST_ASSERT_EQUAL_INT(SENSOR_OUT_OF_RANGE, status);
        TEST_ASSERT_EQUAL_INT(ALT_MODE_DEGRADED, state.mode);
    }
    TEST_ASSERT_EQUAL_UINT32(4U, state.invalid_count);
    /* Fifth consecutive invalid update: FAILSAFE. */
    status = AltHold_Update(&state, &config, 100.0f, -1.0f, 100U, &out);
    TEST_ASSERT_EQUAL_INT(SENSOR_OUT_OF_RANGE, status);
    TEST_ASSERT_EQUAL_UINT32(5U, state.invalid_count);
    TEST_ASSERT_EQUAL_INT(ALT_MODE_FAILSAFE, state.mode);
}

/* REQ: LLR-012 */
void test_failsafe_valid_before_fifth_resets_counter(void)
{
    AltHoldState state;
    AltHoldConfig config = MakeWideConfig(0.1f, 0.0f, 0.0f, 10.0f);
    float out = 0.0f;
    SensorStatus status;
    int i;

    AltHold_Init(&state);
    status = AltHold_Update(&state, &config, 100.0f, 90.0f, 0U, &out);
    TEST_ASSERT_EQUAL_INT(ALT_MODE_ACTIVE, state.mode);
    for (i = 0; i < 4; i++) {
        status = AltHold_Update(&state, &config, 100.0f, -1.0f,
                                (uint32_t)(20 + i * 20), &out);
        TEST_ASSERT_EQUAL_INT(ALT_MODE_DEGRADED, state.mode);
    }
    TEST_ASSERT_EQUAL_UINT32(4U, state.invalid_count);
    /* Valid update before the fifth invalid: back to ACTIVE, count 0. */
    status = AltHold_Update(&state, &config, 100.0f, 91.0f, 100U, &out);
    TEST_ASSERT_EQUAL_INT(SENSOR_OK, status);
    TEST_ASSERT_EQUAL_INT(ALT_MODE_ACTIVE, state.mode);
    TEST_ASSERT_EQUAL_UINT32(0U, state.invalid_count);
}

/* ---- LLR-013: FAILSAFE latch ---- */

/* REQ: LLR-013 */
void test_failsafe_produces_zero_output(void)
{
    AltHoldState state;
    AltHoldConfig config = MakeWideConfig(0.1f, 0.0f, 0.0f, 10.0f);
    float out = 99.0f;

    AltHold_Init(&state);
    DriveToFailsafe(&state, &config, &out);
    TEST_ASSERT_EQUAL_INT(ALT_MODE_FAILSAFE, state.mode);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.0f, out);
}

/* REQ: LLR-013 */
void test_failsafe_valid_sample_does_not_leave_failsafe(void)
{
    AltHoldState state;
    AltHoldConfig config = MakeWideConfig(0.1f, 0.0f, 0.0f, 10.0f);
    float out = 0.0f;
    SensorStatus status;

    AltHold_Init(&state);
    DriveToFailsafe(&state, &config, &out);
    /* A valid sample in FAILSAFE: status OK, but mode and output stay. */
    status = AltHold_Update(&state, &config, 100.0f, 90.0f, 120U, &out);
    TEST_ASSERT_EQUAL_INT(SENSOR_OK, status);
    TEST_ASSERT_EQUAL_INT(ALT_MODE_FAILSAFE, state.mode);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.0f, out);
}

/* REQ: LLR-013 */
void test_failsafe_init_resets_to_init(void)
{
    AltHoldState state;
    AltHoldConfig config = MakeWideConfig(0.1f, 0.0f, 0.0f, 10.0f);
    float out = 0.0f;
    SensorStatus status;

    AltHold_Init(&state);
    DriveToFailsafe(&state, &config, &out);
    TEST_ASSERT_EQUAL_INT(ALT_MODE_FAILSAFE, state.mode);
    AltHold_Init(&state);
    TEST_ASSERT_EQUAL_INT(ALT_MODE_INIT, state.mode);
    TEST_ASSERT_EQUAL_UINT32(0U, state.invalid_count);
    TEST_ASSERT_EQUAL_UINT32(0U, state.stuck_count);
    /* And a valid sample now moves INIT to ACTIVE again. */
    status = AltHold_Update(&state, &config, 100.0f, 90.0f, 0U, &out);
    TEST_ASSERT_EQUAL_INT(SENSOR_OK, status);
    TEST_ASSERT_EQUAL_INT(ALT_MODE_ACTIVE, state.mode);
}

/* ---- LLR-014: PID calculation ----
 * All expected values below are worked out by hand from
 * error = setpoint - measured, dt = 0.02 s:
 *   P = kp * error
 *   I = ki * (error * dt, accumulated)
 *   D = kd * (error - prev_error) / dt
 */

/* REQ: LLR-014 */
void test_pid_proportional_term(void)
{
    AltHoldState state;
    /* kp 0.5, ki 0, kd 0, wide output: P = 0.5 * 10 = 5.0. */
    AltHoldConfig config = MakeWideConfig(0.5f, 0.0f, 0.0f, 10.0f);
    float out = 0.0f;
    SensorStatus status;

    AltHold_Init(&state);
    status = AltHold_Update(&state, &config, 100.0f, 90.0f, 0U, &out);
    TEST_ASSERT_EQUAL_INT(SENSOR_OK, status);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 5.0f, out);
}

/* REQ: LLR-014 */
void test_pid_integral_term(void)
{
    AltHoldState state;
    /* kp 0, ki 1.0, kd 0: 1st sample I = 1.0 * (10 * 0.02) = 0.2;
     * 2nd sample (error still 10, measurement varied to 91 then
     * back is avoided -- use 90 then 89, errors 10 and 11):
     * integrator = 0.2 + 11 * 0.02 = 0.42, output 0.42. */
    AltHoldConfig config = MakeWideConfig(0.0f, 1.0f, 0.0f, 10.0f);
    float out = 0.0f;
    SensorStatus status;

    AltHold_Init(&state);
    status = AltHold_Update(&state, &config, 100.0f, 90.0f, 0U, &out);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.2f, out);
    status = AltHold_Update(&state, &config, 100.0f, 89.0f, 20U, &out);
    TEST_ASSERT_EQUAL_INT(SENSOR_OK, status);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.42f, out);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.42f, state.integrator_m_s);
}

/* REQ: LLR-014 */
void test_pid_derivative_term_and_fixed_dt(void)
{
    AltHoldState state;
    /* kp 0, ki 0, kd 0.01: 1st sample error 10, prev error 0,
     * D = 0.01 * (10 - 0) / 0.02 = 0.01 * 500 = 5.0.
     * If dt were 1 s the result would be 0.1, so this pins dt. */
    AltHoldConfig config = MakeWideConfig(0.0f, 0.0f, 0.01f, 10.0f);
    float out = 0.0f;
    SensorStatus status;

    AltHold_Init(&state);
    status = AltHold_Update(&state, &config, 100.0f, 90.0f, 0U, &out);
    TEST_ASSERT_EQUAL_INT(SENSOR_OK, status);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 5.0f, out);
    /* 2nd sample error 0: D = 0.01 * (0 - 10) / 0.02 = -5.0. */
    status = AltHold_Update(&state, &config, 100.0f, 100.0f, 20U, &out);
    TEST_ASSERT_EQUAL_INT(SENSOR_OK, status);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, -5.0f, out);
}

/* REQ: LLR-014 */
void test_pid_combined_terms(void)
{
    AltHoldState state;
    /* kp 0.5, ki 0.2, kd 0.05, error 10 on the first sample:
     * P = 5.0, I = 0.2 * 0.2 = 0.04, D = 0.05 * 500 = 25.0,
     * total = 30.04. */
    AltHoldConfig config = MakeWideConfig(0.5f, 0.2f, 0.05f, 10.0f);
    float out = 0.0f;
    SensorStatus status;

    AltHold_Init(&state);
    status = AltHold_Update(&state, &config, 100.0f, 90.0f, 0U, &out);
    TEST_ASSERT_EQUAL_INT(SENSOR_OK, status);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 30.04f, out);
}

/* ---- LLR-015: integrator clamp ---- */

/* REQ: LLR-015 */
void test_integrator_positive_limit_is_clamped(void)
{
    AltHoldState state;
    /* kp 0, ki 1, kd 0, limit 1.0: integrator grows 0.2, 0.18,
     * 0.2, ... per sample (errors 10, 9 alternating) and would
     * pass 1.0 after about 6 samples; it must stay at 1.0. */
    AltHoldConfig config = MakeWideConfig(0.0f, 1.0f, 0.0f, 1.0f);
    float out = 0.0f;
    SensorStatus status;
    int i;

    AltHold_Init(&state);
    for (i = 0; i < 20; i++) {
        float measured_m = (i % 2 == 0) ? 90.0f : 91.0f;
        status = AltHold_Update(&state, &config, 100.0f, measured_m,
                                (uint32_t)(i * 20), &out);
        TEST_ASSERT_EQUAL_INT(SENSOR_OK, status);
    }
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 1.0f, state.integrator_m_s);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 1.0f, out);
}

/* REQ: LLR-015 */
void test_integrator_negative_limit_is_clamped(void)
{
    AltHoldState state;
    /* kp 0, ki 1, kd 0, limit 1.0, errors -10 / -11 alternating:
     * integrator would pass -1.0 after about 6 samples. */
    AltHoldConfig config = MakeWideConfig(0.0f, 1.0f, 0.0f, 1.0f);
    float out = 0.0f;
    SensorStatus status;
    int i;

    AltHold_Init(&state);
    for (i = 0; i < 20; i++) {
        float measured_m = (i % 2 == 0) ? 10.0f : 11.0f;
        status = AltHold_Update(&state, &config, 0.0f, measured_m,
                                (uint32_t)(i * 20), &out);
        TEST_ASSERT_EQUAL_INT(SENSOR_OK, status);
    }
    TEST_ASSERT_FLOAT_WITHIN(0.001f, -1.0f, state.integrator_m_s);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, -1.0f, out);
}

/* ---- LLR-016: conditional integration ---- */

/* REQ: LLR-016 */
void test_conditional_integration_upper_saturation(void)
{
    AltHoldState state;
    /* kp 0.1, ki 1.0, kd 0, output +/-1.
     * Step 1, error 1: P 0.1, integrator 0.02, output 0.12
     * (not saturated, integration kept).
     * Step 2, error 10: P 1.0, integrator would be 0.22,
     * raw output 1.22 > 1 with positive error, so the step
     * is undone and the integrator stays 0.02. */
    AltHoldConfig config = MakeConfig(0.1f, 1.0f, 0.0f, 100.0f,
                                      -1.0f, 1.0f);
    float out = 0.0f;
    SensorStatus status;

    AltHold_Init(&state);
    status = AltHold_Update(&state, &config, 101.0f, 100.0f, 0U, &out);
    TEST_ASSERT_EQUAL_INT(SENSOR_OK, status);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.12f, out);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.02f, state.integrator_m_s);
    status = AltHold_Update(&state, &config, 110.0f, 100.0f, 20U, &out);
    TEST_ASSERT_EQUAL_INT(SENSOR_OK, status);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 1.0f, out);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.02f, state.integrator_m_s);
}

/* REQ: LLR-016 */
void test_conditional_integration_lower_saturation(void)
{
    AltHoldState state;
    /* kp 0.1, ki 1.0, kd 0, output +/-1.
     * Step 1, error -1: P -0.1, integrator -0.02, output -0.12.
     * Step 2, error -10: P -1.0, integrator would be -0.22,
     * raw output -1.22 < -1 with negative error, so the step
     * is undone and the integrator stays -0.02. */
    AltHoldConfig config = MakeConfig(0.1f, 1.0f, 0.0f, 100.0f,
                                      -1.0f, 1.0f);
    float out = 0.0f;
    SensorStatus status;

    AltHold_Init(&state);
    status = AltHold_Update(&state, &config, 99.0f, 100.0f, 0U, &out);
    TEST_ASSERT_EQUAL_INT(SENSOR_OK, status);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, -0.12f, out);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, -0.02f, state.integrator_m_s);
    status = AltHold_Update(&state, &config, 90.0f, 100.0f, 20U, &out);
    TEST_ASSERT_EQUAL_INT(SENSOR_OK, status);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, -1.0f, out);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, -0.02f, state.integrator_m_s);
}

/* ---- LLR-017: output limits ---- */

/* REQ: LLR-017 */
void test_output_positive_clamping(void)
{
    AltHoldState state;
    /* kp 1.0, ki 0, kd 0, error 10: raw output 10, clamped to 1. */
    AltHoldConfig config = MakeConfig(1.0f, 0.0f, 0.0f, 10.0f,
                                      -1.0f, 1.0f);
    float out = 0.0f;
    SensorStatus status;

    AltHold_Init(&state);
    status = AltHold_Update(&state, &config, 100.0f, 90.0f, 0U, &out);
    TEST_ASSERT_EQUAL_INT(SENSOR_OK, status);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 1.0f, out);
}

/* REQ: LLR-017 */
void test_output_negative_clamping(void)
{
    AltHoldState state;
    /* kp 1.0, ki 0, kd 0, error -10: raw output -10, clamped to -1. */
    AltHoldConfig config = MakeConfig(1.0f, 0.0f, 0.0f, 10.0f,
                                      -1.0f, 1.0f);
    float out = 0.0f;
    SensorStatus status;

    AltHold_Init(&state);
    status = AltHold_Update(&state, &config, 0.0f, 10.0f, 0U, &out);
    TEST_ASSERT_EQUAL_INT(SENSOR_OK, status);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, -1.0f, out);
}

/* REQ: LLR-017 */
void test_output_stays_within_configured_bounds(void)
{
    AltHoldState state;
    /* kp 1.0, ki 0, kd 0, error 0.5: raw output 0.5, inside +/-1. */
    AltHoldConfig config = MakeConfig(1.0f, 0.0f, 0.0f, 10.0f,
                                      -1.0f, 1.0f);
    float out = 0.0f;
    SensorStatus status;

    AltHold_Init(&state);
    status = AltHold_Update(&state, &config, 100.0f, 99.5f, 0U, &out);
    TEST_ASSERT_EQUAL_INT(SENSOR_OK, status);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.5f, out);
    TEST_ASSERT_TRUE(out <= 1.0f);
    TEST_ASSERT_TRUE(out >= -1.0f);
}

/* ---- LLR-021: AltHold_Update NULL arguments ---- */

/* REQ: LLR-021 */
void test_alt_hold_update_null_state_returns_out_of_range(void)
{
    AltHoldConfig config = MakeConfig(0.5f, 0.0f, 0.0f, 1.0f,
                                      -1.0f, 1.0f);
    float out = 7.5f;
    SensorStatus status;

    /* A NULL state must not be dereferenced. The sentinel
     * output value must survive the call untouched. */
    status = AltHold_Update(NULL, &config, 100.0f, 90.0f, 0U, &out);
    TEST_ASSERT_EQUAL_INT(SENSOR_OUT_OF_RANGE, status);
    TEST_ASSERT_FLOAT_WITHIN(0.0001f, 7.5f, out);
}

/* REQ: LLR-021 */
void test_alt_hold_update_null_config_returns_out_of_range(void)
{
    AltHoldState state;
    AltHoldConfig config = MakeConfig(0.5f, 0.0f, 0.0f, 1.0f,
                                      -1.0f, 1.0f);
    float out = 0.0f;
    SensorStatus status;
    AltHoldMode mode_before;
    float integrator_before;
    float prev_error_before;
    float last_sensor_before;
    uint32_t last_sensor_ms_before;
    uint32_t last_received_ms_before;
    uint32_t stuck_before;
    uint32_t invalid_before;
    uint32_t valid_before;
    bool has_prev_before;
    bool has_last_received_before;

    AltHold_Init(&state);
    /* Drive the controller to ACTIVE first, so the
     * unchanged-state check below is meaningful. */
    status = AltHold_Update(&state, &config, 100.0f, 90.0f, 0U, &out);
    TEST_ASSERT_EQUAL_INT(SENSOR_OK, status);
    TEST_ASSERT_EQUAL_INT(ALT_MODE_ACTIVE, state.mode);

    mode_before = state.mode;
    integrator_before = state.integrator_m_s;
    prev_error_before = state.prev_error_m;
    last_sensor_before = state.last_sensor_m;
    last_sensor_ms_before = state.last_sensor_ms;
    last_received_ms_before = state.last_received_ms;
    stuck_before = state.stuck_count;
    invalid_before = state.invalid_count;
    valid_before = state.valid_count;
    has_prev_before = state.has_prev_sensor;
    has_last_received_before = state.has_last_received_ms;

    /* A NULL config must not be dereferenced. The sentinel
     * output value must survive the call untouched, and the
     * valid controller state must remain unchanged. */
    out = 7.5f;
    status = AltHold_Update(&state, NULL, 100.0f, 91.0f, 20U, &out);
    TEST_ASSERT_EQUAL_INT(SENSOR_OUT_OF_RANGE, status);
    TEST_ASSERT_FLOAT_WITHIN(0.0001f, 7.5f, out);
    TEST_ASSERT_EQUAL_INT(mode_before, state.mode);
    TEST_ASSERT_FLOAT_WITHIN(0.0001f, integrator_before,
                             state.integrator_m_s);
    TEST_ASSERT_FLOAT_WITHIN(0.0001f, prev_error_before,
                             state.prev_error_m);
    TEST_ASSERT_FLOAT_WITHIN(0.0001f, last_sensor_before,
                             state.last_sensor_m);
    TEST_ASSERT_EQUAL_UINT32(last_sensor_ms_before,
                             state.last_sensor_ms);
    TEST_ASSERT_EQUAL_UINT32(last_received_ms_before,
                             state.last_received_ms);
    TEST_ASSERT_EQUAL_UINT32(stuck_before, state.stuck_count);
    TEST_ASSERT_EQUAL_UINT32(invalid_before, state.invalid_count);
    TEST_ASSERT_EQUAL_UINT32(valid_before, state.valid_count);
    TEST_ASSERT_EQUAL_INT(has_prev_before, state.has_prev_sensor);
    TEST_ASSERT_EQUAL_INT(has_last_received_before,
                          state.has_last_received_ms);
}

/* REQ: LLR-021 */
void test_alt_hold_update_null_output_returns_out_of_range(void)
{
    AltHoldState state;
    AltHoldConfig config = MakeConfig(0.5f, 0.0f, 0.0f, 1.0f,
                                      -1.0f, 1.0f);
    float out = 0.0f;
    SensorStatus status;
    AltHoldMode mode_before;
    float integrator_before;
    float prev_error_before;
    float last_sensor_before;
    uint32_t last_sensor_ms_before;
    uint32_t last_received_ms_before;
    uint32_t stuck_before;
    uint32_t invalid_before;
    uint32_t valid_before;
    bool has_prev_before;
    bool has_last_received_before;

    AltHold_Init(&state);
    /* Drive the controller to ACTIVE with a real sample, so
     * every state field holds a non-default value. */
    status = AltHold_Update(&state, &config, 100.0f, 90.0f, 0U, &out);
    TEST_ASSERT_EQUAL_INT(SENSOR_OK, status);
    TEST_ASSERT_EQUAL_INT(ALT_MODE_ACTIVE, state.mode);

    mode_before = state.mode;
    integrator_before = state.integrator_m_s;
    prev_error_before = state.prev_error_m;
    last_sensor_before = state.last_sensor_m;
    last_sensor_ms_before = state.last_sensor_ms;
    last_received_ms_before = state.last_received_ms;
    stuck_before = state.stuck_count;
    invalid_before = state.invalid_count;
    valid_before = state.valid_count;
    has_prev_before = state.has_prev_sensor;
    has_last_received_before = state.has_last_received_ms;

    /* A NULL output pointer must not be dereferenced, and the
     * valid controller state must remain unchanged. */
    status = AltHold_Update(&state, &config, 100.0f, 91.0f, 20U,
                            NULL);
    TEST_ASSERT_EQUAL_INT(SENSOR_OUT_OF_RANGE, status);
    TEST_ASSERT_EQUAL_INT(mode_before, state.mode);
    TEST_ASSERT_FLOAT_WITHIN(0.0001f, integrator_before,
                             state.integrator_m_s);
    TEST_ASSERT_FLOAT_WITHIN(0.0001f, prev_error_before,
                             state.prev_error_m);
    TEST_ASSERT_FLOAT_WITHIN(0.0001f, last_sensor_before,
                             state.last_sensor_m);
    TEST_ASSERT_EQUAL_UINT32(last_sensor_ms_before,
                             state.last_sensor_ms);
    TEST_ASSERT_EQUAL_UINT32(last_received_ms_before,
                             state.last_received_ms);
    TEST_ASSERT_EQUAL_UINT32(stuck_before, state.stuck_count);
    TEST_ASSERT_EQUAL_UINT32(invalid_before, state.invalid_count);
    TEST_ASSERT_EQUAL_UINT32(valid_before, state.valid_count);
    TEST_ASSERT_EQUAL_INT(has_prev_before, state.has_prev_sensor);
    TEST_ASSERT_EQUAL_INT(has_last_received_before,
                          state.has_last_received_ms);
}

/* ---- run function (not a test) ---- */

void test_altitude_hold_run_tests(void)
{
    RUN_TEST(test_range_below_zero_returns_out_of_range);
    RUN_TEST(test_range_above_1000_returns_out_of_range);
    RUN_TEST(test_range_exactly_zero_is_accepted);
    RUN_TEST(test_range_exactly_1000_is_accepted);
    RUN_TEST(test_stale_exactly_100_ms_is_accepted);
    RUN_TEST(test_stale_101_ms_returns_stale);
    RUN_TEST(test_stale_timestamp_wraparound_is_handled);
    RUN_TEST(test_recovery_stale_sample_updates_timestamp_tracking);
    RUN_TEST(test_recovery_timely_sample_after_stale_recovers);
    RUN_TEST(test_recovery_out_of_range_sample_updates_timestamp_tracking);
    RUN_TEST(test_recovery_timely_sample_after_out_of_range_recovers);
    RUN_TEST(test_stuck_first_qualifying_sample_starts_count_at_1);
    RUN_TEST(test_stuck_identical_readings_increment_count);
    RUN_TEST(test_stuck_different_reading_resets_count_to_1);
    RUN_TEST(test_stuck_out_of_range_does_not_change_count);
    RUN_TEST(test_stuck_stale_does_not_change_count);
    RUN_TEST(test_stuck_first_nine_identical_do_not_return_stuck);
    RUN_TEST(test_stuck_tenth_identical_returns_stuck);
    RUN_TEST(test_stuck_detection_out_of_range_does_not_change_count);
    RUN_TEST(test_stuck_detection_stale_does_not_change_count);
    RUN_TEST(test_init_first_valid_sample_moves_to_active);
    RUN_TEST(test_init_invalid_first_sample_stays_in_init);
    RUN_TEST(test_init_output_remains_zero);
    RUN_TEST(test_degraded_active_moves_to_degraded_on_invalid);
    RUN_TEST(test_degraded_moves_back_to_active_on_valid);
    RUN_TEST(test_failsafe_first_invalid_counts_as_one);
    RUN_TEST(test_failsafe_after_five_consecutive_invalid_updates);
    RUN_TEST(test_failsafe_valid_before_fifth_resets_counter);
    RUN_TEST(test_failsafe_produces_zero_output);
    RUN_TEST(test_failsafe_valid_sample_does_not_leave_failsafe);
    RUN_TEST(test_failsafe_init_resets_to_init);
    RUN_TEST(test_pid_proportional_term);
    RUN_TEST(test_pid_integral_term);
    RUN_TEST(test_pid_derivative_term_and_fixed_dt);
    RUN_TEST(test_pid_combined_terms);
    RUN_TEST(test_integrator_positive_limit_is_clamped);
    RUN_TEST(test_integrator_negative_limit_is_clamped);
    RUN_TEST(test_conditional_integration_upper_saturation);
    RUN_TEST(test_conditional_integration_lower_saturation);
    RUN_TEST(test_output_positive_clamping);
    RUN_TEST(test_output_negative_clamping);
    RUN_TEST(test_output_stays_within_configured_bounds);
    RUN_TEST(test_alt_hold_update_null_state_returns_out_of_range);
    RUN_TEST(test_alt_hold_update_null_config_returns_out_of_range);
    RUN_TEST(test_alt_hold_update_null_output_returns_out_of_range);
}
