/* altitude_hold.c
 *
 * PID with anti-windup and output limit, sensor validation,
 * and the INIT / ACTIVE / DEGRADED / FAILSAFE mode machine.
 *
 * Replacement for altitude_hold.c; see altitude_hold.h
 * for the two fixes (stuck run-length counting, and timestamp
 * tracking on every received sample). PID, anti-windup,
 * output clamping, dt, modes and coding rules are unchanged.
 *
 * Every helper below has at most 3 conditions in any one
 * decision. That is why validation is three small checks
 * (range, stale, stuck) instead of one combined test.
 */

#include "altitude_hold.h"

/* ---- small helpers: one check each, at most 2 conditions ---- */

static bool IsInRange(float measured_m)
{
    return (measured_m >= ALT_MIN_M) && (measured_m <= ALT_MAX_M);
}

static bool IsStale(uint32_t timestamp_ms, uint32_t last_received_ms)
{
    return (timestamp_ms - last_received_ms) > ALT_STALE_TIMEOUT_MS;
}

static float ClampFloat(float value, float low, float high)
{
    float result = value;
    if (result < low) {
        result = low;
    }
    if (result > high) {
        result = high;
    }
    return result;
}

/* Advance the stuck-at run. stuck_count is the run length:
 * 1 for the first sample of a run, +1 for each further
 * bit-identical sample, back to 1 when the value changes.
 * This is the only place stuck_count is written outside
 * AltHold_Init(). RecordSensor deliberately does not touch it:
 * resetting it there was the original bug -- it made the
 * count 1 after every accepted sample, so it could never
 * reach ALT_STUCK_COUNT. */
static void UpdateStuckRun(AltHoldState *state, float measured_m)
{
    if (!state->has_prev_sensor) {
        state->stuck_count = 1U;
        return;
    }
    if (measured_m == state->last_sensor_m) {
        state->stuck_count++;
        return;
    }
    state->stuck_count = 1U;
}

/* Validate one sample, in the documented order: range, stale,
 * stuck. Each step is a single-condition decision. Only an
 * in-range, timely sample reaches the stuck step, so an
 * out-of-range or stale sample neither advances the run nor
 * counts as a change. The received timestamp is NOT updated
 * here; AltHold_Update does that after validation, so the
 * stale check always compares against the previous sample. */
static SensorStatus ValidateSensor(AltHoldState *state, float measured_m,
                                   uint32_t timestamp_ms)
{
    if (!IsInRange(measured_m)) {
        return SENSOR_OUT_OF_RANGE;
    }

    if (state->has_last_received_ms) {
        if (IsStale(timestamp_ms, state->last_received_ms)) {
            return SENSOR_STALE;
        }
    }

    UpdateStuckRun(state, measured_m);
    if (state->stuck_count >= ALT_STUCK_COUNT) {
        return SENSOR_STUCK;
    }

    return SENSOR_OK;
}

/* Record the timestamp of a received sample, whatever its
 * status. Called after validation on every received sample,
 * including invalid samples and samples received in FAILSAFE.
 * This is what makes stale recoverable: a stale sample is
 * rejected once, but its timestamp is recorded, so the next
 * timely sample passes the stale check. */
static void RecordReceivedTimestamp(AltHoldState *state,
                                    uint32_t timestamp_ms)
{
    state->last_received_ms = timestamp_ms;
    state->has_last_received_ms = true;
}

/* Record a good sample so the next update can test stale/stuck.
 * Updates the last *accepted* altitude only. It does NOT reset
 * stuck_count and does NOT update last_received_ms; those are
 * owned by UpdateStuckRun and RecordReceivedTimestamp. */
static void RecordSensor(AltHoldState *state, float measured_m,
                         uint32_t timestamp_ms)
{
    state->last_sensor_m = measured_m;
    state->last_sensor_ms = timestamp_ms;
    state->has_prev_sensor = true;
    state->valid_count++;
    state->invalid_count = 0U;
}

/* One PID step. Assumes a valid sample; the caller owns modes.
 * Anti-windup, part 1: the integrator is clamped here.
 * Part 2 is in AltHold_Update: if the output saturates in the
 * same direction as the error, this step's integration is
 * undone (integrator_before_m_s is restored). */
static float PidStep(AltHoldState *state, const AltHoldConfig *config,
                     float error_m, float *integrator_before_m_s)
{
    float p_term;
    float i_term;
    float d_term;
    float derivative_m_per_s;
    float output_norm;

    *integrator_before_m_s = state->integrator_m_s;
    state->integrator_m_s += error_m * ALT_HOLD_DT_S;
    state->integrator_m_s = ClampFloat(state->integrator_m_s,
                                       -config->integrator_limit_m_s,
                                       config->integrator_limit_m_s);

    derivative_m_per_s = (error_m - state->prev_error_m) / ALT_HOLD_DT_S;
    state->prev_error_m = error_m;

    p_term = config->kp_1_per_m * error_m;
    i_term = config->ki_1_per_m_s * state->integrator_m_s;
    d_term = config->kd_s_per_m * derivative_m_per_s;
    output_norm = p_term + i_term + d_term;
    return output_norm;
}

/* Move the mode machine on an invalid sample. One transition
 * per update: ACTIVE -> DEGRADED, or DEGRADED -> FAILSAFE when
 * the fault has persisted. INIT stays INIT; FAILSAFE stays
 * FAILSAFE. Both are covered by doing nothing for those modes. */
static void OnInvalidSample(AltHoldState *state)
{
    state->invalid_count++;
    if (state->mode == ALT_MODE_ACTIVE) {
        state->mode = ALT_MODE_DEGRADED;
    } else if (state->mode == ALT_MODE_DEGRADED) {
        if (state->invalid_count >= ALT_HOLD_DEGRADED_LIMIT) {
            state->mode = ALT_MODE_FAILSAFE;
        }
    }
}

void AltHold_Init(AltHoldState *state)
{
    if (state == NULL) {
        return;
    }
    state->mode = ALT_MODE_INIT;
    state->integrator_m_s = 0.0f;
    state->prev_error_m = 0.0f;
    state->last_sensor_m = 0.0f;
    state->last_sensor_ms = 0U;
    state->last_received_ms = 0U;
    state->stuck_count = 0U;
    state->invalid_count = 0U;
    state->valid_count = 0U;
    state->has_prev_sensor = false;
    state->has_last_received_ms = false;
}

SensorStatus AltHold_Update(AltHoldState *state,
                            const AltHoldConfig *config,
                            float setpoint_m,
                            float measured_m,
                            uint32_t timestamp_ms,
                            float *output_norm_out)
{
    SensorStatus status;
    float error_m;
    float output_norm;
    float integrator_before_m_s;

    if (state == NULL) {
        return SENSOR_OUT_OF_RANGE;
    }
    if (config == NULL) {
        return SENSOR_OUT_OF_RANGE;
    }
    if (output_norm_out == NULL) {
        return SENSOR_OUT_OF_RANGE;
    }

    *output_norm_out = 0.0f;

    status = ValidateSensor(state, measured_m, timestamp_ms);

    /* Timestamp tracking for every received sample, including
     * invalid samples and FAILSAFE samples. It runs after
     * validation (so the stale check used the previous
     * timestamp) and before any early return below. */
    RecordReceivedTimestamp(state, timestamp_ms);

    /* FAILSAFE is latched: the sensor is still validated and its
     * status returned, but no sample leaves FAILSAFE and the
     * output stays 0. Only AltHold_Init() leaves it. */
    if (state->mode == ALT_MODE_FAILSAFE) {
        return status;
    }

    if (status != SENSOR_OK) {
        OnInvalidSample(state);
        return status;
    }

    RecordSensor(state, measured_m, timestamp_ms);

    if (state->mode == ALT_MODE_INIT) {
        state->mode = ALT_MODE_ACTIVE;
    }
    if (state->mode == ALT_MODE_DEGRADED) {
        state->mode = ALT_MODE_ACTIVE;
    }

    error_m = setpoint_m - measured_m;
    output_norm = PidStep(state, config, error_m, &integrator_before_m_s);

    /* Conditional integration, second half: if the clamped output
     * is saturated and the error pushes further the same way,
     * undo this step's integration. Two single-condition tests. */
    if (output_norm > config->output_max_norm) {
        if (error_m > 0.0f) {
            state->integrator_m_s = integrator_before_m_s;
        }
    }
    if (output_norm < config->output_min_norm) {
        if (error_m < 0.0f) {
            state->integrator_m_s = integrator_before_m_s;
        }
    }

    output_norm = ClampFloat(output_norm, config->output_min_norm,
                             config->output_max_norm);
    *output_norm_out = output_norm;
    return SENSOR_OK;
}
