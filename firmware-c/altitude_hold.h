/* altitude_hold.h
 *
 * PID altitude-hold controller for AeroVerify (Tier 1, step 1).
 *
 * This is a replacement for altitude_hold.h. To use it, rename
 * this file to altitude_hold.h and altitude_hold.c to
 * altitude_hold.c, or include it as altitude_hold.h.
 * The API (AltHold_Init / AltHold_Update, the config and the
 * enums) is unchanged. Only AltHoldState gains two fields,
 * last_received_ms and has_last_received_ms; see below.
 *
 * Fixes over the first version (both were real bugs, not
 * style changes):
 *
 *   1. STUCK: the first version incremented stuck_count in
 *      validation and then reset it to 0 in RecordSensor on
 *      every accepted sample, so the count could never reach
 *      10 and SENSOR_STUCK could never fire. Here stuck_count
 *      is the length of the current run of bit-identical
 *      values: 1 for the first sample of a run, +1 for each
 *      further identical sample, back to 1 when the value
 *      changes. RecordSensor no longer touches it.
 *   2. STALE: the first version only updated its timestamp
 *      on an accepted sample, so a stale sample was rejected,
 *      its timestamp was never recorded, and every later
 *      sample looked stale too -- stale latched forever.
 *      Here the timestamp of the last *received* sample is
 *      kept separately from the last *accepted* altitude,
 *      and it is updated after every received sample,
 *      including invalid ones and ones received in FAILSAFE.
 *
 * Rules kept in this file:
 *   - Fixed sample time ALT_HOLD_DT_S (20 ms, 50 Hz). No variable dt.
 *   - float32 only (float). Every variable name carries its unit,
 *     e.g. setpoint_m, measured_m, output_norm.
 *   - No globals. All controller state is in AltHoldState, passed in.
 *   - No malloc, no recursion, fixed-size state only.
 *   - Every decision has at most 3 conditions. See the helpers in
 *     altitude_hold.c; a complex check is split, never
 *     combined into one long if.
 *
 * Mode transition table (the whole table; nothing else changes mode):
 *
 *   INIT -> ACTIVE    : first sensor sample is valid (OK).
 *   INIT -> INIT      : first sensor sample is invalid. Output stays 0.
 *   ACTIVE -> ACTIVE  : sensor sample is valid.
 *   ACTIVE -> DEGRADED: one invalid sensor sample (range / stale / stuck).
 *   DEGRADED -> ACTIVE: next sensor sample is valid again.
 *   DEGRADED -> FAILSAFE: invalid samples persist for
 *                         ALT_HOLD_DEGRADED_LIMIT consecutive updates.
 *   FAILSAFE -> FAILSAFE: stays here. No automatic recovery.
 *                         Only AltHold_Init() (a deliberate reset)
 *                         leaves FAILSAFE. Output stays 0.
 *
 * Sensor validation, in the order it is applied in AltHold_Update():
 *   1. Out of range: measured_m outside [ALT_MIN_M, ALT_MAX_M].
 *   2. Stale: timestamp_ms is more than ALT_STALE_TIMEOUT_MS after
 *      the timestamp of the last *received* sample (any status),
 *      stored in last_received_ms. Unsigned subtraction is used,
 *      so the 32-bit millisecond counter wrapping is handled.
 *      A stale sample is rejected once, but its timestamp is
 *      still recorded, so the next timely sample is not stale:
 *      that is the stale recovery. An out-of-range sample is
 *      likewise recorded, so it cannot cause a false stale on
 *      the next sample.
 *   3. Stuck-at: measured_m is exactly equal to the previous
 *      *accepted* altitude for ALT_STUCK_COUNT consecutive
 *      samples. Exact equality is deliberate: a real barometer /
 *      range sensor always has noise, so a bit-identical repeat
 *      is a fault, not a measurement. Counting is by run
 *      length: the 1st sample of a run counts as 1, so the
 *      10th bit-identical sample in a row is the one that
 *      returns SENSOR_STUCK. Only in-range, timely samples
 *      advance the run; an out-of-range or stale sample
 *      neither advances it nor is counted as a change.
 *
 * Anti-windup: the integrator is clamped to +/- integrator_limit_m_s
 * from the config, and integration is skipped on an update whose
 * output is already saturated in the same direction as the error
 * (conditional integration). Either mechanism alone would let the
 * integrator grow while the output is pinned; together they stop it.
 *
 * Output: normalised thrust correction in [-1, +1] by default
 * (output_min_norm / output_max_norm in the config). It is NOT a
 * throttle percentage and NOT a motor PWM value; the caller maps it.
 */

#ifndef AEROVERIFY_ALTITUDE_HOLD_H
#define AEROVERIFY_ALTITUDE_HOLD_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Fixed sample time, seconds. The PID gains are tuned for this dt. */
#define ALT_HOLD_DT_S (0.02f)

/* Valid sensor range, metres. */
#define ALT_MIN_M (0.0f)
#define ALT_MAX_M (1000.0f)

/* Sensor is stale if no newer timestamp arrives within this time. */
#define ALT_STALE_TIMEOUT_MS (100U)

/* Stuck-at fault after this many bit-identical samples in a row. */
#define ALT_STUCK_COUNT (10U)

/* Consecutive invalid updates in DEGRADED before FAILSAFE. */
#define ALT_HOLD_DEGRADED_LIMIT (5U)

typedef enum AltHoldMode {
    ALT_MODE_INIT = 0,
    ALT_MODE_ACTIVE = 1,
    ALT_MODE_DEGRADED = 2,
    ALT_MODE_FAILSAFE = 3
} AltHoldMode;

typedef enum SensorStatus {
    SENSOR_OK = 0,
    SENSOR_OUT_OF_RANGE = 1,
    SENSOR_STALE = 2,
    SENSOR_STUCK = 3
} SensorStatus;

/* Tunable gains and limits. One config, shared by every call. */
typedef struct AltHoldConfig {
    float kp_1_per_m;        /* proportional gain, 1/m */
    float ki_1_per_m_s;      /* integral gain, 1/(m*s) */
    float kd_s_per_m;        /* derivative gain, s/m */
    float integrator_limit_m_s; /* integrator clamp, m*s */
    float output_min_norm;   /* output clamp, normalised */
    float output_max_norm;   /* output clamp, normalised */
} AltHoldConfig;

/* All controller state. The caller owns this struct; nothing is
 * stored in a global.
 *
 * Two timestamp/altitude pairs are kept apart on purpose:
 *   last_sensor_m / last_sensor_ms
 *       last *accepted* altitude and its timestamp. Used only
 *       for the stuck-at comparison (and as a diagnostic).
 *       last_sensor_ms is NOT used for the stale check.
 *   last_received_ms / has_last_received_ms
 *       timestamp of the last sample *received*, whatever its
 *       status (valid, out-of-range, stale, stuck, FAILSAFE).
 *       Used only for the stale check. Updated after every
 *       received sample.
 * stuck_count is the length of the current run of identical
 * accepted altitudes: 1 for the first sample of a run. */
typedef struct AltHoldState {
    AltHoldMode mode;
    float integrator_m_s;
    float prev_error_m;
    float last_sensor_m;
    uint32_t last_sensor_ms;
    uint32_t last_received_ms;
    uint32_t stuck_count;
    uint32_t invalid_count;
    uint32_t valid_count;
    bool has_prev_sensor;
    bool has_last_received_ms;
} AltHoldState;

/* Reset all state to INIT. Resets every tracking field:
 * mode, integrator, prev_error, last_sensor_m/ms,
 * last_received_ms, stuck_count, invalid_count, valid_count,
 * has_prev_sensor and has_last_received_ms. Call once before
 * the first update and to deliberately leave FAILSAFE. */
void AltHold_Init(AltHoldState *state);

/* One fixed-dt update.
 *
 * Inputs: setpoint_m (desired altitude, m),
 *         measured_m (sensor altitude, m),
 *         timestamp_ms (sensor timestamp, ms, 32-bit wrapping).
 * Output: *output_norm_out, normalised thrust correction.
 *         It is 0.0 in INIT and FAILSAFE.
 * Returns: the sensor status of this sample (SENSOR_OK or the
 *          fault found). The new mode is in state->mode.
 *
 * A NULL state, config or output pointer is treated as a caller
 * error: the function returns SENSOR_OUT_OF_RANGE and writes
 * nothing. It never crashes on NULL; tests check this.
 */
SensorStatus AltHold_Update(AltHoldState *state,
                            const AltHoldConfig *config,
                            float setpoint_m,
                            float measured_m,
                            uint32_t timestamp_ms,
                            float *output_norm_out);

#ifdef __cplusplus
}
#endif

#endif /* AEROVERIFY_ALTITUDE_HOLD_H */
