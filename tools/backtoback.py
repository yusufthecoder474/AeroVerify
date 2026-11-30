#!/usr/bin/env python3
"""AeroVerify back-to-back verification (Tier 2, Step 1).

Runs an independent Python reference model of the C
altitude-hold controller side by side with the actual C
implementation, on identical deterministic stimuli, and
compares every output and every controller state field.

This is DO-178C-INSPIRED, NOT certification evidence.
Agreement between the two implementations shows the
Python model reproduces the C behaviour on the tested
stimuli; it is not a proof of equivalence, and it is
not certification evidence.

How it works
------------
1. The C implementation (firmware-c/altitude_hold.c ONLY)
   is compiled as a shared library with the strict C99
   flags, inside a temporary directory, and loaded with
   ctypes.CDLL. No CMake build configuration is created
   or modified, and no firmware file is changed.
2. The Python reference model is ordinary Python code
   that re-implements the specified behaviour from
   altitude_hold.h / altitude_hold.c. It never calls the
   C implementation to calculate its expected output.
3. Both implementations run the same three deterministic
   scenarios (Step, Ramp, Sensor Dropout) with the same
   controller configuration, and after every update all
   13 compared values are checked: returned SensorStatus,
   mode, output, integrator, previous error, last sensor
   altitude/timestamp, last received timestamp, stuck /
   invalid / valid counts, and both boolean flags.

Float32 accuracy
----------------
Python floats are double precision; the C controller is
float32. Every intermediate calculation in the reference
model is rounded to float32 with ctypes.c_float, in the
same order the C code evaluates its expressions: inputs,
error, integrator multiplication and accumulation,
integrator clamping, derivative, P/I/D terms, PID output
additions, conditional integration, and the final output.
Plain Python double arithmetic is never used for a value
the C code holds in a float.

Scenarios (all use kp 0.08, ki 0.12, kd 0.002,
integrator limit 5.0, output limits -1.0 / +1.0)
------------------------------------------------
Step: 40 samples, 20 ms apart from 0, measured rises
  90.0 + 0.15*i, setpoint 100.0 for i < 10 then 115.0.
Ramp: 40 samples, 20 ms apart from 0, setpoint
  100.0 + 0.5*i, measured 94.0 + 0.2*i.
Sensor Dropout: 9 samples with timestamps
  0, 20, 160, 180, 320, 460, 600, 740, 880 ms and
  measurements 90.0 to 94.0 in 0.5 steps, setpoint 100.0.
  This is SIMULATED LATE SENSOR DELIVERY using timestamp
  gaps: the 140 ms gaps trigger SENSOR_STALE, the
  controller enters DEGRADED, a timely sample recovers
  to ACTIVE, then five consecutive late samples drive it
  to latched FAILSAFE with zero output. The current API
  has no explicit missing-sensor parameter, so this is
  NOT physical sensor-disconnection testing; no such
  claim is made.

Comparison
----------
Integer, enum and boolean fields must match exactly.
Float fields (output, integrator, previous error, last
sensor altitude) must match within the absolute
tolerance (default 1e-3). A scenario passes only when
its maximum output and integrator errors are within
tolerance and every exact comparison matches.

Usage (from the project root, on a machine with GCC 14):
    python3 tools/backtoback.py

The report is printed to stdout and saved as
build/backtoback-summary.json (relative to the
project root).

Exit codes:
    0  all three scenarios pass.
    1  C and Python outputs or controller states disagree.
    2  compiler unavailable, shared-library compilation
       failure, library-loading error, missing source
       file, invalid command, or another environment /
       tool error.

Python standard library only. No third-party packages.
"""

from __future__ import annotations

import argparse
import ctypes
import json
import math
import shutil
import subprocess
import sys
import tempfile
from dataclasses import dataclass, field
from enum import IntEnum
from pathlib import Path

DEFAULT_TOLERANCE = 1e-3
DEFAULT_COMPILER = "gcc-14"

# Generous per-command limit; compiling one C file takes
# seconds. A timeout is a tool/environment failure.
COMMAND_TIMEOUT_SECONDS = 300

# Output kept in error messages for a failed step, so a
# failure can be diagnosed without re-running.
OUTPUT_TAIL_CHARS = 2000

# Controller constants, copied from altitude_hold.h.
# DT_S is rounded to float32 (0.02f) exactly as the C
# compiler rounds the literal.
DT_S = ctypes.c_float(0.02).value
ALT_MIN_M = 0.0
ALT_MAX_M = 1000.0
ALT_STALE_TIMEOUT_MS = 100
ALT_STUCK_COUNT = 10
ALT_HOLD_DEGRADED_LIMIT = 5


class BackToBackError(Exception):
    """Tool/environment error (exit 2)."""


class AltHoldMode(IntEnum):
    ALT_MODE_INIT = 0
    ALT_MODE_ACTIVE = 1
    ALT_MODE_DEGRADED = 2
    ALT_MODE_FAILSAFE = 3


class SensorStatus(IntEnum):
    SENSOR_OK = 0
    SENSOR_OUT_OF_RANGE = 1
    SENSOR_STALE = 2
    SENSOR_STUCK = 3


def f32(value: float) -> float:
    """Round a Python (double) value to float32, as C does
    whenever it stores a value in a float variable."""
    return ctypes.c_float(value).value


def u32(value: int) -> int:
    """Apply uint32_t wraparound, matching C unsigned arithmetic."""
    return value & 0xFFFFFFFF


def clamp_float(value: float, low: float, high: float) -> float:
    """Python copy of the C ClampFloat() helper."""
    result = value
    if result < low:
        result = low
    if result > high:
        result = high
    return result


# ----------------------------------------------------------------
# ctypes structures: exact field order and types from
# altitude_hold.h. GCC lays out enums as int, so c_int is
# used for the mode field; c_float for C float, c_uint32
# for uint32_t, c_bool for bool.
# ----------------------------------------------------------------

class AltHoldConfigC(ctypes.Structure):
    _fields_ = [
        ("kp_1_per_m", ctypes.c_float),
        ("ki_1_per_m_s", ctypes.c_float),
        ("kd_s_per_m", ctypes.c_float),
        ("integrator_limit_m_s", ctypes.c_float),
        ("output_min_norm", ctypes.c_float),
        ("output_max_norm", ctypes.c_float),
    ]


class AltHoldStateC(ctypes.Structure):
    _fields_ = [
        ("mode", ctypes.c_int),
        ("integrator_m_s", ctypes.c_float),
        ("prev_error_m", ctypes.c_float),
        ("last_sensor_m", ctypes.c_float),
        ("last_sensor_ms", ctypes.c_uint32),
        ("last_received_ms", ctypes.c_uint32),
        ("stuck_count", ctypes.c_uint32),
        ("invalid_count", ctypes.c_uint32),
        ("valid_count", ctypes.c_uint32),
        ("has_prev_sensor", ctypes.c_bool),
        ("has_last_received_ms", ctypes.c_bool),
    ]


@dataclass(frozen=True)
class ControllerConfig:
    """The controller configuration, as specified for all
    three scenarios. Values are the specified numbers; the
    C side stores them as float32 struct fields and the
    Python model rounds them to float32 when it is built,
    so both sides multiply the same float32 values."""

    kp_1_per_m: float = 0.08
    ki_1_per_m_s: float = 0.12
    kd_s_per_m: float = 0.002
    integrator_limit_m_s: float = 5.0
    output_min_norm: float = -1.0
    output_max_norm: float = 1.0

    def to_json(self) -> dict:
        return {
            "kp_1_per_m": self.kp_1_per_m,
            "ki_1_per_m_s": self.ki_1_per_m_s,
            "kd_s_per_m": self.kd_s_per_m,
            "integrator_limit_m_s": self.integrator_limit_m_s,
            "output_min_norm": self.output_min_norm,
            "output_max_norm": self.output_max_norm,
        }

    def to_ctypes(self) -> AltHoldConfigC:
        return AltHoldConfigC(
            kp_1_per_m=self.kp_1_per_m,
            ki_1_per_m_s=self.ki_1_per_m_s,
            kd_s_per_m=self.kd_s_per_m,
            integrator_limit_m_s=self.integrator_limit_m_s,
            output_min_norm=self.output_min_norm,
            output_max_norm=self.output_max_norm,
        )


@dataclass
class SampleResult:
    """One update, from either implementation. Field names
    match the C struct fields; status and mode are the
    integer enum values."""

    status: int
    mode: int
    output: float
    integrator_m_s: float
    prev_error_m: float
    last_sensor_m: float
    last_sensor_ms: int
    last_received_ms: int
    stuck_count: int
    invalid_count: int
    valid_count: int
    has_prev_sensor: bool
    has_last_received_ms: bool


# Float fields, compared with the absolute tolerance.
FLOAT_FIELDS: tuple[str, ...] = (
    "output",
    "integrator_m_s",
    "prev_error_m",
    "last_sensor_m",
)

# Integer / enum / boolean fields, which must match exactly.
# Status and mode are reported separately; the rest count
# as state mismatches.
EXACT_STATE_FIELDS: tuple[str, ...] = (
    "last_sensor_ms",
    "last_received_ms",
    "stuck_count",
    "invalid_count",
    "valid_count",
    "has_prev_sensor",
    "has_last_received_ms",
)


# ----------------------------------------------------------------
# C implementation, via the shared library.
# ----------------------------------------------------------------

class CController:
    """The C controller, loaded from the shared library."""

    def __init__(self, library: ctypes.CDLL,
                 config: ControllerConfig) -> None:
        self._lib = library
        self._config = config.to_ctypes()
        self._state = AltHoldStateC()
        self._lib.AltHold_Init(ctypes.byref(self._state))

    def update(self, setpoint_m: float, measured_m: float,
               timestamp_ms: int) -> SampleResult:
        output = ctypes.c_float()
        status = self._lib.AltHold_Update(
            ctypes.byref(self._state),
            ctypes.byref(self._config),
            setpoint_m,
            measured_m,
            timestamp_ms,
            ctypes.byref(output),
        )
        return SampleResult(
            status=int(status),
            mode=int(self._state.mode),
            output=float(output.value),
            integrator_m_s=float(self._state.integrator_m_s),
            prev_error_m=float(self._state.prev_error_m),
            last_sensor_m=float(self._state.last_sensor_m),
            last_sensor_ms=int(self._state.last_sensor_ms),
            last_received_ms=int(self._state.last_received_ms),
            stuck_count=int(self._state.stuck_count),
            invalid_count=int(self._state.invalid_count),
            valid_count=int(self._state.valid_count),
            has_prev_sensor=bool(self._state.has_prev_sensor),
            has_last_received_ms=bool(
                self._state.has_last_received_ms),
        )


# ----------------------------------------------------------------
# Independent Python reference model.
#
# Ordinary Python code that re-implements the behaviour
# specified in altitude_hold.h / altitude_hold.c. It never
# calls the C implementation. Every arithmetic step is
# rounded with f32(), in the same order the C code
# evaluates its expressions.
# ----------------------------------------------------------------

class PythonReference:
    """Independent Python reference model of the controller."""

    def __init__(self, config: ControllerConfig) -> None:
        # The C side stores the config in a float32 struct, so
        # the model rounds every config value to float32 up
        # front. Multiplying the raw double (e.g. 0.08) and
        # rounding afterwards can differ by one float32 ULP
        # from multiplying the float32 struct value.
        self.kp_1_per_m = f32(config.kp_1_per_m)
        self.ki_1_per_m_s = f32(config.ki_1_per_m_s)
        self.kd_s_per_m = f32(config.kd_s_per_m)
        self.integrator_limit_m_s = f32(config.integrator_limit_m_s)
        self.output_min_norm = f32(config.output_min_norm)
        self.output_max_norm = f32(config.output_max_norm)
        # AltHold_Init(): every field reset.
        self.mode = AltHoldMode.ALT_MODE_INIT
        self.integrator_m_s = f32(0.0)
        self.prev_error_m = f32(0.0)
        self.last_sensor_m = f32(0.0)
        self.last_sensor_ms = 0
        self.last_received_ms = 0
        self.stuck_count = 0
        self.invalid_count = 0
        self.valid_count = 0
        self.has_prev_sensor = False
        self.has_last_received_ms = False
        self._integrator_before_m_s = f32(0.0)

    # -- helpers, mirroring the C static functions ----------

    def _is_in_range(self, measured_m: float) -> bool:
        return (measured_m >= f32(ALT_MIN_M)
                and measured_m <= f32(ALT_MAX_M))

    def _is_stale(self, timestamp_ms: int,
                  last_received_ms: int) -> bool:
        difference = (timestamp_ms - last_received_ms) & 0xFFFFFFFF
        return difference > ALT_STALE_TIMEOUT_MS

    def _update_stuck_run(self, measured_m: float) -> None:
        if not self.has_prev_sensor:
            self.stuck_count = 1
            return
        if measured_m == self.last_sensor_m:
            self.stuck_count = u32(self.stuck_count + 1)
            return
        self.stuck_count = 1

    def _validate(self, measured_m: float,
                  timestamp_ms: int) -> SensorStatus:
        # Validation order: range, stale, stuck.
        if not self._is_in_range(measured_m):
            return SensorStatus.SENSOR_OUT_OF_RANGE
        if self.has_last_received_ms:
            if self._is_stale(timestamp_ms, self.last_received_ms):
                return SensorStatus.SENSOR_STALE
        self._update_stuck_run(measured_m)
        if self.stuck_count >= ALT_STUCK_COUNT:
            return SensorStatus.SENSOR_STUCK
        return SensorStatus.SENSOR_OK

    def _record_received_timestamp(self, timestamp_ms: int) -> None:
        self.last_received_ms = timestamp_ms
        self.has_last_received_ms = True

    def _record_sensor(self, measured_m: float,
                       timestamp_ms: int) -> None:
        self.last_sensor_m = measured_m
        self.last_sensor_ms = timestamp_ms
        self.has_prev_sensor = True
        self.valid_count = u32(self.valid_count + 1)
        self.invalid_count = 0

    def _on_invalid_sample(self) -> None:
        self.invalid_count = u32(self.invalid_count + 1)
        if self.mode == AltHoldMode.ALT_MODE_ACTIVE:
            self.mode = AltHoldMode.ALT_MODE_DEGRADED
        elif self.mode == AltHoldMode.ALT_MODE_DEGRADED:
            if self.invalid_count >= ALT_HOLD_DEGRADED_LIMIT:
                self.mode = AltHoldMode.ALT_MODE_FAILSAFE

    def _pid_step(self, error_m: float) -> float:
        # Integrator: accumulate, then clamp to +/- limit.
        self._integrator_before_m_s = self.integrator_m_s
        product = f32(error_m * DT_S)
        self.integrator_m_s = f32(self.integrator_m_s + product)
        self.integrator_m_s = clamp_float(
            self.integrator_m_s,
            f32(-self.integrator_limit_m_s),
            self.integrator_limit_m_s,
        )
        # Derivative against the previous error, then update it.
        derivative = f32(f32(error_m - self.prev_error_m) / DT_S)
        self.prev_error_m = error_m
        p_term = f32(self.kp_1_per_m * error_m)
        i_term = f32(self.ki_1_per_m_s * self.integrator_m_s)
        d_term = f32(self.kd_s_per_m * derivative)
        return f32(f32(p_term + i_term) + d_term)

    # -- the one public update, mirroring AltHold_Update() --

    def update(self, setpoint_m: float, measured_m: float,
               timestamp_ms: int) -> SampleResult:
        # C parameters arrive as float: round inputs first.
        setpoint = f32(setpoint_m)
        measured = f32(measured_m)
        timestamp = timestamp_ms & 0xFFFFFFFF
        output = f32(0.0)

        status = self._validate(measured, timestamp)

        # Recorded after validation, on every received sample,
        # including invalid samples and FAILSAFE samples.
        self._record_received_timestamp(timestamp)

        # FAILSAFE is latched: validate, then return the
        # status with output still zero.
        if self.mode == AltHoldMode.ALT_MODE_FAILSAFE:
            return self._snapshot(status, output)

        if status != SensorStatus.SENSOR_OK:
            self._on_invalid_sample()
            return self._snapshot(status, output)

        self._record_sensor(measured, timestamp)

        if self.mode == AltHoldMode.ALT_MODE_INIT:
            self.mode = AltHoldMode.ALT_MODE_ACTIVE
        if self.mode == AltHoldMode.ALT_MODE_DEGRADED:
            self.mode = AltHoldMode.ALT_MODE_ACTIVE

        error = f32(setpoint - measured)
        output = self._pid_step(error)

        # Conditional integration: if the raw output exceeds
        # a limit and the error pushes further the same way,
        # undo this step's integration.
        if output > self.output_max_norm:
            if error > f32(0.0):
                self.integrator_m_s = self._integrator_before_m_s
        if output < self.output_min_norm:
            if error < f32(0.0):
                self.integrator_m_s = self._integrator_before_m_s

        output = clamp_float(
            output,
            self.output_min_norm,
            self.output_max_norm,
        )
        return self._snapshot(SensorStatus.SENSOR_OK, output)

    def _snapshot(self, status: SensorStatus,
                  output: float) -> SampleResult:
        return SampleResult(
            status=int(status),
            mode=int(self.mode),
            output=float(output),
            integrator_m_s=float(self.integrator_m_s),
            prev_error_m=float(self.prev_error_m),
            last_sensor_m=float(self.last_sensor_m),
            last_sensor_ms=int(self.last_sensor_ms),
            last_received_ms=int(self.last_received_ms),
            stuck_count=int(self.stuck_count),
            invalid_count=int(self.invalid_count),
            valid_count=int(self.valid_count),
            has_prev_sensor=bool(self.has_prev_sensor),
            has_last_received_ms=bool(self.has_last_received_ms),
        )


# ----------------------------------------------------------------
# Deterministic stimuli.
# ----------------------------------------------------------------

@dataclass(frozen=True)
class Sample:
    timestamp_ms: int
    setpoint_m: float
    measured_m: float


SCENARIO_CONFIG = ControllerConfig()


def step_samples() -> list[Sample]:
    """Scenario 1: step input, 40 samples, 20 ms apart."""
    samples = []
    for i in range(40):
        setpoint = 100.0 if i < 10 else 115.0
        samples.append(Sample(
            timestamp_ms=i * 20,
            setpoint_m=setpoint,
            measured_m=90.0 + (0.15 * i),
        ))
    return samples


def ramp_samples() -> list[Sample]:
    """Scenario 2: ramp input, 40 samples, 20 ms apart."""
    return [
        Sample(
            timestamp_ms=i * 20,
            setpoint_m=100.0 + (0.5 * i),
            measured_m=94.0 + (0.2 * i),
        )
        for i in range(40)
    ]


def dropout_samples() -> list[Sample]:
    """Scenario 3: simulated late sensor delivery.

    Timestamp gaps of 140 ms stand in for late delivery:
    the API has no explicit missing-sensor parameter, so
    this is NOT physical sensor-disconnection testing.
    """
    timestamps = [0, 20, 160, 180, 320, 460, 600, 740, 880]
    measurements = [90.0, 90.5, 91.0, 91.5, 92.0,
                    92.5, 93.0, 93.5, 94.0]
    return [
        Sample(timestamp_ms=ts, setpoint_m=100.0, measured_m=m)
        for ts, m in zip(timestamps, measurements)
    ]


SCENARIOS: tuple[tuple[str, object, str], ...] = (
    ("Step", step_samples,
     "Step input: setpoint 100.0 then 115.0, measured rising "
     "90.0 + 0.15*i."),
    ("Ramp", ramp_samples,
     "Ramp input: setpoint 100.0 + 0.5*i, measured "
     "94.0 + 0.2*i."),
    ("Sensor Dropout", dropout_samples,
     "Simulated late sensor delivery using timestamp gaps "
     "(140 ms gaps trigger SENSOR_STALE); not physical "
     "sensor-disconnection testing."),
)


def validate_stimulus(samples: list[Sample]) -> None:
    """Every reading must remain within the valid sensor
    range, as the scenarios specify."""
    for sample in samples:
        if not (ALT_MIN_M <= sample.measured_m <= ALT_MAX_M):
            raise BackToBackError(
                "Stimulus measured_m "
                f"{sample.measured_m} at "
                f"{sample.timestamp_ms} ms is outside the valid "
                "sensor range 0-1000 m."
            )
        if not (0 <= sample.timestamp_ms <= 0xFFFFFFFF):
            raise BackToBackError(
                "Stimulus timestamp "
                f"{sample.timestamp_ms} does not fit uint32_t."
            )


# ----------------------------------------------------------------
# Comparison and reporting.
# ----------------------------------------------------------------

@dataclass
class ScenarioResult:
    name: str
    note: str
    sample_count: int
    tolerance: float = DEFAULT_TOLERANCE
    max_output_error: float = 0.0
    max_integrator_error: float = 0.0
    status_mismatches: int = 0
    mode_mismatches: int = 0
    state_mismatches: int = 0
    mismatches: list[dict] = field(default_factory=list)

    @property
    def passed(self) -> bool:
        # A scenario passes only when the maximum errors are
        # within tolerance and every exact comparison matches.
        # (A float error above tolerance also records a state
        # mismatch, so both conditions are checked here.)
        return (
            self.max_output_error <= self.tolerance
            and self.max_integrator_error <= self.tolerance
            and self.status_mismatches == 0
            and self.mode_mismatches == 0
            and self.state_mismatches == 0
        )

    def to_json(self) -> dict:
        return {
            "name": self.name,
            "note": self.note,
            "samples": self.sample_count,
            "max_output_error": self.max_output_error,
            "max_integrator_error": self.max_integrator_error,
            "status_mismatches": self.status_mismatches,
            "mode_mismatches": self.mode_mismatches,
            "state_mismatches": self.state_mismatches,
            "result": "PASS" if self.passed else "FAIL",
            "mismatches": self.mismatches,
        }


def run_scenario(name: str, note: str, samples: list[Sample],
                 library: ctypes.CDLL, tolerance: float
                 ) -> ScenarioResult:
    """Run both implementations on the same samples and
    compare all 13 values after every update."""
    validate_stimulus(samples)
    result = ScenarioResult(
        name=name, note=note, sample_count=len(samples),
        tolerance=tolerance)
    c_controller = CController(library, SCENARIO_CONFIG)
    python_model = PythonReference(SCENARIO_CONFIG)

    for index, sample in enumerate(samples):
        c_result = c_controller.update(
            sample.setpoint_m, sample.measured_m,
            sample.timestamp_ms)
        py_result = python_model.update(
            sample.setpoint_m, sample.measured_m,
            sample.timestamp_ms)

        output_error = abs(c_result.output - py_result.output)
        integrator_error = abs(
            c_result.integrator_m_s - py_result.integrator_m_s)
        result.max_output_error = max(
            result.max_output_error, output_error)
        result.max_integrator_error = max(
            result.max_integrator_error, integrator_error)

        sample_state_mismatch = False
        if c_result.status != py_result.status:
            result.status_mismatches += 1
            result.mismatches.append({
                "sample": index, "field": "status",
                "c": c_result.status, "python": py_result.status,
            })
        if c_result.mode != py_result.mode:
            result.mode_mismatches += 1
            result.mismatches.append({
                "sample": index, "field": "mode",
                "c": c_result.mode, "python": py_result.mode,
            })
        for field_name in FLOAT_FIELDS:
            c_value = getattr(c_result, field_name)
            py_value = getattr(py_result, field_name)
            if abs(c_value - py_value) > tolerance:
                sample_state_mismatch = True
                result.mismatches.append({
                    "sample": index, "field": field_name,
                    "c": c_value, "python": py_value,
                })
        for field_name in EXACT_STATE_FIELDS:
            c_value = getattr(c_result, field_name)
            py_value = getattr(py_result, field_name)
            if c_value != py_value:
                sample_state_mismatch = True
                result.mismatches.append({
                    "sample": index, "field": field_name,
                    "c": c_value, "python": py_value,
                })
        if sample_state_mismatch:
            result.state_mismatches += 1

    return result


def print_report(scenarios: list[ScenarioResult],
                 compiler_version: str, tolerance: float) -> None:
    print("AEROVERIFY BACK-TO-BACK VERIFICATION REPORT")
    print()
    print(f"Compiler: {compiler_version}")
    print()
    print(f"Tolerance: {tolerance}")
    print()
    for scenario in scenarios:
        print(f"SCENARIO: {scenario.name}")
        print(f"Samples: {scenario.sample_count}")
        print("Maximum output error: "
              f"{scenario.max_output_error!r}")
        print("Maximum integrator error: "
              f"{scenario.max_integrator_error!r}")
        print(f"Status mismatches: {scenario.status_mismatches}")
        print(f"Mode mismatches: {scenario.mode_mismatches}")
        print(f"State mismatches: {scenario.state_mismatches}")
        print("Result: "
              f"{'PASS' if scenario.passed else 'FAIL'}")
        print()
    final = "PASS" if all(s.passed for s in scenarios) else "FAIL"
    print(f"Final result: {final}")


def save_summary(scenarios: list[ScenarioResult],
                 compiler: str, compiler_version: str,
                 tolerance: float, output_path: Path) -> None:
    final = "PASS" if all(s.passed for s in scenarios) else "FAIL"
    summary = {
        "tool": "tools/backtoback.py",
        "compiler": compiler,
        "compiler_version": compiler_version,
        "tolerance": tolerance,
        "configuration": SCENARIO_CONFIG.to_json(),
        "scenarios": [s.to_json() for s in scenarios],
        "final_result": final,
    }
    try:
        output_path.parent.mkdir(parents=True, exist_ok=True)
        output_path.write_text(
            json.dumps(summary, indent=2) + "\n", encoding="utf-8")
    except OSError as exc:
        raise BackToBackError(
            f"Could not write the summary JSON to {output_path}: "
            f"{exc}"
        ) from exc


# ----------------------------------------------------------------
# Shared-library build and tool plumbing.
# ----------------------------------------------------------------

@dataclass
class CommandResult:
    command: list[str]
    returncode: int
    stdout: str
    stderr: str

    @property
    def succeeded(self) -> bool:
        return self.returncode == 0

    def output_tail(self) -> str:
        text = (self.stdout + self.stderr).strip()
        if len(text) > OUTPUT_TAIL_CHARS:
            text = "...(truncated)\n" + text[-OUTPUT_TAIL_CHARS:]
        return text


def run_command(command: list[str], cwd: Path) -> CommandResult:
    try:
        completed = subprocess.run(
            command, cwd=cwd, capture_output=True, text=True,
            timeout=COMMAND_TIMEOUT_SECONDS,
        )
    except subprocess.TimeoutExpired as exc:
        raise BackToBackError(
            f"Command timed out after {COMMAND_TIMEOUT_SECONDS}s: "
            f"{' '.join(command)}"
        ) from exc
    except OSError as exc:
        raise BackToBackError(
            f"Could not run {' '.join(command)}: {exc}"
        ) from exc
    return CommandResult(
        command=command,
        returncode=completed.returncode,
        stdout=completed.stdout,
        stderr=completed.stderr,
    )


def find_project_root() -> Path:
    """Project root is the parent of the tools/ directory."""
    return Path(__file__).resolve().parent.parent


def compiler_version(compiler_cmd: str) -> str:
    """First line of '<compiler> --version', for the report."""
    result = run_command([compiler_cmd, "--version"], cwd=Path.cwd())
    if not result.succeeded or not result.stdout.strip():
        raise BackToBackError(
            f"Could not determine the version of {compiler_cmd}."
        )
    return result.stdout.strip().splitlines()[0]


def build_shared_library(root: Path, compiler_cmd: str,
                         temp_dir: Path) -> Path:
    """Compile firmware-c/altitude_hold.c ONLY as a shared
    library inside the temporary directory."""
    source = root / "firmware-c" / "altitude_hold.c"
    if not source.is_file():
        raise BackToBackError(
            f"Missing source file: {source}")
    library_path = temp_dir / "libalthold.so"
    result = run_command(
        [
            compiler_cmd,
            "-std=c99", "-pedantic", "-Wall", "-Wextra", "-Werror",
            "-fPIC", "-shared",
            f"-I{root / 'firmware-c'}",
            str(source),
            "-o", str(library_path),
        ],
        cwd=root,
    )
    if not result.succeeded:
        raise BackToBackError(
            "Shared-library compilation failed:\n"
            + result.output_tail()
        )
    if not library_path.is_file():
        raise BackToBackError(
            f"Shared library was not built: {library_path}")
    return library_path


def load_library(library_path: Path) -> ctypes.CDLL:
    """Load the shared library and set the real function
    signatures from altitude_hold.h. No signature is
    guessed: AltHold_Init takes a state pointer and returns
    nothing; AltHold_Update takes state, config, two
    floats, a uint32 timestamp and a float output pointer,
    and returns SensorStatus as int."""
    try:
        library = ctypes.CDLL(str(library_path))
    except OSError as exc:
        raise BackToBackError(
            f"Could not load the shared library "
            f"{library_path}: {exc}"
        ) from exc
    library.AltHold_Init.argtypes = [ctypes.POINTER(AltHoldStateC)]
    library.AltHold_Init.restype = None
    library.AltHold_Update.argtypes = [
        ctypes.POINTER(AltHoldStateC),
        ctypes.POINTER(AltHoldConfigC),
        ctypes.c_float,
        ctypes.c_float,
        ctypes.c_uint32,
        ctypes.POINTER(ctypes.c_float),
    ]
    library.AltHold_Update.restype = ctypes.c_int
    return library


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description="Run the Python reference model of the "
                    "altitude-hold controller back-to-back "
                    "against the C implementation, on three "
                    "deterministic scenarios."
    )
    parser.add_argument(
        "--root",
        type=Path,
        default=None,
        help="Project root (default: parent of the tools/ directory).",
    )
    parser.add_argument(
        "--compiler",
        default=DEFAULT_COMPILER,
        help="C compiler command (default: gcc-14).",
    )
    parser.add_argument(
        "--tolerance",
        type=float,
        default=DEFAULT_TOLERANCE,
        help="Absolute float tolerance (default: 1e-3).",
    )
    parser.add_argument(
        "--output",
        type=Path,
        default=None,
        help="Summary JSON path (default: "
             "build/backtoback-summary.json under the root).",
    )
    args = parser.parse_args(argv)

    root = args.root.resolve() if args.root else find_project_root()
    output_path = (args.output if args.output
                   else root / "build" / "backtoback-summary.json")

    if not math.isfinite(args.tolerance) or args.tolerance <= 0:
        print("Error: tolerance must be a positive finite number.",
              file=sys.stderr)
        return 2
    if shutil.which(args.compiler) is None:
        print(f"Error: compiler not found on PATH: {args.compiler}",
              file=sys.stderr)
        return 2

    try:
        version = compiler_version(args.compiler)
        with tempfile.TemporaryDirectory(
                prefix="aerovverify-backtoback-") as tmp:
            temp_dir = Path(tmp)
            library_path = build_shared_library(
                root, args.compiler, temp_dir)
            library = load_library(library_path)
            scenarios = [
                run_scenario(name, note, generator(), library,
                             args.tolerance)
                for name, generator, note in SCENARIOS
            ]
        print_report(scenarios, version, args.tolerance)
        save_summary(scenarios, args.compiler, version,
                     args.tolerance, output_path)
    except BackToBackError as exc:
        print(f"Error: {exc}", file=sys.stderr)
        return 2

    print()
    print(f"Summary saved to: {output_path}")
    return 0 if all(s.passed for s in scenarios) else 1


if __name__ == "__main__":
    sys.exit(main())
