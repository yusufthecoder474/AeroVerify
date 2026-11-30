#!/usr/bin/env python3
"""AeroVerify mutation testing runner (Tier 1, Step 6).

Demonstrates whether the existing requirements-based
Unity tests detect deliberately introduced software
faults, using five hand-written mutants.

This is DO-178C-INSPIRED, NOT certification evidence.
A mutation score is a test-suite adequacy signal only;
it says nothing about certification.

The five mutants (each targets exactly one source
location; the original text must occur exactly once):

    MUTANT-001  LLR-005  Altitude boundary: IsInRange()
                ``<= ALT_MAX_M`` becomes ``< ALT_MAX_M``,
                so a measurement of exactly 1000 m is
                wrongly rejected. The exactly-1000 m
                boundary test should kill it.
    MUTANT-002  LLR-006  Stale threshold: IsStale()
                ``> ALT_STALE_TIMEOUT_MS`` becomes
                ``>= ALT_STALE_TIMEOUT_MS``, so a sample
                exactly 100 ms after the previous one is
                wrongly stale. The exactly-100 ms test
                should kill it.
    MUTANT-003  LLR-009  Stuck threshold: ValidateSensor()
                ``stuck_count >= ALT_STUCK_COUNT`` becomes
                ``stuck_count > ALT_STUCK_COUNT``, so the
                10th identical sample no longer reports
                SENSOR_STUCK. The tenth-sample test
                should kill it.
    MUTANT-004  LLR-017  PID output limitation: the final
                output clamp call passes
                ``output_max_norm + 1.0f`` instead of
                ``output_max_norm`` as its upper bound,
                so a saturated positive output is clamped
                to 2.0 instead of 1.0. The positive
                output-clamping test should kill it.
    MUTANT-005  LLR-018  CRC calculation: Protocol_Crc16()
                starts from ``0x0000U`` instead of
                ``PROTOCOL_CRC_INIT`` (0xFFFF), so every
                computed CRC is wrong. The known-vector
                test ("123456789" -> 0x29B1) should
                kill it.

How the real project is protected
---------------------------------
The real repository is never modified. For the baseline
and for every mutant, the script creates an isolated
temporary project directory with tempfile.TemporaryDirectory(),
copies CMakeLists.txt, firmware-c/ and tests/ (which
includes the vendored Unity library at tests/unity/)
into it, and applies the mutation only to that copy.
The build directory lives inside the temporary directory,
and the whole directory is deleted automatically when
the run finishes. No mutant can touch the real firmware
files, the real tests, requirements.csv, CMakeLists.txt
or the real build directory.

Classification
--------------
KILLED:   the mutant compiles and the Unity tests fail.
SURVIVED: the mutant compiles and the Unity tests pass.
INVALID:  the mutant does not compile, its original text
          does not occur exactly once, or it cannot be
          applied. A compilation failure is NOT a kill.
          Invalid mutants are reported separately and
          are NOT counted in the mutation score.
A CMake configuration failure is a tool/environment
error (exit 2), never an INVALID mutant: configuration
does not depend on the mutated source, so a failure
there says nothing about the mutant.

Mutation score = killed / (killed + survived) * 100.
If every mutant is invalid, the score is N/A.

Surviving mutants do NOT cause a non-zero exit code.
They are reported with the test scenario that is
probably missing; requirements and tests are never
modified automatically.

Usage (from the project root, on a machine with GCC 14
and Unity v2.7.0 vendored at tests/unity/src/):
    python3 tools/mutants.py

Results are printed to stdout and saved as
build-mutants/mutation-summary.json (relative to the
project root).

Exit codes:
    0  experiment completed successfully, including
       when some mutants survive or are invalid.
    1  the unmodified baseline tests fail; mutants
       are not run.
    2  tool/environment error (missing compiler, CMake,
       CTest, project files or Unity), CMake
       configuration failure, baseline build failure,
       or an invalid mutation specification in this
       script. Configuration and compilation are
       separate steps: a configuration failure is
       always a tool error, while a mutant compilation
       failure is INVALID.

Python standard library only. No third-party packages.
"""

from __future__ import annotations

import argparse
import json
import re
import shutil
import subprocess
import sys
import tempfile
from dataclasses import dataclass, field
from pathlib import Path

# One Unity run prints e.g. "71 Tests 0 Failures 0 Ignored".
UNITY_SUMMARY_RE = re.compile(r"(\d+) Tests (\d+) Failures (\d+) Ignored")

# Generous per-command limit; a normal configure/build/test
# run takes seconds. A timeout is a tool/environment
# failure, not a mutant property.
COMMAND_TIMEOUT_SECONDS = 300

# Output kept in the JSON report for a failed step, so a
# failure can be diagnosed without re-running.
OUTPUT_TAIL_CHARS = 2000


class MutantError(Exception):
    """Tool/environment error, or an invalid mutation specification."""


class MutantApplicationError(Exception):
    """One mutant cannot be applied; it is INVALID, not fatal."""


@dataclass(frozen=True)
class MutantSpec:
    """One hand-written mutant."""

    mutant_id: str
    description: str
    target_llr: str
    relative_path: str
    original: str
    replacement: str
    survivor_note: str


@dataclass
class CommandResult:
    """Captured result of one subprocess invocation."""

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


@dataclass
class MutantResult:
    """Outcome of one mutant run."""

    spec: MutantSpec
    compile_result: str = "not attempted"
    test_result: str = "not run"
    classification: str = "invalid"
    detail: str = ""

    def to_json(self) -> dict:
        return {
            "id": self.spec.mutant_id,
            "description": self.spec.description,
            "target_llr": self.spec.target_llr,
            "file": self.spec.relative_path,
            "compile_result": self.compile_result,
            "test_result": self.test_result,
            "classification": self.classification,
            "detail": self.detail,
            "survivor_note": self.spec.survivor_note,
        }


@dataclass
class BaselineResult:
    build_status: str = "not run"
    test_status: str = "not run"
    test_count: int | None = None

    def to_json(self) -> dict:
        return {
            "build": self.build_status,
            "tests": self.test_status,
            "test_count": self.test_count,
        }


@dataclass
class RunSummary:
    baseline: BaselineResult = field(default_factory=BaselineResult)
    mutants: list[MutantResult] = field(default_factory=list)

    @property
    def killed(self) -> int:
        return sum(1 for m in self.mutants if m.classification == "killed")

    @property
    def survived(self) -> int:
        return sum(1 for m in self.mutants if m.classification == "survived")

    @property
    def invalid(self) -> int:
        return sum(1 for m in self.mutants if m.classification == "invalid")

    @property
    def score(self) -> float | None:
        denominator = self.killed + self.survived
        if denominator == 0:
            return None
        return self.killed / denominator * 100.0

    def to_json(self, root: Path, compiler: str, compiler_version: str,
                cmake_cmd: str, ctest_cmd: str) -> dict:
        return {
            "tool": "tools/mutants.py",
            "project_root": str(root),
            "compiler": compiler,
            "compiler_version": compiler_version,
            "cmake": cmake_cmd,
            "ctest": ctest_cmd,
            "baseline": self.baseline.to_json(),
            "mutants": [m.to_json() for m in self.mutants],
            "summary": {
                "total_designed": len(self.mutants),
                "killed": self.killed,
                "survived": self.survived,
                "invalid": self.invalid,
                "mutation_score": self.score,
            },
        }


MUTANTS: tuple[MutantSpec, ...] = (
    MutantSpec(
        mutant_id="MUTANT-001",
        description=(
            "Altitude boundary: IsInRange() accepts "
            "measurements up to 1000 m inclusive; the mutant "
            "changes '<= ALT_MAX_M' to '< ALT_MAX_M', so a "
            "measurement of exactly 1000 m is wrongly "
            "rejected as out of range."
        ),
        target_llr="LLR-005",
        relative_path="firmware-c/altitude_hold.c",
        original=(
            "    return (measured_m >= ALT_MIN_M) "
            "&& (measured_m <= ALT_MAX_M);"
        ),
        replacement=(
            "    return (measured_m >= ALT_MIN_M) "
            "&& (measured_m < ALT_MAX_M);"
        ),
        survivor_note=(
            "No test checks the exactly-1000 m boundary: "
            "test_range_exactly_1000_is_accepted is missing "
            "or does not assert SENSOR_OK at 1000 m. "
            "Target requirement: LLR-005."
        ),
    ),
    MutantSpec(
        mutant_id="MUTANT-002",
        description=(
            "Stale timestamp threshold: IsStale() reports a "
            "sample stale only when its timestamp difference "
            "is strictly greater than 100 ms; the mutant "
            "changes '>' to '>=', so a sample exactly 100 ms "
            "after the previous one is wrongly stale."
        ),
        target_llr="LLR-006",
        relative_path="firmware-c/altitude_hold.c",
        original=(
            "    return (timestamp_ms - last_received_ms) "
            "> ALT_STALE_TIMEOUT_MS;"
        ),
        replacement=(
            "    return (timestamp_ms - last_received_ms) "
            ">= ALT_STALE_TIMEOUT_MS;"
        ),
        survivor_note=(
            "No test checks the exactly-100 ms boundary: a "
            "test feeding a sample exactly 100 ms after the "
            "previous one and expecting SENSOR_OK is missing. "
            "Target requirement: LLR-006."
        ),
    ),
    MutantSpec(
        mutant_id="MUTANT-003",
        description=(
            "Stuck sensor threshold: ValidateSensor() reports "
            "SENSOR_STUCK when the identical-sample run reaches "
            "ALT_STUCK_COUNT (10); the mutant changes '>=' to "
            "'>', so the 10th identical sample no longer "
            "reports stuck."
        ),
        target_llr="LLR-009",
        relative_path="firmware-c/altitude_hold.c",
        original="    if (state->stuck_count >= ALT_STUCK_COUNT) {",
        replacement="    if (state->stuck_count > ALT_STUCK_COUNT) {",
        survivor_note=(
            "No test feeds a tenth identical sample and expects "
            "SENSOR_STUCK: the ninth/tenth boundary scenario is "
            "missing. Target requirement: LLR-009."
        ),
    ),
    MutantSpec(
        mutant_id="MUTANT-004",
        description=(
            "PID output limitation: the final output clamp "
            "passes output_max_norm + 1.0f instead of "
            "output_max_norm as its upper bound, so a "
            "saturated positive output is clamped to 2.0 "
            "instead of the configured maximum of 1.0."
        ),
        target_llr="LLR-017",
        relative_path="firmware-c/altitude_hold.c",
        original=(
            "    output_norm = ClampFloat(output_norm, "
            "config->output_min_norm,\n"
            "                             config->output_max_norm);"
        ),
        replacement=(
            "    output_norm = ClampFloat(output_norm, "
            "config->output_min_norm,\n"
            "                             config->output_max_norm + 1.0f);"
        ),
        survivor_note=(
            "No test checks a saturated positive output against "
            "the configured maximum: "
            "test_output_positive_clamping is missing or does "
            "not assert the clamped value equals "
            "output_max_norm. Target requirement: LLR-017."
        ),
    ),
    MutantSpec(
        mutant_id="MUTANT-005",
        description=(
            "CRC calculation: Protocol_Crc16() starts from "
            "0x0000U instead of PROTOCOL_CRC_INIT (0xFFFF), "
            "so every computed CRC is wrong."
        ),
        target_llr="LLR-018",
        relative_path="firmware-c/protocol.c",
        original="    uint16_t crc = PROTOCOL_CRC_INIT;",
        replacement="    uint16_t crc = 0x0000U;",
        survivor_note=(
            "No test checks the CRC against a known vector: "
            "test_crc_known_vector_123456789 is missing or "
            "does not assert the 0x29B1 result for "
            "\"123456789\". Target requirement: LLR-018."
        ),
    ),
)

# Files copied into every temporary project directory.
# requirements.csv is not needed to build or test, and is
# never copied; nothing in the real project is modified.
PROJECT_FILES_TO_COPY: tuple[str, ...] = (
    "CMakeLists.txt",
    "firmware-c",
    "tests",
)


def find_project_root() -> Path:
    """Project root is the parent of the tools/ directory."""
    return Path(__file__).resolve().parent.parent


def validate_mutant_specs() -> None:
    """The five specifications themselves must be well formed.

    A malformed specification is a tool error (exit 2), not
    an INVALID mutant: it means this script is wrong, not
    that a mutant failed against the firmware.
    """
    seen_ids: set[str] = set()
    for spec in MUTANTS:
        if spec.mutant_id in seen_ids:
            raise MutantError(f"Duplicate mutant id: {spec.mutant_id}")
        seen_ids.add(spec.mutant_id)
        if not spec.original:
            raise MutantError(f"{spec.mutant_id}: original text is empty.")
        if spec.original == spec.replacement:
            raise MutantError(
                f"{spec.mutant_id}: replacement is identical to the original."
            )
        if not spec.relative_path or Path(spec.relative_path).is_absolute():
            raise MutantError(
                f"{spec.mutant_id}: invalid target path: {spec.relative_path!r}"
            )


def check_project_files(root: Path) -> None:
    """Every file a temporary copy needs must exist first."""
    required = [
        root / "CMakeLists.txt",
        root / "firmware-c" / "altitude_hold.c",
        root / "firmware-c" / "protocol.c",
        root / "tests" / "test_runner.c",
        root / "tests" / "test_altitude_hold.c",
        root / "tests" / "test_protocol.c",
        root / "tests" / "unity" / "src" / "unity.c",
        root / "tests" / "unity" / "src" / "unity.h",
    ]
    missing = [str(p) for p in required if not p.is_file()]
    if missing:
        raise MutantError(
            "Required project files are missing:\n"
            + "\n".join(f"  - {p}" for p in missing)
            + "\nUnity v2.7.0 must be vendored at tests/unity/src/ "
            "before mutation testing."
        )


def check_tool(command: str) -> None:
    if shutil.which(command) is None:
        raise MutantError(f"Required tool not found on PATH: {command}")


def run_command(command: list[str], cwd: Path) -> CommandResult:
    """Run one command with captured output.

    A timeout is a tool/environment failure, raised as
    MutantError; it is never silently treated as a
    build or test result.
    """
    try:
        completed = subprocess.run(
            command,
            cwd=cwd,
            capture_output=True,
            text=True,
            timeout=COMMAND_TIMEOUT_SECONDS,
        )
    except subprocess.TimeoutExpired as exc:
        raise MutantError(
            f"Command timed out after {COMMAND_TIMEOUT_SECONDS}s: "
            f"{' '.join(command)}"
        ) from exc
    except OSError as exc:
        raise MutantError(
            f"Could not run {' '.join(command)}: {exc}"
        ) from exc
    return CommandResult(
        command=command,
        returncode=completed.returncode,
        stdout=completed.stdout,
        stderr=completed.stderr,
    )


def compiler_version(compiler_cmd: str) -> str:
    """First line of '<compiler> --version', for the report."""
    result = run_command([compiler_cmd, "--version"], cwd=Path.cwd())
    if not result.succeeded or not result.stdout.strip():
        raise MutantError(
            f"Could not determine the version of {compiler_cmd}."
        )
    return result.stdout.strip().splitlines()[0]


def copy_project(root: Path, temp_dir: Path) -> None:
    """Copy the buildable project into a temporary directory.

    Only the files listed in PROJECT_FILES_TO_COPY are
    copied. The real project is only ever read, never
    written.
    """
    for name in PROJECT_FILES_TO_COPY:
        source = root / name
        destination = temp_dir / name
        if source.is_dir():
            shutil.copytree(source, destination)
        else:
            shutil.copy2(source, destination)


def apply_mutant(temp_dir: Path, spec: MutantSpec) -> None:
    """Apply exactly one replacement to the temporary copy.

    Raises MutantApplicationError when the original text
    does not occur exactly once, so the mutant is INVALID
    rather than silently applied to the wrong place or
    not applied at all.
    """
    target = temp_dir / spec.relative_path
    if not target.is_file():
        raise MutantApplicationError(
            f"Target file is missing in the temporary copy: "
            f"{spec.relative_path}"
        )
    try:
        text = target.read_text(encoding="utf-8")
    except (OSError, UnicodeDecodeError) as exc:
        raise MutantApplicationError(
            f"Could not read {spec.relative_path}: {exc}"
        ) from exc
    occurrences = text.count(spec.original)
    if occurrences == 0:
        raise MutantApplicationError(
            "Original text not found in "
            f"{spec.relative_path}; the firmware has changed "
            "since this mutant was written."
        )
    if occurrences != 1:
        raise MutantApplicationError(
            f"Original text occurs {occurrences} times in "
            f"{spec.relative_path}; expected exactly once."
        )
    target.write_text(
        text.replace(spec.original, spec.replacement, 1),
        encoding="utf-8",
    )


def configure_project(temp_dir: Path, compiler_cmd: str,
                      cmake_cmd: str) -> CommandResult:
    """Configure the temporary project copy with CMake.

    Configuration is a separate step from compilation:
    it depends only on the CMake files and the toolchain,
    never on the mutated source. A failure here is a
    tool/environment error, never a mutant result.
    """
    return run_command(
        [
            cmake_cmd,
            "-S", str(temp_dir),
            "-B", str(temp_dir / "build"),
            f"-DCMAKE_C_COMPILER={compiler_cmd}",
        ],
        cwd=temp_dir,
    )


def build_project(temp_dir: Path, cmake_cmd: str) -> CommandResult:
    """Compile (and link) the configured temporary copy.

    A failure here is a compilation failure: fatal for
    the baseline, INVALID for a mutant.
    """
    return run_command(
        [cmake_cmd, "--build", str(temp_dir / "build")],
        cwd=temp_dir,
    )


def run_ctest(temp_dir: Path, ctest_cmd: str) -> CommandResult:
    return run_command(
        [ctest_cmd, "--test-dir", str(temp_dir / "build"),
         "--output-on-failure"],
        cwd=temp_dir,
    )


def count_unity_tests(temp_dir: Path) -> int:
    """Number of Unity tests, from running the test binary.

    CTest does not print the Unity summary on a passing run,
    so the count is read by running the same binary CTest
    runs. A missing binary or an unparsable summary is a
    tool error: the report must state a real count, never
    a guessed one.
    """
    binary = temp_dir / "build" / "aeroverify_tests"
    if not binary.is_file():
        raise MutantError(
            f"Test binary was not built: {binary} is missing."
        )
    result = run_command([str(binary)], cwd=temp_dir)
    match = UNITY_SUMMARY_RE.search(result.stdout)
    if match is None:
        raise MutantError(
            "Could not parse the Unity test count from the "
            f"test binary output:\n{result.output_tail()}"
        )
    return int(match.group(1))


def run_baseline(root: Path, compiler_cmd: str, cmake_cmd: str,
                 ctest_cmd: str) -> BaselineResult:
    """Build and test an untouched temporary project copy."""
    baseline = BaselineResult()
    with tempfile.TemporaryDirectory(prefix="aerovverify-baseline-") as tmp:
        temp_dir = Path(tmp)
        copy_project(root, temp_dir)
        configure = configure_project(temp_dir, compiler_cmd, cmake_cmd)
        if not configure.succeeded:
            raise MutantError(
                "Baseline CMake configuration failed:\n"
                + configure.output_tail()
            )
        build = build_project(temp_dir, cmake_cmd)
        if not build.succeeded:
            raise MutantError(
                "Baseline build failed:\n" + build.output_tail()
            )
        baseline.build_status = "passed"
        test = run_ctest(temp_dir, ctest_cmd)
        if not test.succeeded:
            baseline.test_status = "failed"
            raise BaselineTestFailure(baseline, test.output_tail())
        baseline.test_status = "passed"
        baseline.test_count = count_unity_tests(temp_dir)
    return baseline


class BaselineTestFailure(Exception):
    """The unmodified baseline tests fail (exit 1)."""

    def __init__(self, baseline: BaselineResult, detail: str) -> None:
        super().__init__("Baseline tests failed.")
        self.baseline = baseline
        self.detail = detail


def run_mutant(root: Path, spec: MutantSpec, compiler_cmd: str,
               cmake_cmd: str, ctest_cmd: str) -> MutantResult:
    """Run one mutant in its own temporary project copy."""
    result = MutantResult(spec=spec)
    with tempfile.TemporaryDirectory(prefix="aerovverify-mutant-") as tmp:
        temp_dir = Path(tmp)
        copy_project(root, temp_dir)
        try:
            apply_mutant(temp_dir, spec)
        except MutantApplicationError as exc:
            result.classification = "invalid"
            result.detail = str(exc)
            return result
        configure = configure_project(temp_dir, compiler_cmd, cmake_cmd)
        if not configure.succeeded:
            # Configuration does not depend on the mutated
            # source, so this is a tool/environment error,
            # not an INVALID mutant. Raising aborts the
            # whole run with exit code 2.
            raise MutantError(
                f"{spec.mutant_id}: CMake configuration failed "
                "in the temporary copy:\n" + configure.output_tail()
            )
        build = build_project(temp_dir, cmake_cmd)
        if not build.succeeded:
            result.compile_result = "failed"
            result.classification = "invalid"
            result.detail = (
                "Mutant does not compile:\n" + build.output_tail()
            )
            return result
        result.compile_result = "passed"
        test = run_ctest(temp_dir, ctest_cmd)
        if test.succeeded:
            result.test_result = "passed"
            result.classification = "survived"
            result.detail = (
                "All Unity tests passed with the mutant applied."
            )
        else:
            result.test_result = "failed"
            result.classification = "killed"
            result.detail = (
                "Unity tests failed with the mutant applied:\n"
                + test.output_tail()
            )
    return result


def print_report(summary: RunSummary) -> None:
    """Print the report in the specified format."""
    print("AEROVERIFY MUTATION TEST REPORT")
    print()
    print("Baseline:")
    print(f"- Build status: {summary.baseline.build_status}")
    print(f"- Unity test status: {summary.baseline.test_status}")
    test_count = summary.baseline.test_count
    print("- Number of tests: "
          f"{test_count if test_count is not None else 'unknown'}")
    print()
    print("Mutation results:")
    print()
    for mutant in summary.mutants:
        print(mutant.spec.mutant_id)
        print(f"  Description: {mutant.spec.description}")
        print(f"  Target LLR: {mutant.spec.target_llr}")
        print(f"  Compile result: {mutant.compile_result}")
        print(f"  Test result: {mutant.test_result}")
        print(f"  Classification: {mutant.classification.upper()}")
        print()
    print("Summary:")
    print(f"- Total designed mutants: {len(summary.mutants)}")
    print(f"- Killed: {summary.killed}")
    print(f"- Survived: {summary.survived}")
    print(f"- Invalid: {summary.invalid}")
    score = summary.score
    if score is not None:
        print(f"- Mutation score: {score:.1f}%")
    else:
        print("- Mutation score: N/A")
    survivors = [m for m in summary.mutants
                 if m.classification == "survived"]
    if survivors:
        print()
        print("Survivors:")
        for mutant in survivors:
            print(f"- {mutant.spec.mutant_id} "
                  f"(target {mutant.spec.target_llr}):")
            print(f"  {mutant.spec.survivor_note}")
    else:
        print("- Survivors: none")


def save_summary(summary: RunSummary, output_path: Path, root: Path,
                 compiler: str, compiler_version_text: str,
                 cmake_cmd: str, ctest_cmd: str) -> None:
    try:
        output_path.parent.mkdir(parents=True, exist_ok=True)
        output_path.write_text(
            json.dumps(
                summary.to_json(root, compiler, compiler_version_text,
                                cmake_cmd, ctest_cmd),
                indent=2,
            ) + "\n",
            encoding="utf-8",
        )
    except OSError as exc:
        raise MutantError(
            f"Could not write the summary JSON to {output_path}: {exc}"
        ) from exc


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description="Run the five AeroVerify hand-written mutants "
                    "against the Unity test suite in isolated "
                    "temporary project copies."
    )
    parser.add_argument(
        "--root",
        type=Path,
        default=None,
        help="Project root (default: parent of the tools/ directory).",
    )
    parser.add_argument(
        "--compiler",
        default="gcc-14",
        help="C compiler command (default: gcc-14).",
    )
    parser.add_argument(
        "--cmake",
        default="cmake",
        help="CMake command (default: cmake).",
    )
    parser.add_argument(
        "--ctest",
        default="ctest",
        help="CTest command (default: ctest).",
    )
    parser.add_argument(
        "--output",
        type=Path,
        default=None,
        help="Summary JSON path (default: "
             "build-mutants/mutation-summary.json under the root).",
    )
    args = parser.parse_args(argv)

    root = args.root.resolve() if args.root else find_project_root()
    output_path = (args.output if args.output
                   else root / "build-mutants" / "mutation-summary.json")
    summary = RunSummary()

    try:
        validate_mutant_specs()
        check_project_files(root)
        check_tool(args.compiler)
        check_tool(args.cmake)
        check_tool(args.ctest)
        compiler_version_text = compiler_version(args.compiler)
    except MutantError as exc:
        print(f"Error: {exc}", file=sys.stderr)
        return 2

    try:
        summary.baseline = run_baseline(
            root, args.compiler, args.cmake, args.ctest
        )
    except BaselineTestFailure as exc:
        summary.baseline = exc.baseline
        print_report(summary)
        print()
        print("Baseline tests failed; mutants were not run.")
        print(exc.detail)
        try:
            save_summary(summary, output_path, root, args.compiler,
                         compiler_version_text, args.cmake, args.ctest)
        except MutantError as exc2:
            print(f"Error: {exc2}", file=sys.stderr)
            return 2
        return 1
    except MutantError as exc:
        print(f"Error: {exc}", file=sys.stderr)
        return 2

    try:
        for spec in MUTANTS:
            summary.mutants.append(
                run_mutant(root, spec, args.compiler,
                           args.cmake, args.ctest)
            )
        print_report(summary)
        save_summary(summary, output_path, root, args.compiler,
                     compiler_version_text, args.cmake, args.ctest)
    except MutantError as exc:
        print(f"Error: {exc}", file=sys.stderr)
        return 2

    print()
    print(f"Summary saved to: {output_path}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
