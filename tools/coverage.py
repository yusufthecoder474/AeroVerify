#!/usr/bin/env python3
"""AeroVerify coverage runner (Tier 1, Step 5).

Measures coverage for the firmware files ONLY:

    firmware-c/altitude_hold.c
    firmware-c/protocol.c

Test sources and Unity framework files are never
instrumented (see CMakeLists.txt) and never enter the
reported totals.

This is DO-178C-INSPIRED, NOT certification evidence.
"GCC masking MC/DC as reported by gcov" is exactly
that: gcov's own condition numbers. It is not a claim
of full DO-178C MC/DC, and this script does not
reinterpret gcov's conditions.

Usage (from the project root, on a machine with GCC 14):
    python3 tools/coverage.py
    python3 tools/coverage.py --min-statement 90 --min-branch 80

The script:
  1. Checks gcc-14 and gcov-14 are version 14 or newer.
  2. Configures a dedicated build-coverage/ directory
     with -DAEROVERIFY_ENABLE_COVERAGE=ON.
  3. Builds aeroverify_tests, deletes stale .gcda files,
     and runs the CTest suite.
  4. Runs gcov-14 --json-format --branch-probabilities
     --conditions on each firmware file and parses the
     compressed JSON output.
  5. Prints the report and saves coverage-summary.json
     inside build-coverage/.

Exit codes:
    0  coverage run completed and every supplied
       threshold was met.
    1  Unity tests failed, or a supplied coverage
       threshold was not met.
    2  environment / configuration / tool error,
       unsupported GCC or gcov version, missing gcov
       data, or invalid gcov JSON. Missing data is
       never silently reported as 100%.

Python standard library only. No third-party packages.
"""

from __future__ import annotations

import argparse
import gzip
import json
import re
import shlex
import subprocess
import sys
from dataclasses import dataclass, field
from pathlib import Path

MIN_MAJOR_VERSION = 14
FIRMWARE_FILES = ("altitude_hold.c", "protocol.c")
DEFAULT_BUILD_DIR = "build-coverage"
SUMMARY_FILENAME = "coverage-summary.json"

VERSION_RE = re.compile(r"(\d+)\.(\d+)\.(\d+)")


class CoverageError(Exception):
    """Environment / configuration / tool error. Exit code 2."""


class TestFailure(Exception):
    """Unity tests failed. Exit code 1."""


@dataclass
class Metric:
    covered: int
    total: int

    @property
    def percentage(self) -> float | None:
        if self.total == 0:
            return None
        return 100.0 * self.covered / self.total


@dataclass
class FileCoverage:
    name: str
    statement: Metric
    branch: Metric
    mcdc: Metric | None  # None means gcov reported no conditions.

    def to_dict(self) -> dict:
        def metric_dict(metric: Metric | None) -> dict | None:
            if metric is None:
                return None
            return {
                "covered": metric.covered,
                "total": metric.total,
                "percentage": metric.percentage,
            }

        return {
            "file": self.name,
            "statement_coverage": metric_dict(self.statement),
            "branch_coverage": metric_dict(self.branch),
            "gcc_masking_mcdc_as_reported_by_gcov": metric_dict(
                self.mcdc
            ),
        }


@dataclass
class Thresholds:
    statement: float | None = None
    branch: float | None = None
    mcdc: float | None = None


@dataclass
class ThresholdOutcome:
    metric: str
    file_name: str
    threshold: float
    actual: float | None
    passed: bool
    note: str = ""


# ---------------------------------------------------------------------------
# Small helpers
# ---------------------------------------------------------------------------

def find_project_root() -> Path:
    """The project root is the parent of tools/, resolved
    relative to this file, never hardcoded."""
    return Path(__file__).resolve().parent.parent


def percentage_arg(value: str) -> float:
    """Argparse type: a percentage from 0 to 100."""
    try:
        number = float(value)
    except ValueError:
        raise argparse.ArgumentTypeError(
            f"not a number: {value!r}"
        ) from None
    if not 0.0 <= number <= 100.0:
        raise argparse.ArgumentTypeError(
            f"percentage must be between 0 and 100, got {value}"
        )
    return number


def run_command(
    cmd: list[str], cwd: Path | None = None
) -> subprocess.CompletedProcess[str]:
    """Run a command, raising CoverageError (exit 2) on failure.

    The exact command that failed and its stderr are
    printed, so a failure is never silent or vague.
    """
    try:
        result = subprocess.run(
            cmd, cwd=cwd, capture_output=True, text=True, check=False
        )
    except FileNotFoundError:
        raise CoverageError(
            f"command not found: {cmd[0]} "
            f"(tried: {shlex.join(cmd)})"
        ) from None
    except OSError as exc:
        raise CoverageError(
            f"could not run {shlex.join(cmd)}: {exc}"
        ) from exc
    if result.returncode != 0:
        print(
            f"ERROR: command failed (exit {result.returncode}): "
            f"{shlex.join(cmd)}",
            file=sys.stderr,
        )
        if result.stdout.strip():
            print(result.stdout, file=sys.stderr)
        if result.stderr.strip():
            print(result.stderr, file=sys.stderr)
        raise CoverageError(
            f"command failed: {shlex.join(cmd)}"
        )
    return result


def parse_major_version(output: str, tool: str) -> tuple[int, str]:
    """Parse "14.2.0" from the first line of --version output.

    Returns (major, full_version). Raises CoverageError
    when no version number can be found.
    """
    first_line = output.splitlines()[0] if output.splitlines() else ""
    match = VERSION_RE.search(first_line)
    if match is None:
        raise CoverageError(
            f"could not parse a version number from "
            f"{tool} --version output: {first_line!r}"
        )
    return int(match.group(1)), match.group(0)


def check_tool_version(cmd: str, tool: str) -> str:
    """Run <cmd> --version, require major version >= 14.

    Returns the full version string (for example "14.2.0").
    Anything older, or unparseable, is a CoverageError.
    """
    result = run_command([cmd, "--version"])
    major, full = parse_major_version(result.stdout, tool)
    if major < MIN_MAJOR_VERSION:
        raise CoverageError(
            f"{tool} version {full} is too old: "
            f"GCC/gcov 14 or newer is required "
            f"(found major version {major})."
        )
    return full


# ---------------------------------------------------------------------------
# gcov JSON processing (Task C)
# ---------------------------------------------------------------------------

def _require_non_negative_int(
    value: object, context: str, source_name: str
) -> int:
    """Validate one gcov count field, strictly.

    The value must be a real integer (a JSON true/false
    is not an integer here), present, and >= 0. Anything
    else is malformed gcov data: a CoverageError, never
    a silently skipped entry and never a guessed value.
    """
    if isinstance(value, bool) or not isinstance(value, int):
        raise CoverageError(
            f"invalid gcov data for {source_name}: {context} "
            f"must be a non-negative integer, got {value!r}."
        )
    if value < 0:
        raise CoverageError(
            f"invalid gcov data for {source_name}: {context} "
            f"must not be negative, got {value}."
        )
    return value


def compute_file_coverage(
    gcov_data: dict, source_name: str
) -> FileCoverage:
    """Compute statement, branch and MC/DC from gcov JSON.

    Only the file entry whose name matches the firmware
    source is used. Any other file entries gcov may
    report (headers, for example) are ignored, so test
    and Unity files can never enter the totals.

    Statement coverage (gcov executable-line measure):
    gcov reports one entry per executable source line
    (blank lines and comments are not entries). A source
    line is counted once, even if gcov reports it in
    more than one block: it is covered when any of its
    entries has count > 0, uncovered when every entry
    has count 0. This is a line-based proxy for
    statement coverage: it does not count separate C
    statements when several share one source line.

    Branch coverage: every branch entry gcov reports
    for the file is one conditional branch outcome.
    A branch outcome is covered when its count > 0.
    The outcomes included are exactly the branch
    entries in gcov's JSON for this file, no more
    and no fewer.

    GCC masking MC/DC as reported by gcov: every
    condition entry gcov reports is aggregated using
    gcov's own "covered" and "count" fields. The
    conditions are not reinterpreted, and branch
    coverage is never substituted for MC/DC. When a
    file has no condition entries, MC/DC is None and
    is reported as N/A, never as an invented number.

    Validation is strict: a malformed entry (a line,
    branch or condition that is not an object, a
    missing or non-integer count, a negative count,
    or covered > count for a condition) is a
    CoverageError, never a silently skipped entry.
    """
    files = gcov_data.get("files")
    if not isinstance(files, list) or not files:
        raise CoverageError(
            f"gcov JSON for {source_name} contains no file entries."
        )
    entry: dict | None = None
    for candidate in files:
        if not isinstance(candidate, dict):
            raise CoverageError(
                f"invalid gcov data for {source_name}: "
                f"a file entry is not a JSON object."
            )
        candidate_file = candidate.get("file")
        if not isinstance(candidate_file, str):
            raise CoverageError(
                f"invalid gcov data for {source_name}: "
                f"a file entry has no 'file' string."
            )
        if Path(candidate_file).name == source_name:
            entry = candidate
            break
    if entry is None:
        raise CoverageError(
            f"gcov JSON contains no entry for {source_name}; "
            f"files reported: "
            f"{[str(f.get('file', '')) for f in files if isinstance(f, dict)]}"
        )

    if "lines" not in entry:
        raise CoverageError(
            f"invalid gcov data for {source_name}: "
            f"the file entry has no 'lines'."
        )
    lines = entry["lines"]
    if not isinstance(lines, list):
        raise CoverageError(
            f"gcov JSON for {source_name} has malformed line entries."
        )

    # Statement: unique source lines, covered if any
    # entry for that line was executed.
    counts_by_line: dict[int, int] = {}
    branch_covered = 0
    branch_total = 0
    mcdc_covered = 0
    mcdc_total = 0
    for line in lines:
        if not isinstance(line, dict):
            raise CoverageError(
                f"invalid gcov data for {source_name}: "
                f"a line entry is not a JSON object."
            )
        context = (
            f"line {line.get('line_number', '?')} "
            f"in {source_name}"
        )
        line_no = _require_non_negative_int(
            line.get("line_number"), f"{context} 'line_number'",
            source_name,
        )
        count = _require_non_negative_int(
            line.get("count"), f"{context} 'count'", source_name
        )
        counts_by_line[line_no] = max(
            counts_by_line.get(line_no, 0), count
        )
        branches = line.get("branches", [])
        if not isinstance(branches, list):
            raise CoverageError(
                f"invalid gcov data for {source_name}: "
                f"'branches' for {context} is not a list."
            )
        for branch in branches:
            if not isinstance(branch, dict):
                raise CoverageError(
                    f"invalid gcov data for {source_name}: "
                    f"a branch entry for {context} "
                    f"is not a JSON object."
                )
            branch_count = _require_non_negative_int(
                branch.get("count"),
                f"branch 'count' for {context}", source_name,
            )
            branch_total += 1
            if branch_count > 0:
                branch_covered += 1
        conditions = line.get("conditions", [])
        if not isinstance(conditions, list):
            raise CoverageError(
                f"invalid gcov data for {source_name}: "
                f"'conditions' for {context} is not a list."
            )
        for condition in conditions:
            if not isinstance(condition, dict):
                raise CoverageError(
                    f"invalid gcov data for {source_name}: "
                    f"a condition entry for {context} "
                    f"is not a JSON object."
                )
            cond_count = _require_non_negative_int(
                condition.get("count"),
                f"condition 'count' for {context}", source_name,
            )
            cond_covered = _require_non_negative_int(
                condition.get("covered"),
                f"condition 'covered' for {context}", source_name,
            )
            if cond_covered > cond_count:
                raise CoverageError(
                    f"invalid gcov data for {source_name}: "
                    f"condition 'covered' ({cond_covered}) is "
                    f"greater than 'count' ({cond_count}) "
                    f"for {context}."
                )
            mcdc_total += cond_count
            mcdc_covered += cond_covered

    statement = Metric(
        covered=sum(1 for c in counts_by_line.values() if c > 0),
        total=len(counts_by_line),
    )
    branch = Metric(covered=branch_covered, total=branch_total)
    mcdc = (
        Metric(covered=mcdc_covered, total=mcdc_total)
        if mcdc_total > 0
        else None
    )
    return FileCoverage(
        name=source_name,
        statement=statement,
        branch=branch,
        mcdc=mcdc,
    )


def read_gcov_json(path: Path, source_name: str) -> dict:
    """Read and parse a gcov .gcov.json.gz file.

    Uses gzip and json from the standard library.
    A missing file, a bad gzip stream, or invalid JSON
    is a CoverageError (exit 2), never a silent 100%.
    """
    if not path.is_file():
        raise CoverageError(
            f"missing gcov data for {source_name}: "
            f"expected {path} but it does not exist. "
            f"The tests may not have run, or gcov did not "
            f"produce output for this file."
        )
    try:
        with gzip.open(path, "rt", encoding="utf-8") as handle:
            data = json.load(handle)
    except (
        EOFError,
        OSError,
        gzip.BadGzipFile,
        json.JSONDecodeError,
        UnicodeDecodeError,
    ) as exc:
        raise CoverageError(
            f"invalid gcov JSON for {source_name} in {path}: {exc}"
        ) from exc
    if not isinstance(data, dict):
        raise CoverageError(
            f"invalid gcov JSON for {source_name} in {path}: "
            f"expected a JSON object."
        )
    return data


def run_gcov_for_file(
    gcov_cmd: str,
    build_dir: Path,
    root: Path,
    source_name: str,
) -> FileCoverage:
    """Run gcov on one firmware file and compute its coverage.

    gcov runs with its working directory set to the
    object directory that holds the .gcno/.gcda files
    for that source
    (build-coverage/CMakeFiles/aeroverify_tests.dir/
    firmware-c). The gcov notes file (.gcno) is passed
    explicitly with gcov's -o option, as an absolute
    path: <obj_dir>/<source_name>.gcno (for example
    altitude_hold.c.gcno). Passing the .o object file
    directly to -o does not work in GCC 14.2.0; the
    .gcno notes file is the correct argument. The JSON
    output is written there by gcov, and GCC 14 names
    it without the .c extension: <stem>.gcov.json.gz
    (for example altitude_hold.gcov.json.gz,
    protocol.gcov.json.gz).
    """
    obj_dir = (
        build_dir
        / "CMakeFiles"
        / "aeroverify_tests.dir"
        / "firmware-c"
    )
    if not obj_dir.is_dir():
        raise CoverageError(
            f"missing gcov data for {source_name}: "
            f"object directory {obj_dir} does not exist. "
            f"Did the coverage build succeed?"
        )
    object_file = obj_dir / f"{source_name}.o"
    notes_file = obj_dir / f"{source_name}.gcno"
    data_file = obj_dir / f"{source_name}.gcda"
    for required, label in (
        (object_file, "object file"),
        (notes_file, "gcov notes file (.gcno)"),
        (data_file, "gcov data file (.gcda)"),
    ):
        if not required.is_file():
            raise CoverageError(
                f"missing gcov data for {source_name}: "
                f"{label} {required} does not exist. "
                f"Did the coverage build and test run succeed?"
            )
    source_path = root / "firmware-c" / source_name
    if not source_path.is_file():
        raise CoverageError(
            f"firmware source not found: {source_path}"
        )
    # GCC 14 JSON filename: the stem, not the full
    # source name -- altitude_hold.gcov.json.gz, not
    # altitude_hold.c.gcov.json.gz. Delete that exact
    # stale file first, so a missing fresh output
    # cannot be mistaken for a previous run's result.
    json_path = obj_dir / (
        Path(source_name).stem + ".gcov.json.gz"
    )
    if json_path.exists():
        json_path.unlink()
    cmd = [
        gcov_cmd,
        "--json-format",
        "--branch-probabilities",
        "--conditions",
        "-o",
        str(notes_file),
        str(source_path),
    ]
    run_command(cmd, cwd=obj_dir)
    if not json_path.is_file():
        raise CoverageError(
            f"missing gcov data for {source_name}: "
            f"gcov did not produce {json_path}."
        )
    gcov_data = read_gcov_json(json_path, source_name)
    return compute_file_coverage(gcov_data, source_name)


# ---------------------------------------------------------------------------
# Build / test steps
# ---------------------------------------------------------------------------

def check_compiler_cache(build_dir: Path, compiler_cmd: str) -> None:
    """Fail clearly if build-coverage was configured with
    a different compiler. CMake only honours
    -DCMAKE_C_COMPILER on the first configure, so a
    stale cache would silently use the wrong compiler.
    The fix is to delete build-coverage/ and re-run.
    """
    cache = build_dir / "CMakeCache.txt"
    if not cache.is_file():
        return
    try:
        text = cache.read_text(encoding="utf-8", errors="replace")
    except OSError:
        return
    for line in text.splitlines():
        if line.startswith("CMAKE_C_COMPILER:"):
            cached = line.split("=", 1)[-1].strip()
            if Path(cached).name != Path(compiler_cmd).name:
                raise CoverageError(
                    f"build directory {build_dir} was configured "
                    f"with a different C compiler ({cached}), "
                    f"not {compiler_cmd}. Delete {build_dir} "
                    f"and run tools/coverage.py again."
                )
            return


def remove_stale_gcda(build_dir: Path) -> int:
    """Delete stale .gcda files before a fresh run, so
    coverage counts only this run's executions."""
    removed = 0
    for gcda in build_dir.rglob("*.gcda"):
        try:
            gcda.unlink()
            removed += 1
        except OSError as exc:
            raise CoverageError(
                f"could not delete stale coverage data {gcda}: {exc}"
            ) from exc
    return removed


def run_ctest(ctest_cmd: str, build_dir: Path) -> None:
    """Run the existing CTest suite. A test failure is
    exit code 1, not a tool error, and coverage is not
    reported from a failed run."""
    cmd = [ctest_cmd, "--test-dir", str(build_dir),
           "--output-on-failure"]
    try:
        result = subprocess.run(
            cmd, capture_output=True, text=True, check=False
        )
    except FileNotFoundError:
        raise CoverageError(
            f"command not found: {ctest_cmd}"
        ) from None
    except OSError as exc:
        raise CoverageError(
            f"could not run {shlex.join(cmd)}: {exc}"
        ) from exc
    print(result.stdout, end="")
    if result.stderr.strip():
        print(result.stderr, file=sys.stderr)
    if result.returncode != 0:
        print(
            f"ERROR: command failed (exit {result.returncode}): "
            f"{shlex.join(cmd)}",
            file=sys.stderr,
        )
        raise TestFailure(
            "Unity tests failed; coverage is not reported "
            "from a failed test run."
        )


# ---------------------------------------------------------------------------
# Thresholds and report
# ---------------------------------------------------------------------------

def check_thresholds(
    coverages: list[FileCoverage], thresholds: Thresholds
) -> list[ThresholdOutcome]:
    """Compare each file against every supplied threshold.

    A threshold that was not supplied is not checked.
    An MC/DC threshold on a file with no condition
    entries (N/A) cannot be evaluated, so it is a
    failure with that reason stated, not an invented
    percentage and not a silent pass.
    """
    outcomes: list[ThresholdOutcome] = []
    checks = [
        ("statement", thresholds.statement,
         lambda c: c.statement),
        ("branch", thresholds.branch,
         lambda c: c.branch),
        ("mcdc", thresholds.mcdc,
         lambda c: c.mcdc),
    ]
    for file_cov in coverages:
        for name, threshold, getter in checks:
            if threshold is None:
                continue
            metric = getter(file_cov)
            if metric is None:
                outcomes.append(
                    ThresholdOutcome(
                        metric=name,
                        file_name=file_cov.name,
                        threshold=threshold,
                        actual=None,
                        passed=False,
                        note="no condition entries reported by gcov",
                    )
                )
                continue
            actual = metric.percentage
            if actual is None:
                # Total is 0 (for example, no branch entries
                # at all): there is no percentage to compare,
                # so the threshold cannot be met. Report
                # N/A and fail, never invent a percentage.
                outcomes.append(
                    ThresholdOutcome(
                        metric=name,
                        file_name=file_cov.name,
                        threshold=threshold,
                        actual=None,
                        passed=False,
                        note=f"no {name} entries reported by gcov",
                    )
                )
                continue
            outcomes.append(
                ThresholdOutcome(
                    metric=name,
                    file_name=file_cov.name,
                    threshold=threshold,
                    actual=actual,
                    passed=actual >= threshold,
                )
            )
    return outcomes


def print_report(
    compiler_version: str,
    gcov_version: str,
    coverages: list[FileCoverage],
    outcomes: list[ThresholdOutcome],
    thresholds: Thresholds,
) -> None:
    print("AEROVERIFY COVERAGE REPORT")
    print("==========================")
    print()
    print(f"Compiler: GCC {compiler_version}")
    print(f"Gcov: {gcov_version}")
    print()
    print("Unity tests:")
    print("Result: PASS")
    print()
    for file_cov in coverages:
        print(f"FILE: {file_cov.name}")
        print()
        print("Statement coverage (gcov executable-line measure):")
        print(
            f"Covered: {file_cov.statement.covered} / "
            f"{file_cov.statement.total}"
        )
        pct = file_cov.statement.percentage
        print(f"Percentage: {pct:.2f}%" if pct is not None else "Percentage: N/A")
        print()
        print("Branch coverage:")
        print(
            f"Covered: {file_cov.branch.covered} / "
            f"{file_cov.branch.total}"
        )
        pct = file_cov.branch.percentage
        print(f"Percentage: {pct:.2f}%" if pct is not None else "Percentage: N/A")
        print()
        print("GCC masking MC/DC as reported by gcov:")
        if file_cov.mcdc is None:
            print("Covered: N/A")
            print("Percentage: N/A")
        else:
            print(
                f"Covered: {file_cov.mcdc.covered} / "
                f"{file_cov.mcdc.total}"
            )
            pct = file_cov.mcdc.percentage
            print(f"Percentage: {pct:.2f}%" if pct is not None else "Percentage: N/A")
        print()
    print("Threshold results:")
    if (
        thresholds.statement is None
        and thresholds.branch is None
        and thresholds.mcdc is None
    ):
        print("No thresholds supplied; metrics reported only.")
    elif not outcomes:
        print("No thresholds supplied; metrics reported only.")
    else:
        for outcome in outcomes:
            actual = (
                f"{outcome.actual:.2f}%"
                if outcome.actual is not None
                else "N/A"
            )
            status = "PASS" if outcome.passed else "FAIL"
            line = (
                f"{outcome.file_name} {outcome.metric}: "
                f"{actual} vs minimum {outcome.threshold:.2f}% "
                f"-> {status}"
            )
            if outcome.note:
                line += f" ({outcome.note})"
            print(line)
    print()
    all_passed = all(o.passed for o in outcomes)
    print("FINAL RESULT:")
    print("PASS" if all_passed else "FAIL")


def save_summary(
    build_dir: Path,
    compiler_version: str,
    gcov_version: str,
    coverages: list[FileCoverage],
    thresholds: Thresholds,
    outcomes: list[ThresholdOutcome],
    passed: bool,
) -> Path:
    """Save a machine-readable JSON summary inside
    build-coverage/. This does not modify README results."""
    summary = {
        "compiler": f"GCC {compiler_version}",
        "gcov": gcov_version,
        "unity_tests": {"result": "PASS"},
        "files": [c.to_dict() for c in coverages],
        "thresholds": {
            "statement": thresholds.statement,
            "branch": thresholds.branch,
            "mcdc": thresholds.mcdc,
        },
        "threshold_results": [
            {
                "file": o.file_name,
                "metric": o.metric,
                "threshold": o.threshold,
                "actual_percentage": o.actual,
                "passed": o.passed,
                "note": o.note,
            }
            for o in outcomes
        ],
        "final_result": "PASS" if passed else "FAIL",
    }
    path = build_dir / SUMMARY_FILENAME
    try:
        path.write_text(
            json.dumps(summary, indent=2) + "\n", encoding="utf-8"
        )
    except OSError as exc:
        raise CoverageError(
            f"could not write coverage summary {path}: {exc}"
        ) from exc
    return path


# ---------------------------------------------------------------------------
# Entry point
# ---------------------------------------------------------------------------

def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description="Run AeroVerify Unity tests with GCC 14 "
                    "coverage and report firmware coverage."
    )
    parser.add_argument(
        "--root", type=Path, default=None,
        help="project root (default: parent of tools/)",
    )
    parser.add_argument(
        "--compiler", default="gcc-14",
        help="C compiler command (default: gcc-14)",
    )
    parser.add_argument(
        "--gcov", default="gcov-14",
        help="gcov command (default: gcov-14)",
    )
    parser.add_argument(
        "--cmake", default="cmake",
        help="cmake command (default: cmake)",
    )
    parser.add_argument(
        "--ctest", default="ctest",
        help="ctest command (default: ctest)",
    )
    parser.add_argument(
        "--build-dir", default=DEFAULT_BUILD_DIR,
        help=f"build directory (default: {DEFAULT_BUILD_DIR})",
    )
    parser.add_argument(
        "--min-statement", type=percentage_arg, default=None,
        help="minimum statement coverage percentage (0-100)",
    )
    parser.add_argument(
        "--min-branch", type=percentage_arg, default=None,
        help="minimum branch coverage percentage (0-100)",
    )
    parser.add_argument(
        "--min-mcdc", type=percentage_arg, default=None,
        help="minimum GCC masking MC/DC percentage (0-100)",
    )
    args = parser.parse_args(argv)
    root = args.root.resolve() if args.root else find_project_root()
    build_dir = (
        args.build_dir
        if Path(args.build_dir).is_absolute()
        else root / args.build_dir
    )
    thresholds = Thresholds(
        statement=args.min_statement,
        branch=args.min_branch,
        mcdc=args.min_mcdc,
    )

    try:
        # 1. Tool versions, before any build work.
        compiler_version = check_tool_version(args.compiler, "GCC")
        gcov_version = check_tool_version(args.gcov, "gcov")

        # 2. Configure the dedicated coverage build.
        check_compiler_cache(build_dir, args.compiler)
        run_command([
            args.cmake, "-S", str(root), "-B", str(build_dir),
            f"-DCMAKE_C_COMPILER={args.compiler}",
            "-DAEROVERIFY_ENABLE_COVERAGE=ON",
        ])

        # 3. Build the existing test executable.
        run_command([args.cmake, "--build", str(build_dir)])

        # 4. Fresh run: delete stale .gcda files first.
        remove_stale_gcda(build_dir)

        # 5. Run the existing CTest suite.
        try:
            run_ctest(args.ctest, build_dir)
        except TestFailure as exc:
            print(f"ERROR: {exc}", file=sys.stderr)
            return 1

        # 6. gcov on each firmware file, and only those files.
        coverages = [
            run_gcov_for_file(args.gcov, build_dir, root, name)
            for name in FIRMWARE_FILES
        ]
    except CoverageError as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 2

    outcomes = check_thresholds(coverages, thresholds)
    passed = all(o.passed for o in outcomes)
    print_report(
        compiler_version, gcov_version, coverages, outcomes, thresholds
    )
    try:
        summary_path = save_summary(
            build_dir, compiler_version, gcov_version,
            coverages, thresholds, outcomes, passed,
        )
    except CoverageError as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 2
    print()
    print(f"JSON summary saved to: {summary_path}")
    return 0 if passed else 1


if __name__ == "__main__":
    raise SystemExit(main())
