#!/usr/bin/env python3
"""AeroVerify traceability checker (Tier 1, Step 4).

Bidirectional traceability between requirements.csv and the
Unity test sources, for a DO-178C-INSPIRED project. This is
NOT certification evidence.

What it proves, when it exits 0:
  1. Every HLR traces downward to at least one LLR.
  2. Every LLR traces upward to a valid HLR.
  3. Every Test-method requirement has at least one test.
  4. Every test traces back to a valid LLR and its parent HLR.

What it does NOT prove:
  - That any test passes. Run the Unity suite for that.
  - Anything about Inspection or Analysis requirements
    beyond listing them. They are listed separately and
    are NOT gaps merely because they have no Unity test.

Usage:
    python3 tools/trace.py [--root PATH]

The project root defaults to the parent of the directory
containing this file (tools/ -> project root), so the
command above works from anywhere. --root is only for
checking a copy of the project somewhere else.

Exit codes:
    0  no traceability gaps
    1  one or more traceability gaps (see section 6)
    2  error: missing file, malformed CSV, duplicate
       requirement ID, duplicate test name, or invalid
       verification method. These are reported clearly
       and are never silently ignored.

Python standard library only. No third-party dependencies.
"""

from __future__ import annotations

import argparse
import csv
import re
import sys
from collections import Counter
from dataclasses import dataclass, field
from pathlib import Path

EXPECTED_HEADERS = ["ID", "text", "parent", "verification_method"]
VALID_METHODS = {"Test", "Inspection", "Analysis"}

ID_RE = re.compile(r"^(HLR|LLR)-\d{3}$")
# A test function definition: void test_name(void) at line start.
TEST_DEF_RE = re.compile(r"^\s*void\s+(test_\w+)\s*\(\s*void\s*\)")
# A REQ tag on its own line, immediately above a test function.
REQ_TAG_RE = re.compile(r"^\s*/\*\s*REQ:\s*([A-Za-z]+-\d+)\s*\*/\s*$")


class TraceError(Exception):
    """Fatal input error: the check cannot run. Exit code 2."""


@dataclass
class Requirement:
    req_id: str
    text: str
    parent: str
    method: str
    line_no: int

    @property
    def is_hlr(self) -> bool:
        """Requirement type comes from the ID prefix, never
        from whether the parent field is empty: HLR- is an
        HLR, LLR- is an LLR. An LLR with an empty parent is
        still an LLR; it is a gap, not an HLR."""
        return self.req_id.startswith("HLR-")


@dataclass
class TestCase:
    name: str
    file: Path
    line_no: int
    req_id: str | None  # None means no valid REQ tag was found.


@dataclass
class Gap:
    category: str
    subject: str
    detail: str


@dataclass
class TraceResult:
    requirements: list[Requirement] = field(default_factory=list)
    tests: list[TestCase] = field(default_factory=list)
    gaps: list[Gap] = field(default_factory=list)

    @property
    def has_gaps(self) -> bool:
        return len(self.gaps) > 0


# ---------------------------------------------------------------------------
# Task A: requirements parsing
# ---------------------------------------------------------------------------

def parse_requirements(csv_path: Path) -> list[Requirement]:
    """Read requirements.csv with the csv module and validate it.

    No requirement ID is hardcoded. Every row is checked:
    exactly four fields, an ID of the form HLR-nnn / LLR-nnn,
    non-empty text, a verification method of Test, Inspection
    or Analysis, no duplicate ID, and a parent that is empty
    for an HLR. An LLR may have an empty parent during
    parsing: that is NOT a parse error. An LLR with an
    empty parent, or a parent that names a requirement
    that does not exist, is a traceability gap (category 2)
    and is flagged later. Any parse problem raises
    TraceError (exit code 2). Malformed CSV (csv.Error)
    and undecodable bytes (UnicodeDecodeError) are
    converted to TraceError here, so they are reported
    as a clear error, never as an uncontrolled
    traceback. The file is read as UTF-8 with a BOM
    stripped if present (utf-8-sig).
    """
    if not csv_path.is_file():
        raise TraceError(f"requirements file not found: {csv_path}")

    try:
        handle = csv_path.open("r", encoding="utf-8-sig", newline="")
    except OSError as exc:
        raise TraceError(f"cannot open {csv_path}: {exc}") from exc

    requirements: list[Requirement] = []
    seen: set[str] = set()
    with handle:
        # strict=True: an unterminated quoted field is a
        # csv.Error instead of silently swallowing the
        # rest of the file into one field.
        reader = csv.reader(handle, strict=True)
        try:
            header = next(reader)
            rows = list(reader)
        except StopIteration:
            raise TraceError(f"{csv_path} is empty") from None
        except csv.Error as exc:
            raise TraceError(
                f"{csv_path}: malformed CSV: {exc}"
            ) from exc
        except UnicodeDecodeError as exc:
            raise TraceError(
                f"{csv_path}: not valid UTF-8: {exc}"
            ) from exc
        if header != EXPECTED_HEADERS:
            raise TraceError(
                f"{csv_path}: expected header {EXPECTED_HEADERS}, "
                f"got {header}"
            )
        for line_no, row in enumerate(rows, start=2):
            if not row or all(cell.strip() == "" for cell in row):
                continue  # blank line: skip, do not count as a row
            if len(row) != len(EXPECTED_HEADERS):
                raise TraceError(
                    f"{csv_path}:{line_no}: expected "
                    f"{len(EXPECTED_HEADERS)} fields, got {len(row)}: {row}"
                )
            req_id, text, parent, method = (cell.strip() for cell in row)
            if not ID_RE.match(req_id):
                raise TraceError(
                    f"{csv_path}:{line_no}: invalid requirement ID "
                    f"'{req_id}' (expected HLR-nnn or LLR-nnn)"
                )
            if req_id in seen:
                raise TraceError(
                    f"{csv_path}:{line_no}: duplicate requirement ID "
                    f"'{req_id}'"
                )
            seen.add(req_id)
            if text == "":
                raise TraceError(
                    f"{csv_path}:{line_no}: empty requirement text "
                    f"for '{req_id}'"
                )
            if method not in VALID_METHODS:
                raise TraceError(
                    f"{csv_path}:{line_no}: invalid verification method "
                    f"'{method}' for '{req_id}' "
                    f"(expected one of {sorted(VALID_METHODS)})"
                )
            kind, _dash, _num = req_id.partition("-")
            if kind == "HLR" and parent != "":
                raise TraceError(
                    f"{csv_path}:{line_no}: HLR '{req_id}' must have "
                    f"an empty parent, got '{parent}'"
                )
            # An LLR with an empty parent is allowed through
            # parsing on purpose: build_trace() reports it as
            # "LLR with no valid parent" (gap, exit code 1),
            # not as a fatal parse error (exit code 2).
            requirements.append(
                Requirement(req_id, text, parent, method, line_no)
            )

    if not requirements:
        raise TraceError(f"{csv_path}: no requirements found")
    return requirements


# ---------------------------------------------------------------------------
# Task B: test discovery
# ---------------------------------------------------------------------------

def discover_tests(tests_dir: Path) -> list[TestCase]:
    """Scan tests/test_*.c for Unity test functions and REQ tags.

    Only the top level of tests/ is scanned, with the glob
    test_*.c, so tests/unity/ and build output are never
    scanned. A test function is a definition whose name
    starts with test_. Functions ending in _run_tests are
    the per-file runners, not test cases, and are skipped.
    Helper functions do not start with test_, so they are
    skipped too.

    A REQ tag counts only when it is the comment on the
    line immediately above the function definition, in the
    exact form /* REQ: LLR-007 */. A test with no such
    line, or with a tag that does not match that form,
    is discovered with req_id None and becomes an orphan
    test (gap category 4). Duplicate test names raise
    TraceError (exit code 2).
    """
    if not tests_dir.is_dir():
        raise TraceError(f"tests directory not found: {tests_dir}")

    test_files = sorted(tests_dir.glob("test_*.c"))
    if not test_files:
        raise TraceError(f"no test files matching test_*.c in {tests_dir}")

    tests: list[TestCase] = []
    seen: dict[str, Path] = {}
    for test_file in test_files:
        if "unity" in test_file.parts:
            continue
        try:
            lines = test_file.read_text(encoding="utf-8").splitlines()
        except (OSError, UnicodeDecodeError) as exc:
            raise TraceError(f"cannot read {test_file}: {exc}") from exc
        for index, line in enumerate(lines):
            match = TEST_DEF_RE.match(line)
            if match is None:
                continue
            name = match.group(1)
            if name.endswith("_run_tests"):
                continue
            if name in seen:
                raise TraceError(
                    f"duplicate test function '{name}' in "
                    f"{seen[name]} and {test_file}"
                )
            seen[name] = test_file
            req_id: str | None = None
            if index > 0:
                tag_match = REQ_TAG_RE.match(lines[index - 1])
                if tag_match is not None:
                    req_id = tag_match.group(1)
            tests.append(
                TestCase(name, test_file, index + 1, req_id)
            )
    return tests


# ---------------------------------------------------------------------------
# Tasks C, D, E: build the trace and find the gaps
# ---------------------------------------------------------------------------

def build_trace(
    requirements: list[Requirement], tests: list[TestCase]
) -> TraceResult:
    """Build downward and upward traces and collect every gap.

    Gap categories, in the order they are reported:
      1. HLR with no LLR.
      2. LLR with no valid parent.
      3. Test-method requirement with no test.
      4. Orphan test function (no valid REQ tag, or a tag
         that names an HLR, or a requirement which is not
         a Test-method LLR). A test must tag a valid LLR
         with verification_method == "Test"; a test
         tagged to an HLR is an orphan even if that HLR's
         method is Test.
      5. Test tagged with an unknown requirement ID.

    Inspection and Analysis requirements are never added
    as gaps for having no test; they are listed separately
    in the report instead.
    """
    result = TraceResult(requirements=requirements, tests=tests)
    by_id: dict[str, Requirement] = {r.req_id: r for r in requirements}
    hlrs = [r for r in requirements if r.is_hlr]
    llrs = [r for r in requirements if not r.is_hlr]

    # Tests are associated with Test-method LLRs only.
    # A test tagged to an HLR, to an unknown ID, or to
    # an Inspection/Analysis LLR counts for no LLR, so
    # it never appears as a valid linked test in the
    # downward matrix and can never satisfy gap
    # category 3. Such a test is still reported in its
    # own gap category (orphan / unknown ID).
    tests_by_llr: dict[str, list[TestCase]] = {}
    for test in tests:
        if test.req_id is None:
            continue
        req = by_id.get(test.req_id)
        if (
            req is not None
            and not req.is_hlr
            and req.method == "Test"
        ):
            tests_by_llr.setdefault(test.req_id, []).append(test)

    # 1. HLR with no LLR.
    children: dict[str, list[Requirement]] = {r.req_id: [] for r in hlrs}
    for llr in llrs:
        if llr.parent in children:
            children[llr.parent].append(llr)
    for hlr in hlrs:
        if not children[hlr.req_id]:
            result.gaps.append(
                Gap(
                    "HLR with no LLR",
                    hlr.req_id,
                    f"{hlr.req_id} has no child LLR.",
                )
            )

    # 2. LLR with no valid parent: an empty parent, a parent
    # that does not exist, or a parent that is not an HLR.
    # All three are the same gap category, exit code 1.
    for llr in llrs:
        if llr.parent == "":
            result.gaps.append(
                Gap(
                    "LLR with no valid parent",
                    llr.req_id,
                    f"{llr.req_id} has no parent HLR.",
                )
            )
            continue
        parent = by_id.get(llr.parent)
        if parent is None:
            result.gaps.append(
                Gap(
                    "LLR with no valid parent",
                    llr.req_id,
                    f"{llr.req_id} has no parent HLR. "
                    f"(references unknown parent '{llr.parent}')",
                )
            )
        elif not parent.is_hlr:
            result.gaps.append(
                Gap(
                    "LLR with no valid parent",
                    llr.req_id,
                    f"{llr.req_id} has no parent HLR. "
                    f"(references '{llr.parent}', which is not "
                    "an HLR)",
                )
            )

    # 3. Test-method requirement with no test.
    for req in requirements:
        if req.method == "Test" and not tests_by_llr.get(req.req_id):
            result.gaps.append(
                Gap(
                    "Test-method requirement with no test",
                    req.req_id,
                    f"{req.req_id} ({req.method}) has no test.",
                )
            )

    # 4 and 5. Orphan tests and tests with unknown IDs.
    for test in tests:
        if test.req_id is None:
            result.gaps.append(
                Gap(
                    "Orphan test function",
                    test.name,
                    f"{test.name} ({test.file.name}:{test.line_no}) "
                    "has no REQ comment immediately above it.",
                )
            )
        elif test.req_id not in by_id:
            result.gaps.append(
                Gap(
                    "Test tagged with an unknown requirement ID",
                    test.name,
                    f"{test.name} ({test.file.name}:{test.line_no}) "
                    f"is tagged with unknown ID '{test.req_id}'.",
                )
            )
        elif by_id[test.req_id].is_hlr:
            result.gaps.append(
                Gap(
                    "Orphan test function",
                    test.name,
                    f"{test.name} ({test.file.name}:{test.line_no}) "
                    f"is tagged with '{test.req_id}', which is "
                    "an HLR, not a Test-method LLR.",
                )
            )
        elif by_id[test.req_id].method != "Test":
            result.gaps.append(
                Gap(
                    "Orphan test function",
                    test.name,
                    f"{test.name} ({test.file.name}:{test.line_no}) "
                    f"is tagged with '{test.req_id}', which is "
                    f"{by_id[test.req_id].method}, not a "
                    "Test-method LLR.",
                )
            )

    return result


# ---------------------------------------------------------------------------
# Task F: report
# ---------------------------------------------------------------------------

def _wrap_text(text: str, width: int = 96, indent: str = "  ") -> str:
    """Wrap requirement text for the terminal, indented on
    every line so a wrapped line is never mistaken for a
    new ID, test, or section line."""
    import textwrap

    return "\n".join(
        textwrap.wrap(
            text,
            width=width,
            initial_indent=indent,
            subsequent_indent=indent,
        )
    )


def print_report(result: TraceResult, root: Path) -> None:
    """Print sections 1-7 in order, readable in a terminal."""
    requirements = result.requirements
    tests = result.tests
    by_id: dict[str, Requirement] = {r.req_id: r for r in requirements}
    hlrs = sorted(
        (r for r in requirements if r.is_hlr), key=lambda r: r.req_id
    )
    llrs = sorted(
        (r for r in requirements if not r.is_hlr), key=lambda r: r.req_id
    )
    # Same rule as build_trace(): only a test tagged to
    # an existing LLR whose method is exactly "Test"
    # counts as a valid linked test. Tests tagged to
    # HLRs, unknown IDs, or Inspection/Analysis LLRs
    # are excluded here; they are reported in section 6.
    tests_by_llr: dict[str, list[TestCase]] = {}
    for test in tests:
        if test.req_id is None:
            continue
        req = by_id.get(test.req_id)
        if (
            req is not None
            and not req.is_hlr
            and req.method == "Test"
        ):
            tests_by_llr.setdefault(test.req_id, []).append(test)

    print("AeroVerify traceability report")
    print(f"Project root: {root}")
    print()

    # 1. Requirements summary.
    print("1. Requirements summary")
    print("-----------------------")
    print(f"Total requirements: {len(requirements)}")
    print(f"  HLR: {len(hlrs)}")
    print(f"  LLR: {len(llrs)}")
    for method in ("Test", "Inspection", "Analysis"):
        count = sum(1 for r in requirements if r.method == method)
        print(f"  {method}: {count}")
    print(f"Unity test functions discovered: {len(tests)}")
    tagged = sum(1 for t in tests if t.req_id is not None)
    print(f"  With a REQ tag: {tagged}")
    print(f"  Without a REQ tag: {len(tests) - tagged}")
    print()

    # 2. Downward traceability matrix.
    print("2. Downward traceability matrix (HLR -> LLR -> test)")
    print("------------------------------------------------------")
    for hlr in hlrs:
        print(f"{hlr.req_id}:")
        print(_wrap_text(hlr.text, indent="  "))
        children = [r for r in llrs if r.parent == hlr.req_id]
        if not children:
            print("  [GAP] No child LLR.")
        for llr in children:
            print(f"  {llr.req_id} ({llr.method}):")
            print(_wrap_text(llr.text, indent="    "))
            linked = tests_by_llr.get(llr.req_id, [])
            if not linked:
                print("    (no tests)")
            for test in linked:
                print(f"    - {test.name} "
                      f"({test.file.name}:{test.line_no})")
    # LLRs with no valid parent belong to no HLR, so they
    # would otherwise vanish from this matrix. List them
    # here, flagged, with their tests.
    unparented = [
        r for r in llrs
        if r.parent == ""
        or r.parent not in by_id
        or not by_id[r.parent].is_hlr
    ]
    if unparented:
        print("LLRs with no valid parent HLR:")
        for llr in unparented:
            print(f"  {llr.req_id} ({llr.method}): "
                  f"[GAP] {llr.req_id} has no parent HLR.")
            print(_wrap_text(llr.text, indent="    "))
            linked = tests_by_llr.get(llr.req_id, [])
            if not linked:
                print("    (no tests)")
            for test in linked:
                print(f"    - {test.name} "
                      f"({test.file.name}:{test.line_no})")
    print()

    # 3. Upward traceability matrix.
    print("3. Upward traceability matrix (test -> LLR -> HLR)")
    print("----------------------------------------------------")
    for test in tests:
        if test.req_id is None:
            print(f"{test.name}: [GAP] no REQ tag")
            continue
        req = by_id.get(test.req_id)
        if req is None:
            print(f"{test.name}: [GAP] {test.req_id} (unknown ID)")
            continue
        if req.is_hlr:
            # A test tagged with an HLR has no LLR parent chain.
            print(f"{test.name}: {test.req_id} -> [GAP] "
                  f"{test.req_id} has no parent HLR.")
            continue
        parent = by_id.get(req.parent)
        if parent is None or not parent.is_hlr:
            print(f"{test.name}: {test.req_id} -> [GAP] "
                  f"{test.req_id} has no parent HLR.")
            continue
        print(f"{test.name}: {test.req_id} -> {req.parent}")
    print()

    # 4. Inspection requirements.
    print("4. Inspection requirements (listed, not gaps)")
    print("---------------------------------------------")
    inspection = [r for r in requirements if r.method == "Inspection"]
    if not inspection:
        print("(none)")
    for req in sorted(inspection, key=lambda r: r.req_id):
        print(f"{req.req_id} (parent: {req.parent or '-'})")
        print(_wrap_text(req.text, indent="  "))
    print()

    # 5. Analysis requirements.
    print("5. Analysis requirements (listed, not gaps)")
    print("-------------------------------------------")
    analysis = [r for r in requirements if r.method == "Analysis"]
    if not analysis:
        print("(none)")
    for req in sorted(analysis, key=lambda r: r.req_id):
        print(f"{req.req_id} (parent: {req.parent or '-'})")
        print(_wrap_text(req.text, indent="  "))
    print()

    # 6. Traceability gaps.
    print("6. Traceability gaps")
    print("--------------------")
    if not result.gaps:
        print("None.")
    else:
        categories = [
            "HLR with no LLR",
            "LLR with no valid parent",
            "Test-method requirement with no test",
            "Orphan test function",
            "Test tagged with an unknown requirement ID",
        ]
        for category in categories:
            found = [g for g in result.gaps if g.category == category]
            for gap in found:
                print(f"[{category}] {gap.subject}: {gap.detail}")
    print()

    # 7. Final result.
    print("7. Final result")
    print("---------------")
    if result.has_gaps:
        counts = Counter(g.category for g in result.gaps)
        print(f"FAIL: {len(result.gaps)} traceability gap(s):")
        for category, count in counts.items():
            print(f"  {category}: {count}")
        print("Exit code: 1")
    else:
        print("PASS: no traceability gaps.")
        print("Exit code: 0")


# ---------------------------------------------------------------------------
# Entry point
# ---------------------------------------------------------------------------

def find_project_root() -> Path:
    """The project root is the parent of tools/, resolved
    relative to this file, never hardcoded."""
    return Path(__file__).resolve().parent.parent


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description="Check AeroVerify requirements traceability."
    )
    parser.add_argument(
        "--root",
        type=Path,
        default=None,
        help="project root (default: parent of tools/)",
    )
    args = parser.parse_args(argv)
    root = args.root.resolve() if args.root else find_project_root()

    try:
        requirements = parse_requirements(
            root / "requirements" / "requirements.csv"
        )
        tests = discover_tests(root / "tests")
    except TraceError as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        print("Final result: ERROR (see above). Exit code: 2",
              file=sys.stderr)
        return 2
    except (csv.Error, UnicodeDecodeError) as exc:
        # Belt and braces: parse_requirements() already
        # converts these to TraceError. If one ever escapes
        # from another path, it is still a clear error,
        # exit code 2, with no traceback.
        print(f"ERROR: malformed CSV: {exc}", file=sys.stderr)
        print("Final result: ERROR (see above). Exit code: 2",
              file=sys.stderr)
        return 2

    result = build_trace(requirements, tests)
    print_report(result, root)
    return 1 if result.has_gaps else 0


if __name__ == "__main__":
    raise SystemExit(main())
