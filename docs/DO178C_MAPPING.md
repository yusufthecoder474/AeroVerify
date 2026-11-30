# AeroVerify — DO-178C-Inspired Verification Mapping

> **Important scope statement:** AeroVerify is DO-178C-inspired and is **not certification evidence**. This document is an educational, project-level mapping of selected verification concepts to the artifacts implemented in this repository. It is not a DO-178C compliance matrix, certification plan, or claim that any certification objective has been satisfied.

## 1. Purpose and scope

AeroVerify is a small requirements-traced verification toolkit for two software components: a fixed-step C99 altitude-hold controller and a byte-wise serial protocol parser.

This mapping describes how the project applies three selected verification concepts:

1. Requirements-based testing.
2. Bidirectional requirements traceability.
3. Structural coverage measurement.

Mutation testing is included as supplementary information about the test suite. It is **not** presented as a substitute for any DO-178C activity or objective.

The mapping is limited to the software and local verification workflow in this repository. Tier 1 does not contain real UAV hardware, a sensor driver, an actuator interface, a flight-control integration, or a production target environment.

## 2. Project evidence at the recorded baseline

The following values are the results recorded from the project's WSL runs. They describe this project's current evidence only; they are not prescribed DO-178C thresholds.

| Item | Recorded result | Repository evidence |
|---|---:|---|
| High-level requirements (HLR) | 13 | `requirements/requirements.csv` |
| Low-level requirements (LLR) | 24 | `requirements/requirements.csv` |
| Total requirements | 37 | `requirements/requirements.csv` |
| Test-method requirements | 20 | `requirements/requirements.csv` |
| Unity tests | 71 passed, 0 failed | `tests/`, CMake/CTest run |
| Traceability gaps | 0 | `tools/trace.py` run |
| Mutants killed | 5 of 5 | `tools/mutants.py` run |

The numbers above should be refreshed if the requirements, tests, source code, or tools change. The generated JSON summaries under `build-coverage/` and `build-mutants/` are local run outputs and are excluded from Git by the project ignore rules.

## 3. Mapping: requirements-based testing

### 3.1 Concept applied

The project writes and reviews requirements before deriving tests. Each Test-method LLR is intended to have one or more Unity tests that exercise the specified behavior. Tests include normal cases, boundary values, and selected robustness cases.

### 3.2 Project artifacts and evidence

| Project element | Artifact | How it is used | Evidence / current scope |
|---|---|---|---|
| High- and low-level requirements | `requirements/requirements.csv` | Stores requirement ID, text, parent HLR, and verification method (`Test`, `Inspection`, or `Analysis`). | 13 HLRs and 24 LLRs. |
| Controller tests | `tests/test_altitude_hold.c` | Exercises range limits, timestamp handling, stuck readings, mode transitions, PID terms, anti-windup, output limits, and invalid arguments. | Unity tests are tagged with `REQ: LLR-xxx` comments. |
| Protocol tests | `tests/test_protocol.c` | Exercises frame layout, CRC, payload length, parser results, timeouts, sequence gaps, invalid arguments, and zero-length payloads. | Unity tests are tagged with `REQ: LLR-xxx` comments. |
| Test framework and runner | `tests/test_runner.c`, `tests/unity/` | Runs the test functions through Unity. | Unity v2.7.0 is vendored with its license. |
| Build and test execution | `CMakeLists.txt` | Builds the firmware and Unity test executable and registers the test with CTest. | The recorded run reported 71 tests passed and 0 failed. |

### 3.3 Verification-method allocation

The requirement file currently allocates methods as follows:

| Verification method | Requirements | Project treatment |
|---|---:|---|
| Inspection | 6 | HLR-001–002 and LLR-001–004 are addressed by source/interface inspection, including caller-owned state, fixed-size storage, fixed sample time, and `float` use. |
| Analysis | 11 | HLR-003–013 describe the higher-level behavior and design constraints. The project records these as Analysis requirements; this mapping does not claim a formal independent analysis package. |
| Test | 20 | LLR-005–024 are exercised by the tagged Unity test suite. |

### 3.4 What this demonstrates—and what it does not

The suite demonstrates that the current implementation passes the selected requirement-derived test cases under the recorded GCC/CTest environment. It does not establish that the requirements are complete, correct, unambiguous, or sufficient for an actual aircraft system. A passing test is evidence for the tested case; it is not proof of all possible behavior.

## 4. Mapping: bidirectional requirements traceability

### 4.1 Concept applied

AeroVerify links requirements to tests and tests back to requirements. The intended trace chain is:

```text
HLR → child LLR → tagged Unity test

Unity test → tagged LLR → parent HLR
```

### 4.2 Project artifacts and evidence

| Project element | Artifact | Role |
|---|---|---|
| Requirement hierarchy | `requirements/requirements.csv` | Defines HLR identifiers and each LLR's parent HLR. |
| Test-to-requirement links | `/* REQ: LLR-xxx */` comments in `tests/test_*.c` | Associates a test function with a Test-method LLR. |
| Traceability checker | `tools/trace.py` | Produces downward and upward trace views and reports configured gap categories. |

The checker reports, among other issues, an HLR without an LLR, an LLR without a valid HLR parent, a Test-method requirement without a test, an orphan or incorrectly tagged test, and a test tag that names an unknown requirement ID. Inspection and Analysis requirements are listed separately; they are not treated as missing Unity tests solely because their method is not `Test`.

### 4.3 Recorded evidence

The recorded clean-project run found 37 requirements, 71 test functions, and zero traceability gaps. The checker was also exercised against nine deliberately defective temporary project copies. Those negative checks covered missing/unknown parents, orphan and unknown-ID tags, tests incorrectly tagged to HLRs or Inspection LLRs, malformed CSV, and invalid UTF-8. All nine negative checks produced the expected failure classification in the recorded run.

### 4.4 Limitations

The checker validates the repository's CSV structure and tagging convention. It does not judge the semantic quality of a requirement, prove that a test is adequate, prove that source code fully implements a requirement, or provide independent verification. A syntactically valid `REQ` tag can still point to a weak test; human review remains necessary.

## 5. Mapping: structural coverage measurement

### 5.1 Concept applied

The project measures execution of the two firmware source files after running the Unity suite. Coverage instrumentation is enabled through an opt-in CMake option and is applied to `firmware-c/altitude_hold.c` and `firmware-c/protocol.c` only. Test source files and the Unity framework are excluded from the reported firmware totals.

### 5.2 Project artifacts

| Project element | Artifact | Role |
|---|---|---|
| Coverage build option | `CMakeLists.txt` (`AEROVERIFY_ENABLE_COVERAGE`) | Adds GCC coverage instrumentation only to the two firmware source files when enabled. The option is OFF by default. |
| Coverage runner and parser | `tools/coverage.py` | Checks GCC/gcov versions, configures a separate build, runs tests, invokes gcov, parses JSON, calculates metrics, applies only explicitly supplied thresholds, and writes a JSON summary. |
| Compiler and coverage tools | GCC 14.2.0 and gcov 14.2.0 | Generate the recorded coverage data. |
| Machine-readable result | `build-coverage/coverage-summary.json` | Stores the measured coverage summary for the local run. This generated output is not committed by default. |

### 5.3 Metric definitions used by this project

- **Statement coverage (gcov executable-line measure):** counts executable source-line entries reported by gcov. It is a line-based proxy; it does not count separate C statements when multiple statements share one source line.
- **Branch coverage:** counts the branch outcomes reported by gcov for the selected firmware file and treats an outcome as covered when its execution count is greater than zero.
- **GCC masking MC/DC as reported by gcov:** uses gcov's condition `covered` and `count` fields. AeroVerify does not independently reinterpret those condition records and does not substitute branch coverage for MC/DC.

The labels above are intentionally specific to the implementation and tool output. In particular, **GCC masking MC/DC as reported by gcov** must not be presented as proof that a DO-178C MC/DC objective has been satisfied.

### 5.4 Recorded coverage results

The latest recorded WSL run used GCC 14.2.0 and gcov 14.2.0, after the nine additional robustness tests were added.

| Firmware source | Statement coverage (gcov executable-line measure) | Branch coverage | GCC masking MC/DC as reported by gcov |
|---|---:|---:|---:|
| `altitude_hold.c` | 99.07% (106/107) | 94.00% (47/50) | 94.00% (47/50) |
| `protocol.c` | 96.64% (144/149) | 90.62% (58/64) | 91.07% (51/56) |

No thresholds were supplied in that run. Therefore, the report's `FINAL RESULT: PASS` means the coverage pipeline completed and generated its measurements; it does **not** mean a project-defined threshold was met.

### 5.5 Uncovered executable paths

The subsequent uncovered-line inspection identified six executable lines not executed in the recorded run:

- `altitude_hold.c`: one defensive `AltHold_Init(NULL)` return path.
- `protocol.c`: the defensive `Protocol_Init(NULL)` and `Protocol_Crc16(NULL)` return paths, plus the parser's invalid internal-state `default` recovery path (three source lines).

These paths were intentionally not turned into tests solely to increase coverage. The current requirement set does not specify those defensive behaviors. If the requirements or implementation change, this classification must be reviewed again.

### 5.6 Limitations

Coverage shows which instrumented executable lines, branch outcomes, and gcov-reported conditions ran in this test execution. It does not by itself prove requirement correctness, test adequacy, absence of defects, execution-time suitability, target-hardware behavior, or certification compliance. The recorded run had no configured coverage thresholds.

## 6. Supplementary evidence: mutation testing

Mutation testing is an additional test-suite quality experiment in AeroVerify. It is not presented as a substitute for requirements-based verification or structural coverage.

`tools/mutants.py` applies five hand-written source mutations to isolated temporary project copies. The real repository source is not modified during the experiment. The recorded baseline passed all 71 Unity tests; all five mutants compiled and were killed by test failures, producing a mutation score of 5/5 (100.0%).

The score applies only to these five selected mutants. It does not mean that every possible defect would be detected. The result is stored locally in `build-mutants/mutation-summary.json` and is generated output rather than a source artifact.

## 7. Evidence-to-concept summary

| Selected verification concept | Main repository artifacts | Recorded evidence | Important limitation |
|---|---|---|---|
| Requirements-based testing | `requirements/requirements.csv`, `tests/`, `CMakeLists.txt` | 20 Test-method LLRs; 71 Unity tests passed | The project does not establish requirements completeness or formal verification independence. |
| Bidirectional traceability | `tools/trace.py`, `requirements/requirements.csv`, `REQ` tags in Unity tests | 37 requirements, 71 discovered tests, zero reported gaps; nine negative checker tests passed | Automated link checking does not establish semantic correctness of requirements or tests. |
| Structural coverage | `tools/coverage.py`, coverage-enabled `CMakeLists.txt`, GCC/gcov JSON | Per-file executable-line, branch, and GCC masking MC/DC results shown above | Gcov metrics are tool-reported measurements, not certification evidence; no thresholds were supplied. |
| Supplementary mutation experiment | `tools/mutants.py` | Five selected mutants killed out of five | Small, hand-selected mutant set; not an exhaustive measure of fault detection. |

## 8. Explicit exclusions and limitations

AeroVerify does not claim or provide:

- DO-178C compliance, approval, certification, or certification evidence;
- an aircraft software level, system safety assessment, or DAL allocation;
- a certification plan, software development plan, software verification plan, or complete life-cycle data package;
- qualified verification tools or tool-qualification evidence;
- independent verification or independence records;
- a complete assessment of all applicable DO-178C objectives;
- real aircraft hardware, sensors, actuators, wiring, buses, or flight testing;
- target-processor integration, timing analysis, worst-case execution-time evidence, stack analysis, or resource qualification;
- system-level integration evidence, hardware/software integration evidence, or operational validation.

The project is a local educational demonstration of selected requirements and verification practices. Its results must not be used to support an aircraft airworthiness or certification claim.

## 9. Reproduction commands

Run these commands from the repository root in the documented WSL environment. They reproduce the local project checks; they do not turn the project into certification evidence.

```bash
# Normal build and Unity tests
cmake -S . -B build -DCMAKE_C_COMPILER=gcc-14
cmake --build build --parallel
ctest --test-dir build --output-on-failure

# Bidirectional requirements traceability
python3 tools/trace.py

# GCC 14 structural coverage (no thresholds supplied by default)
python3 tools/coverage.py

# Five-mutant experiment
python3 tools/mutants.py
```

The relevant generated reports are:

```text
build-coverage/coverage-summary.json
build-mutants/mutation-summary.json
```

Refresh the result tables in `README.md` and this document only after rerunning the relevant commands and reviewing their outputs.

---

**Final statement:** AeroVerify demonstrates a small, traceable, locally repeatable verification workflow inspired by selected DO-178C concepts. It is not certification evidence and makes no claim of DO-178C compliance.
