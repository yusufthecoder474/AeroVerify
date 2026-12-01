<div align="center">

# 🚁 AeroVerify

### A requirements-traced verification toolkit for an embedded UAV altitude-hold controller

[![Language](https://img.shields.io/badge/language-C99-blue)](https://en.cppreference.com/w/c/99)
[![Compiler](https://img.shields.io/badge/compiler-GCC%2014.2.0-00599C)](https://gcc.gnu.org/)
[![Tests](https://img.shields.io/badge/Unity%20tests-71%20passed-2ea44f)](#-verification-results)
[![Traceability](https://img.shields.io/badge/traceability-0%20gaps-2ea44f)](#-requirements-and-traceability)
[![Mutation](https://img.shields.io/badge/mutation-5%2F5%20killed-2ea44f)](#-mutation-testing)
[![AeroVerify CI](https://github.com/yusufthecoder474/AeroVerify/actions/workflows/ci.yml/badge.svg?branch=master)](https://github.com/yusufthecoder474/AeroVerify/actions/workflows/ci.yml)
[![Scope](https://img.shields.io/badge/DO--178C-inspired%20not%20certification%20evidence-orange)](#scope-and-disclaimer)


**Built with C99 · Python · CMake · Unity · GCC 14 · gcov**

[GitHub profile](https://github.com/yusufthecoder474) · [Interface document](docs/INTERFACE.md)

</div>

---

## 📌 What is AeroVerify?

AeroVerify is a small, low-cost verification toolkit built around two pieces of embedded-style C software:

1. **An altitude-hold controller** — a fixed-step PID controller with anti-windup, sensor checks, and safety modes.
2. **A byte-wise serial protocol parser** — a framed message parser with CRC checking, timeouts, and sequence tracking.

The project focuses on a practical verification problem: **a passing unit-test run is not enough on its own**. Tests should connect to requirements, structural coverage should show which code paths ran, and mutation testing should show whether the tests detect deliberately introduced faults.

AeroVerify brings those activities into one repeatable local workflow:

```text
Requirements → Unity tests → Traceability → GCC coverage → MATLAB-to-C back-to-back → Mutation testing
```

> **Scope:** AeroVerify is DO-178C-inspired and is **not certification evidence**. It is an educational engineering project, not a certified process, tool, aircraft controller, or substitute for a qualified verification environment.

## 📸 Screenshots & verification evidence

The visuals below are saved in [`docs/screenshots/`](docs/screenshots/). The terminal evidence panels are rendered from the WSL command outputs supplied for this project; they are not raw desktop captures. The architecture and protocol visuals are explanatory diagrams based on the checked-in software interfaces.

### MATLAB reference output

![MATLAB reference model output](docs/screenshots/08-matlab-reference-output.png)

### System overview

![AeroVerify software and verification architecture](docs/screenshots/01-architecture-overview.png)

### Unity test run

![Unity test summary: 71 tests passed](docs/screenshots/02-unity-test-results.png)

### Requirements traceability

![Traceability report: 37 requirements, 71 tagged tests, zero gaps](docs/screenshots/03-traceability-results.png)

### GCC 14 structural coverage

![GCC 14 coverage report for altitude_hold.c and protocol.c](docs/screenshots/04-gcc14-coverage-report.png)

### Mutation testing

![Five hand-written mutants killed by the Unity test suite](docs/screenshots/05-mutation-test-results.png)

### Serial frame format

![AeroVerify serial frame layout](docs/screenshots/06-protocol-frame-layout.png)

### Original WSL coverage terminal capture

![Original WSL coverage terminal screenshot](docs/screenshots/07-original-wsl-coverage-screenshot.png)

---

## 🧭 How the system works

### 1. Altitude-hold controller

The caller owns the controller state and configuration. On each update, it supplies a setpoint, measured altitude, and timestamp. The controller validates the sample before calculating a PID output.

```text
Caller-owned state + configuration
                 │
                 ▼
           AltHold_Update()
                 │
                 ▼
     Range → Stale → Stuck checks
           │              │
        invalid          valid
           │              ▼
           │        PID calculation
           │              │
           │        Anti-windup
           │              │
           └──────────┬───┘
                      ▼
             Normalised output
```

**Controller behaviour**

| Item | Implemented behaviour |
|---|---|
| Altitude range | 0–1000 m, inclusive |
| Sample time | Fixed `dt = 0.02 s` (20 ms) |
| Stale detection | More than 100 ms since the last received sample; unsigned 32-bit timestamp subtraction |
| Stuck detection | 10 qualifying, bit-identical in-range and timely readings |
| PID | Proportional, integral, and derivative terms |
| Anti-windup | Integrator clamp and conditional integration |
| Output | Clamped to configured normalized minimum and maximum |
| Modes | `INIT`, `ACTIVE`, `DEGRADED`, `FAILSAFE` |
| Failsafe | Entered on the fifth consecutive invalid update from `ACTIVE`; latched until `AltHold_Init()` |

The output is a **normalised control value**. It is not a PWM signal, motor command, or throttle percentage. Mapping it to an actuator is outside this project.

### 2. Serial protocol

The protocol code builds a frame into a caller-owned byte buffer and parses incoming data one byte at a time.

```text
SOF | LEN | SEQ | TYPE | PAYLOAD | CRC_HI | CRC_LO
```

| Field | Meaning |
|---|---|
| `SOF` | Start marker `0xA5` |
| `LEN` | Payload length only; maximum 64 bytes |
| `SEQ` | 8-bit sequence counter; wraps from 255 to 0 |
| `TYPE` | Message type |
| `PAYLOAD` | 0–64 bytes |
| `CRC_HI`, `CRC_LO` | CRC16-CCITT, high byte first |

CRC parameters: polynomial `0x1021`, initial value `0xFFFF`, no reflection, no final XOR. The CRC covers `LEN | SEQ | TYPE | PAYLOAD`; it does not cover SOF or the CRC bytes.

The parser distinguishes incomplete frames, valid frames, sequence gaps, bad CRC, bad length, and timeout. A valid frame with a sequence gap is still delivered to the caller with `PROTOCOL_SEQ_GAP`.

### 3. Verification workflow

| Stage | What it answers | Tool |
|---|---|---|
| Requirements | What must the software do? | `requirements/requirements.csv` |
| Unit tests | Does the implementation satisfy selected requirement cases? | Unity + CTest |
| Traceability | Does each Test-method LLR have a tagged test, and can tests trace back to an HLR? | `tools/trace.py` |
| Structural coverage | Which firmware executable lines, branches, and conditions ran? | GCC 14 + gcov + `tools/coverage.py` |
| MATLAB-to-C back-to-back | Does the C controller match MATLAB-generated reference vectors across deterministic scenarios? | `tools/matlab_backtoback.py` |
| Mutation testing | Do tests detect selected, deliberate defects? | `tools/mutants.py` |

The project follows a requirements-first rule: write or review the requirement, derive a test from it, then measure coverage. **Tests are not added just to raise a percentage.** Uncovered code is investigated as a possible missing requirement, defensive path, or dead code.

---

## ✨ Key features

- 🧮 **PID controller:** fixed-step C99 PID with integrator limits, conditional integration, and output saturation.
- 🛡️ **Sensor fault handling:** range, stale-timestamp, and stuck-reading checks with explicit controller modes.
- 🔄 **Protocol parser:** incremental byte parser, CRC16-CCITT validation, timeout handling, and sequence-gap reporting.
- 🧾 **Requirements traceability:** 13 high-level requirements and 24 low-level requirements, with bidirectional trace reporting.
- 🧪 **Automated tests:** 71 Unity test functions, each tagged to a Test-method LLR.
- 📊 **Structural coverage:** firmware-only GCC 14 measurement; test and Unity source files are excluded from coverage totals.
- 🔁 **MATLAB-to-C back-to-back verification:** compares the C controller against MATLAB-generated Step, Ramp, and Sensor Noise vectors (1,500 samples total).
- 🧬 **Mutation testing:** five hand-written mutants applied to isolated temporary project copies.
- 🧰 **Small toolchain:** CMake, CTest, GCC, gcov, and Python standard library; no third-party Python packages for the project tools.

## 🧪 Verification results

These are the results reported by the WSL runs for this project. They are measured outputs, not targets or estimates.

### Test and traceability summary

| Check | Recorded result |
|---|---:|
| High-level requirements (HLR) | 13 |
| Low-level requirements (LLR) | 24 |
| Total requirements | 37 |
| Test-method requirements | 20 |
| Unity tests | **71 passed, 0 failed** |
| Tests carrying a `REQ:` tag | 71 / 71 |
| Traceability gaps | **0** |

### MATLAB-to-C back-to-back verification

A separate MATLAB reference implementation generated deterministic CSV vectors for the C altitude-hold controller. The dedicated comparison tool compiles the C implementation and compares its outputs against the MATLAB-generated reference vectors.

| Scenario | Samples | Maximum absolute output error | Within tolerance | Result |
|---|---:|---:|---:|---|
| Step | 500 | 1.04e-06 | 500/500 | **PASS** |
| Ramp | 500 | 1.25e-06 | 500/500 | **PASS** |
| Sensor Noise | 500 | 1.08e-06 | 500/500 | **PASS** |
| **Total** | **1,500** | — | **100%** | **PASS** |

- Absolute tolerance: `1e-3`
- Status mismatches: `0`
- All samples were within the configured tolerance.
- MATLAB reference: `matlab/aeroverify_reference.m`
- Generated vectors: `tests/vectors/`
- Comparison tool: `tools/matlab_backtoback.py`

The comparison checks the C controller against MATLAB-generated reference output vectors across the three deterministic scenarios. It is a MATLAB-reference-vector-to-C comparison. It is **not Simulink back-to-back verification** and is not certification evidence.

### Structural coverage — GCC 14.2.0 / gcov 14.2.0

| Firmware file | Statement coverage* | Branch coverage | GCC masking MC/DC as reported by gcov |
|---|---:|---:|---:|
| `altitude_hold.c` | **99.07%** (106/107) | **94.00%** (47/50) | **94.00%** (47/50) |
| `protocol.c` | **96.64%** (144/149) | **90.62%** (58/64) | **91.07%** (51/56) |

\*Statement coverage is reported as a **gcov executable-line measure**. It is a line-based proxy and does not count separate C statements when multiple statements share one source line.

The MC/DC label is deliberately precise: **GCC masking MC/DC as reported by gcov**. It is not a claim of DO-178C certification evidence.

The local coverage report records measured coverage. The GitHub Actions workflow also enforces project-defined minimums of 90% statement coverage, 80% branch coverage, and 80% GCC masking MC/DC as reported by gcov.

### Mutation testing

| Result | Count |
|---|---:|
| Designed mutants | 5 |
| Killed | **5** |
| Survived | 0 |
| Invalid | 0 |
| Mutation score | **100.0%** |

The five mutations changed the altitude upper-bound comparison, stale threshold comparison, stuck-sensor threshold, PID output upper clamp, and CRC initial value. All five compiled, and the Unity suite failed for each mutated build.

**Interpretation:** 5/5 means the current tests killed these five selected mutants. It does not mean every possible defect would be detected.

Machine-readable reports are written to:

- `build-coverage/coverage-summary.json`
- `build/matlab-backtoback-summary.json`
- `build-mutants/mutation-summary.json`

These generated directories are local outputs and are excluded from Git.

---

## 🛠️ Technology stack

| Area | Technology |
|---|---|
| Firmware language | C99 |
| Compiler used for reported coverage | GCC 14.2.0 |
| Unit-test framework | Unity v2.7.0 (vendored; MIT license included) |
| Build system | CMake |
| Test runner | CTest |
| Structural coverage | gcov 14.2.0, `--branch-probabilities`, `--conditions` |
| Verification scripts | Python 3 standard library, `ctypes` for back-to-back comparison |
| Tested development environment | Ubuntu 24.04 under WSL |

Compiler rules used for the C project:

```text
-std=c99 -pedantic -Wall -Wextra -Werror
```

Project constraints include no dynamic allocation, no recursion, fixed-size buffers, caller-owned controller state, and small decision logic.

## 🚀 Build and run

### Prerequisites

The recorded setup used Ubuntu 24.04 under WSL with GCC 14.2.0, gcov 14.2.0, CMake, Python 3, and Unity v2.7.0 vendored under `tests/unity/src/`.

Check the tools:

```bash
gcc-14 --version
gcov-14 --version
cmake --version
python3 --version
```

### 1. Configure and build

From the repository root:

```bash
cmake -S . -B build -DCMAKE_C_COMPILER=gcc-14
cmake --build build --parallel
```

### 2. Run unit tests

```bash
ctest --test-dir build --output-on-failure
```

To see the individual Unity test names and assertions:

```bash
./build/aeroverify_tests
```

### 3. Run requirements traceability

```bash
python3 tools/trace.py
```

Exit codes: `0` means no traceability gaps, `1` means gaps were found, and `2` means malformed inputs or a tool error.

### 4. Run GCC structural coverage

```bash
python3 tools/coverage.py
```

Optional thresholds can be supplied when a project-defined gate is chosen:

```bash
python3 tools/coverage.py \
  --min-statement 90 \
  --min-branch 80 \
  --min-mcdc 70
```

The script uses a separate `build-coverage/` directory and instruments only `firmware-c/altitude_hold.c` and `firmware-c/protocol.c`.

### 5. Run MATLAB-to-C back-to-back verification

```bash
python3 tools/matlab_backtoback.py
```

The tool compiles the C altitude-hold controller into a temporary shared library and compares it against the three MATLAB-generated CSV vector files in `tests/vectors/`. It reports sample-level output errors and pass/fail against the configured absolute tolerance. The default tolerance is `1e-3`. The summary is written to `build/matlab-backtoback-summary.json`. It uses Python's standard library and `ctypes`; no CMake configuration is required.

### 6. Run mutation testing

```bash
python3 tools/mutants.py
```

Each mutant is tested in its own temporary copy. The real firmware and test files are not changed. The score is calculated as:

```text
killed / (killed + survived) * 100
```

Invalid mutants are reported separately and excluded from the score.

---

## 📁 Project structure

```text
AeroVerify/
├── CMakeLists.txt
├── .gitignore
├── README.md
├── firmware-c/
│   ├── altitude_hold.c
│   ├── altitude_hold.h
│   ├── protocol.c
│   └── protocol.h
├── matlab/
│   └── aeroverify_reference.m
├── requirements/
│   └── requirements.csv
├── tests/
│   ├── test_runner.c
│   ├── test_altitude_hold.c
│   ├── test_protocol.c
│   └── vectors/\n│       ├── vectors_step.csv\n│       ├── vectors_ramp.csv\n│       └── vectors_noisy.csv\n│   └── unity/
│       ├── LICENSE.txt
│       └── src/
│           ├── unity.c
│           ├── unity.h
│           └── unity_internals.h
├── tools/
│   ├── trace.py
│   ├── coverage.py
│   ├── backtoback.py
│   ├── matlab_backtoback.py
│   └── mutants.py
└── docs/
    ├── INTERFACE.md
    └── screenshots/
```

## 📚 Related work and project gap

These papers provide context for requirements-based avionics testing and MC/DC measurement:

1. **[Functional Requirements-Based Automated Testing for Avionics](https://arxiv.org/abs/1707.01466)** — describes a formal, requirements-based approach to automated test generation. AeroVerify does not generate LLR tests automatically; its scope is to maintain explicit requirement-to-test links and report traceability.
2. **[Efficient Test Data Generation for MC/DC with OCL and Search](https://arxiv.org/abs/2401.03469)** — studies model-based test-data generation using OCL constraints and search strategies. This is adjacent work; AeroVerify does not implement OCL or a model-based test-data generator.
3. **[Modified Condition/Decision Coverage in the GNU Compiler Collection](https://arxiv.org/abs/2501.02133)** — describes GCC 14's masking MC/DC support, which is the basis for the condition measurement reported by this project.

**Project gap, stated narrowly:** AeroVerify demonstrates a small, reproducible workflow that connects a hand-maintained requirements set to tagged Unity tests, firmware-only structural coverage, and a five-mutant experiment. This is a statement of this project's scope, not a claim that no other open-source tools provide similar capabilities. No systematic survey of commercial or open-source verification tools was performed.

## ⚠️ Scope, limitations, and disclaimer

- **Not certification evidence:** AeroVerify is DO-178C-inspired. It does not establish compliance with DO-178C and is not a substitute for certification planning, independence, reviews, audits, or qualified verification processes.
- **No real hardware:** no physical sensor, actuator, flight controller, wiring, electrical interface, hardware-in-the-loop test, or flight test is included.
- **No transport driver:** the protocol handles byte buffers. It does not implement UART, SPI, radio, MAVLink, or ROS integration.
- **No Simulink model:** the MATLAB-to-C comparison uses MATLAB-generated CSV reference vectors. The project does not contain a Simulink model.
- **Mutation testing scope:** five hand-written mutants were tested. All five were detected by the test suite. This result applies only to the selected mutants and does not represent exhaustive mutation testing.
- **Coverage interpretation:** statement coverage is a gcov executable-line measure; MC/DC is reported as GCC masking MC/DC as reported by gcov. No certification credit is claimed.
- **Platform evidence:** the recorded build and verification runs were performed in Ubuntu 24.04 under WSL. A native Windows build has not been claimed here.
- **No web dashboard:** PHP, MySQL, Bootstrap, jQuery, authentication, and deployment services are outside Tier 1 scope.
- **License:** AeroVerify is released under the MIT License. The vendored Unity framework also includes its MIT license.

## 👤 Project

Created as an embedded software development and verification learning project. See the [GitHub profile](https://github.com/yusufthecoder474) for other work.

---

<div align="center">

**AeroVerify — requirements first, tests linked, coverage measured, faults challenged.**

</div>
