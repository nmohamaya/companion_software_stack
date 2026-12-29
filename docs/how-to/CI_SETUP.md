# CI Pipeline Setup Guide

> How the GitHub Actions CI pipeline is structured, why each piece exists,
> and how to modify it. Aimed at DevOps newcomers and contributors adding
> new CI jobs.

**Workflow file:** [`.github/workflows/ci.yml`](../../.github/workflows/ci.yml)
**Runner:** `ubuntu-24.04` (GitHub-hosted)
**Trigger:** push to `main`/`develop`, pull requests to `main`

---

## Table of Contents

- [CI Pipeline Setup Guide](#ci-pipeline-setup-guide)
  - [Table of Contents](#table-of-contents)
  - [Pipeline Overview](#pipeline-overview)
  - [Job Dependency Graph](#job-dependency-graph)
  - [Job 1 — format-check (Fast Gate)](#job-1--format-check-fast-gate)
  - [Job 2 — build-and-test (4-Leg Matrix)](#job-2--build-and-test-4-leg-matrix)
    - [Why both Release (plain) and Debug (sanitizer) legs?](#why-both-release-plain-and-debug-sanitizer-legs)
    - [Matrix naming](#matrix-naming)
    - [Steps breakdown](#steps-breakdown)
    - [Why `fail-fast: false`?](#why-fail-fast-false)
  - [Job 3 — coverage](#job-3--coverage)
  - [CMake Build Options](#cmake-build-options)
  - [Zenoh Installation on CI](#zenoh-installation-on-ci)
  - [Sanitizer Details](#sanitizer-details)
    - [AddressSanitizer (ASan)](#addresssanitizer-asan)
    - [ThreadSanitizer (TSan)](#threadsanitizer-tsan)
    - [UndefinedBehaviorSanitizer (UBSan)](#undefinedbehaviorsanitizer-ubsan)
  - [Known Issues \& Workarounds](#known-issues--workarounds)
  - [Adding a New CI Job](#adding-a-new-ci-job)
  - [Adding a New Matrix Leg](#adding-a-new-matrix-leg)
  - [Local Reproduction](#local-reproduction)
    - [Automated: `deploy/run_ci_local.sh`](#automated-deployrun_ci_localsh)
---

## Pipeline Overview

Local CI and the hosted workflows use [the same job commands](../../deploy/ci_check.sh).
Format, doc lint, Release, sanitizer, coverage and Python checks are independent.
A failure in one matrix leg leaves the remaining legs running. Static analysis,
the safety audit and agent boundaries are advisory. The PR-size check is a gate.

## Job Dependency Graph

The shared runner executes local jobs serially and collects each result.
GitHub Actions can run the same checks in parallel.

---

## Job 1 — format-check (Fast Gate)

**Purpose:** Catch formatting drift before spending CI minutes on builds.

**How it works:**
1. Installs `clang-format-18` (pinned version for reproducibility).
2. Runs `find` across `common/`, `process[1-7]_*/`, and `tests/` for `*.h` and `*.cpp` files.
3. Invokes `clang-format-18 --dry-run --Werror` — exits non-zero if any file differs from the formatted version.

**Key details:**
- The `find` command uses `\( -name '*.h' -o -name '*.cpp' \)` with explicit parentheses — without them, `find`'s operator precedence causes only `.cpp` files to be checked (see PR #72 review).
- Uses `-print0 | xargs -0` for safe handling of paths with spaces.
- The `build-and-test` matrix has `needs: format-check`, so formatting failures short-circuit the entire pipeline.

**Config file:** [`.clang-format`](../../.clang-format) (4-space indent, K&R braces, 100-col limit, left pointer alignment).

**Fixing a format failure locally:**
```bash
# Check which files need formatting:
find common process[1-7]_* tests \( -name '*.h' -o -name '*.cpp' \) -print0 \
  | xargs -0 clang-format-18 --dry-run --Werror

# Auto-fix all files:
find common process[1-7]_* tests \( -name '*.h' -o -name '*.cpp' \) -print0 \
  | xargs -0 clang-format-18 -i
```

---

## Job 2 — build-and-test (4-Leg Matrix)

The build matrix varies the sanitizer across 4 legs. All legs use Zenoh (the sole IPC backend):

| # | `sanitizer` | Build Type | Notes |
|---|-------------|------------|-------|
| 1 | `none` | Release | Baseline — no instrumentation |
| 2 | `asan` | Debug | AddressSanitizer — memory errors, leaks |
| 3 | `tsan` | Debug | ThreadSanitizer — data races |
| 4 | `ubsan` | Debug | UndefinedBehaviorSanitizer |

### Why both Release (plain) and Debug (sanitizer) legs?

The plain and sanitizer legs build in different modes and catch **different classes of problems**. Neither is a superset of the other.

| Leg type | Build mode | What it catches |
|----------|-----------|------------------|
| **Plain** (leg 1) | `Release -O2` | Optimisation-triggered warnings (e.g. `-Wstringop-truncation`, `-Wmaybe-uninitialized`), Release-only codepaths (`#ifdef NDEBUG`, `assert()` removal), and ensures the **actual shipping binary** compiles cleanly |
| **Sanitizer** (legs 2–4) | `Debug -O0` | Memory errors (ASan), data races (TSan), undefined behaviour (UBSan) — runtime correctness issues that `-O0` makes easier to diagnose with precise stack traces |

**Why the difference matters:**

1. **GCC performs deeper static analysis at `-O2`.** Interprocedural optimisations like inlining and constant propagation let GCC track values across function boundaries, enabling warnings that are invisible at `-O0`. Example: `-Wstringop-truncation` fires in Release when GCC statically determines a `strncpy` source is longer than the destination — this analysis is skipped at `-O0` (see [CI_ISSUES.md CI-008](../tracking/CI_ISSUES.md)).

2. **Release and Debug builds produce different binaries.** `NDEBUG` is defined in Release, disabling `assert()`. Code behind `#ifndef NDEBUG` (debug logging, extra validation) only compiles in Debug. Both paths need testing.

3. **Sanitizers require `-O0`** (or `-O1` at most) for accurate diagnostics. At `-O2`, the compiler reorders, inlines, and eliminates code, making sanitizer reports harder to interpret and occasionally producing false positives.

In short: the plain leg answers "does our shipping binary compile and pass tests?", while sanitizer legs answer "does our code have memory/thread/UB correctness issues?". Both are necessary.

### Matrix naming

The `name` field uses a GitHub Actions expression to produce clean labels:
```yaml
name: build (${{ matrix.sanitizer == 'none' && 'default' || matrix.sanitizer }})
```
This produces names like `build (default)`, `build (asan)`, `build (tsan)`, `build (ubsan)`.

### Steps breakdown

1. **Checkout** — `actions/checkout@v4`
2. **Install dependencies** — apt packages: `build-essential cmake libspdlog-dev libeigen3-dev nlohmann-json3-dev libgtest-dev`
3. **Install Zenoh** — Pre-built zenohc debs + zenoh-cpp headers (see [Zenoh Installation](#zenoh-installation-on-ci))
4. **Fix ASLR for TSan** (conditional) — `sudo sysctl vm.mmap_rnd_bits=28` (see [Known Issues](#known-issues--workarounds))
5. **Configure CMake** — Sets `ALLOW_INSECURE_ZENOH=ON`, `ENABLE_ASAN/TSAN/UBSAN`, build type
6. **Build** — `cmake --build build -j$(nproc)`
7. **Run tests** — `ctest --output-on-failure -j$(nproc)` (TSan excludes `Zenoh|Mavlink|Yolo|Liveliness`)

### Why `fail-fast: false`?

Without this, GitHub cancels all matrix legs as soon as one fails. We want all 4 legs to finish so we can see the full picture — e.g., a TSan failure doesn't hide an ASan failure in a different leg.

---

## Job 3 — coverage

**Purpose:** Measure test coverage and produce a downloadable HTML report.

**How it works:**
1. Installs Zenoh (same as build-and-test) + `lcov`.
2. Builds with `ENABLE_COVERAGE=ON` and `ALLOW_INSECURE_ZENOH=ON` (adds `--coverage -fprofile-arcs -ftest-coverage` flags).
3. Zeros gcov counters, runs the full test suite.
4. `lcov --capture` collects raw `.gcda` data.
5. `lcov --remove` strips system headers (`/usr/*`), googletest, and test source files.
6. `genhtml` produces an HTML report.
7. The lcov data + summary + HTML are assembled under `evidence/coverage/<ts>_<sha>/` and `actions/upload-artifact@v4` uploads them as `evidence-coverage` (14-day retention). See [EVIDENCE.md](EVIDENCE.md) (Issue #804).

**Downloading the report:** Go to the workflow run → Artifacts → click `evidence-coverage` → unzip → open `<run>/html/index.html`.

**Current baseline:** ~75% line coverage, ~85% function coverage.

---

## Evidence artifacts (Issue #804)

Every assurance report CI generates is stored under the canonical `evidence/` layout (`evidence/<category>/<UTC-ts>_<git-sha>/` + `manifest.txt` provenance stamp — spec in [EVIDENCE.md](EVIDENCE.md)) and uploaded as a workflow artifact:

| Artifact | Source job | Contents |
| --- | --- | --- |
| `evidence-tests-<variant>` | `build-and-test` matrix (default/asan/tsan/ubsan) | full `ctest_<variant>.log` |
| `evidence-coverage` | `coverage` | `coverage.info`, `summary.txt`, `html/` |
| `evidence-static-analysis` | `cppcheck (advisory)` | `cppcheck.log` |
| `evidence-safety-audit` | `safety-audit (advisory)` | `safety_audit_report.md` (28-rule CLAUDE.md audit) |

The `safety-audit` job is **advisory** (non-blocking) while the known rule backlog is triaged — promotion path per ADR-016, tracked in `docs/tracking/IMPROVEMENTS.md`. Locally, `deploy/run_ci_local.sh` and `deploy/safety_audit.sh` write into the same `evidence/` layout.

---

## CMake Build Options

These options control CI behaviour and are also available for local development:

| Option | Default | Purpose | CI usage |
|--------|---------|---------|----------|
| `ENABLE_ASAN` | `OFF` | AddressSanitizer | Leg 2 |
| `ENABLE_TSAN` | `OFF` | ThreadSanitizer | Leg 3 |
| `ENABLE_UBSAN` | `OFF` | UBSan | Leg 4 |
| `ENABLE_COVERAGE` | `OFF` | gcov instrumentation | Coverage job |
| `ALLOW_INSECURE_ZENOH` | `OFF` | Skip TLS config requirement | All legs (CI/dev only) |
| `CMAKE_BUILD_TYPE` | — | `Release` (normal) / `Debug` (sanitizer/coverage) | Set per leg |

**Note:** Zenoh is always enabled — there is no `ENABLE_ZENOH` flag. The legacy POSIX SHM backend was removed in Issue #126 (PR #151).

**Mutual exclusivity:** `ENABLE_ASAN` and `ENABLE_TSAN` cannot both be `ON` — CMake emits `FATAL_ERROR`.

**Example local commands:**
```bash
# ASan build:
cmake -B build -DCMAKE_BUILD_TYPE=Debug -DALLOW_INSECURE_ZENOH=ON -DENABLE_ASAN=ON
cmake --build build -j$(nproc)
ctest --test-dir build --output-on-failure

# Coverage build:
cmake -B build-cov -DCMAKE_BUILD_TYPE=Debug -DALLOW_INSECURE_ZENOH=ON -DENABLE_COVERAGE=ON
cmake --build build-cov -j$(nproc)
ctest --test-dir build-cov --output-on-failure
lcov --capture --directory build-cov --output-file coverage.info --ignore-errors mismatch
lcov --remove coverage.info '/usr/*' '*/tests/*' --output-file coverage.info --ignore-errors unused
genhtml coverage.info --output-directory coverage-report
# Open coverage-report/index.html
```

---

## Zenoh Installation on CI

Zenoh is not available via `apt`, so the CI installs it from GitHub releases:

1. **zenohc** (C library) — Pre-built `.deb` packages from [eclipse-zenoh/zenoh-c releases](https://github.com/eclipse-zenoh/zenoh-c/releases). Currently pinned to **v1.7.2**.
   - These debs are built **without** the `shared-memory` Cargo feature, so `PosixShmProvider` returns `nullptr` at runtime. SHM-specific tests use `GTEST_SKIP()`. See [CI_ISSUES.md CI-001](../tracking/CI_ISSUES.md).
   - Building from source with `-DZENOHC_BUILD_WITH_SHARED_MEMORY=ON` was attempted but fails with opaque-type size mismatches. See [CI_ISSUES.md CI-003](../tracking/CI_ISSUES.md).

2. **zenoh-cpp** (header-only C++ bindings) — Cloned from GitHub at the matching version tag, installed via `cmake --install`.

**Upgrading Zenoh version:**
```yaml
# In ci.yml, update:
ZENOH_VERSION="1.8.0"  # example
# And update the zenoh-cpp clone tag to match
```

Test locally first — Zenoh API breaking changes are common between minor versions.

---

## Sanitizer Details

### AddressSanitizer (ASan)

**Detects:** heap/stack buffer overflow, use-after-free, double-free, memory leaks
**Flags:** `-fsanitize=address -fno-omit-frame-pointer -fno-optimize-sibling-calls`
**Overhead:** ~2x slower, ~2x more memory
**Build type:** Debug (for useful stack traces)

### ThreadSanitizer (TSan)

**Detects:** data races, deadlocks, thread leaks
**Flags:** `-fsanitize=thread -fno-omit-frame-pointer -fno-optimize-sibling-calls -Wno-tsan`
**Overhead:** ~5-15x slower, ~5-10x more memory
**Build type:** Debug
**Special handling:**
- ASLR fix: `sudo sysctl vm.mmap_rnd_bits=28` (kernel 6.17+ uses 32 bits, TSan only supports <=28)
- `-Wno-tsan` suppresses GCC 13's warning about `atomic_thread_fence` under TSan + `-Werror`
- Tests depending on uninstrumented libraries (`Zenoh|Mavlink|Yolo|Liveliness`) are excluded via `ctest -E`

### UndefinedBehaviorSanitizer (UBSan)

**Detects:** signed integer overflow, null pointer dereference, misaligned access, shift errors
**Flags:** `-fsanitize=undefined -fno-omit-frame-pointer`
**Overhead:** minimal (~10-20%)
**Build type:** Debug

---

## Known Issues & Workarounds

These are summarized here for quick reference. Full details are in [CI_ISSUES.md](../tracking/CI_ISSUES.md).

| ID | Issue | Workaround | Ref |
|----|-------|-----------|-----|
| CI-001 | Zenoh SHM tests fail (pre-built debs lack SHM feature) | `GTEST_SKIP()` when `shm_provider()` is `nullptr` | CI_ISSUES.md |
| CI-002 | Unused parameter `-Werror` failure | Fix the code, don't suppress the warning | CI_ISSUES.md |
| CI-003 | zenoh-c source build fails (opaque-type size mismatch) | Use pre-built debs instead | CI_ISSUES.md |
| CI-005 | TSan + GCC 13 `-Wtsan` warning | `-Wno-tsan` in ENABLE_TSAN block | CI_ISSUES.md |
| — | TSan crash on kernel >=6.17 (`FATAL: unexpected memory mapping`) | `sudo sysctl vm.mmap_rnd_bits=28` | BUG_FIXES.md #11 |
| — | TSan false positives with Zenoh/MAVSDK/OpenCV | Exclude those tests via `ctest -E` regex | ci.yml |
| — | Sanitizer overhead breaks latency-budget tests | `GTEST_SKIP()` when `drone::test::is_sanitizer_build()` is true | PR #739 |

---

## Sanitizer discipline (PR #739 lessons)

Three patterns codified after PR #739 caught real bugs that were being masked.

### Gate ordering — format-check must not be a hard gate before sanitizer legs

> **Status:** fix landed in PR #759 (Issue #758). `.github/workflows/ci.yml` no longer has `build-and-test: needs: format-check`. The two jobs run in parallel as siblings; both independently block merge.

The CI pipeline used to run format-check as a **required** prerequisite of `build-and-test`. A format-check failure caused the entire build matrix to be **skipped**, and a skipped check shows up green-ish on the PR — so three sanitizer test failures (`LatencyProfiler.OverheadUnderBudget` under TSan, `LatencyProfiler.ConcurrentReadersDoNotRaceWriters` under UBSan, `Performance.LargeFrameUnder100ms` under ASan/TSan/UBSan) sat undetected for weeks before PR #739 surfaced them. The fix was to keep format-check as an independent required check but stop making `build-and-test` depend on it; both now run in parallel and both independently block merge.

Track this as a class: **never let one CI gate hide another's signal by being a hard dependency**.

### `DRONE_UBSAN_BUILD` for GCC

`__has_feature(undefined_behavior_sanitizer)` only works on Clang. GCC defines `__SANITIZE_ADDRESS__` / `__SANITIZE_THREAD__` but has **no portable macro for UBSan**. To detect UBSan builds on the Ubuntu-default GCC used in CI, `CMakeLists.txt` defines `DRONE_UBSAN_BUILD=1` when `ENABLE_UBSAN=ON`. The helper in `tests/test_helpers.h` (`drone::test::is_sanitizer_build()`) layers three detection mechanisms: Clang `__has_feature`, GCC `__SANITIZE_*`, and `DRONE_UBSAN_BUILD`.

### `GTEST_SKIP()` for latency budgets, never for correctness

Some tests assert "this code path completes in under N microseconds". Sanitizer instrumentation (especially TSan) imposes 5–20× overhead, which defeats those budgets without invalidating the tested behaviour. The pattern is:

```cpp
TEST(LatencyProfiler, OverheadUnderBudget) {
    if (drone::test::is_sanitizer_build()) {
        GTEST_SKIP() << "Latency budget incompatible with sanitizer overhead — "
                        "non-sanitized CI build covers the timing assertion.";
    }
    // ... real test ...
}
```

**Correctness tests must never `GTEST_SKIP()` on sanitizer builds.** Only the timing assertion gets skipped; the same test logic runs in the non-sanitized CI build, which catches behavioural regressions there.

### `reader_ready` race-test pattern

When a race test wants to verify "writer and reader overlap in time", the naive design — start both threads and join — can lose the overlap under sanitizer overhead, because the reader gets scheduled after the writer has already finished. The fix is a `std::atomic<bool> reader_ready` flag: writers wait for the reader to enter its read loop **before** writing. This preserves the overlap intent regardless of scheduler noise. See `tests/test_latency_profiler.cpp::ConcurrentReadersDoNotRaceWriters` for the canonical pattern.

---

## Adding a New CI Job

1. Add a new job block in `ci.yml` after the existing jobs:
   ```yaml
   my-new-job:
     runs-on: ubuntu-24.04
     name: my-new-job
     steps:
     - name: Checkout
       uses: actions/checkout@v4
     # ... your steps ...
   ```

2. If it should block the build matrix, add `needs: my-new-job` to `build-and-test`.

3. If it should run after tests pass, add `needs: build-and-test` to your job.

4. Test the workflow syntax: push to a feature branch and check the Actions tab.

---

## Adding a New Matrix Leg

To add a new sanitizer combination:

1. Add a new entry to the `matrix.sanitizer` array:
   ```yaml
   sanitizer: [none, asan, tsan, ubsan, my_san]
   ```

2. Add a conditional block in the `Configure CMake` step for the new sanitizer flags.

3. Update the `Configure CMake` step if new CMake flags are needed.

4. Update this document with the new leg.

---

## Local Reproduction

### Automated: `deploy/run_ci_local.sh`

Run from a committed checkout on Ubuntu 24.04 with the C++ and Python test
dependencies installed. CI requires matching Zenoh C and C++ 1.7.2 components.
Use `CI_ZENOH_PREFIX` to point to a complete installation prefix if the host
uses a different Zenoh version. Nothing in the local driver fetches a Git
remote or installs packages.

```bash
bash deploy/run_ci_local.sh
bash deploy/run_ci_local.sh --quick
bash deploy/run_ci_local.sh --job TSAN
```

The quick run covers formatting, documentation lint and Release tests. The
full run adds ASan, TSan, UBSan, coverage, Python and PR checks, plus static
analysis and the safety audit. The coverage job includes advisory clang-tidy
and changed-line coverage. `--help` shows the available tags.

Set `CI_BUILD_ROOT` to override the default `build-ci` directory and
`CI_JOBS` to control parallelism. `CI_BASE` defaults to the locally available
`origin/main` reference. Set `CI_PYTHON` to a Python 3.12 interpreter with
the same dependencies as the hosted Python job if you use a virtual environment.
Install them with `python -m pip install '.[dev]' -r tools/gcs_client/requirements-qgc.txt`.
Generated evidence stays under `evidence/`.

GitHub configures the TSan host with `vm.mmap_rnd_bits=28`. Where necessary,
the local wrapper uses `setarch -R` for the TSan job without changing the
host's setting. If the host rejects that operation, the TSan job fails visibly.
