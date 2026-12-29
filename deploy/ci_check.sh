#!/usr/bin/env bash
# Execute one repository check from either the local driver or GitHub Actions.
set -euo pipefail

cd "$(dirname "${BASH_SOURCE[0]}")/.."
source deploy/lib_evidence.sh

base="${CI_BASE:-origin/main}"
parallel="${CI_JOBS:-$(nproc)}"
python="${CI_PYTHON:-python3.12}"
build_root="$(realpath -m "${CI_BUILD_ROOT:-build-ci}")"

check_base() {
    git merge-base HEAD "$base" >/dev/null
}

run_ctest() {
    local variant="$1"
    shift
    local evidence
    evidence="$(evidence_run_dir tests "ci-$variant")"
    ctest --test-dir "$build_root/$variant" --parallel "$parallel" \
        --output-on-failure --no-tests=error "$@" 2>&1 | tee "$evidence/ctest_$variant.log"
}

configure_and_build() {
    local variant="$1" type=Debug cxx_flags="-Wall -Wextra -Werror"
    local -a options=()
    case "$variant" in
        default) type=Release ;;
        asan) options+=(-DENABLE_ASAN=ON) ;;
        tsan) options+=(-DENABLE_TSAN=ON) ;;
        ubsan) options+=(-DENABLE_UBSAN=ON) ;;
        coverage)
            cxx_flags=""
            options+=(-DENABLE_COVERAGE=ON -DCMAKE_EXPORT_COMPILE_COMMANDS=ON) ;;
    esac
    if [[ -n "${CI_ZENOH_PREFIX:-}" ]]; then
        local prefix
        prefix="$(realpath -e "$CI_ZENOH_PREFIX")"
        [[ -f "$prefix/include/zenoh.hxx" && -f "$prefix/lib/cmake/zenohc/zenohcConfig.cmake" ]] || {
            echo "CI_ZENOH_PREFIX must contain the matching Zenoh C package and C++ headers" >&2
            return 1
        }
        cxx_flags+=" -isystem \"$prefix/include\""
        options+=("-Dzenohc_DIR=$prefix/lib/cmake/zenohc" "-DCMAKE_BUILD_RPATH=$prefix/lib")
    fi
    cmake -S . -B "$build_root/$variant" -DCMAKE_BUILD_TYPE="$type" \
        -DCMAKE_CXX_FLAGS="$cxx_flags" -DALLOW_INSECURE_ZENOH=ON -DCI_DEPENDENCY_PROFILE=ON \
        "${options[@]}"
    cmake --build "$build_root/$variant" --parallel "$parallel"
}

advisory() {
    "$@" || echo "::warning::Advisory check reported findings: $*"
}

coverage_delta() {
    "$python" deploy/coverage_delta.py --coverage "$build_root/coverage/coverage.info" --base "$base"
}

run_coverage() {
    local dir="$build_root/coverage" evidence summary percent
    local -a exclude=('/usr/*' '*/googletest/*' '*/gtest/*' '*/test/*' '*/tests/*' '*_test.cpp' '*_test.h')
    if [[ -n "${CI_ZENOH_PREFIX:-}" ]]; then
        exclude+=("$(realpath -e "$CI_ZENOH_PREFIX")/*")
    fi
    configure_and_build coverage
    advisory env CI_COMPILATION_DIR="$dir" bash deploy/run_clang_tidy.sh --changed "$base"
    lcov --zerocounters --directory "$dir"
    run_ctest coverage
    evidence="$(evidence_run_dir coverage ci-coverage)"
    lcov --capture --parallel "$parallel" --directory "$dir" --output-file "$dir/coverage-raw.info" \
        --ignore-errors mismatch,negative --rc lcov_branch_coverage=1
    lcov --remove "$dir/coverage-raw.info" "${exclude[@]}" --output-file "$dir/coverage.info" \
        --ignore-errors unused --rc lcov_branch_coverage=1
    cp "$dir/coverage.info" "$evidence/"
    lcov --list "$dir/coverage.info" --rc lcov_branch_coverage=1
    advisory coverage_delta
    summary="$(LC_ALL=C lcov --summary "$dir/coverage.info" 2>&1)"
    printf '%s\n' "$summary" > "$evidence/summary.txt"
    percent="$(sed -nE 's/^[[:space:]]*lines[.]+:[[:space:]]*([0-9]+([.][0-9]+)?)%.*$/\1/p' <<< "$summary")"
    if [[ ! "$percent" =~ ^[0-9]+([.][0-9]+)?$ ]]; then
        echo "Cannot read line coverage from $evidence/summary.txt" >&2
        return 1
    fi
    echo "Line coverage: $percent%"
    if ! LC_ALL=C awk -v percent="$percent" 'BEGIN { exit !(percent >= 70.0) }'; then
        echo "Line coverage is below 70%" >&2
        return 1
    fi
    genhtml "$dir/coverage.info" --output-directory "$evidence/html" \
        --title "Companion Stack Coverage" --rc lcov_branch_coverage=1
}

case "${1:-}" in
    FMT)
        find common process[1-7]_* tests tools \( -name '*.h' -o -name '*.cpp' \) -print0 \
            | xargs -0 clang-format-18 --dry-run --Werror
        ;;
    DOC) check_base; bash deploy/lint_docs_ssot.sh --changed "$base" ;;
    BUILD) configure_and_build default; run_ctest default ;;
    ASAN) configure_and_build asan; run_ctest asan ;;
    TSAN)
        configure_and_build tsan
        # These tests use external Zenoh, MAVSDK or model-library threads.
        run_ctest tsan -E 'Zenoh|Mavlink|Yolo|Liveliness|MessageBus|TopicResolver|ProcessContext|IpcRoundTrip|FaultCascade'
        ;;
    UBSAN) configure_and_build ubsan; run_ctest ubsan ;;
    COV) run_coverage ;;
    CPPCHECK)
        evidence="$(evidence_run_dir static-analysis ci-cppcheck)"
        bash deploy/run_cppcheck.sh 2>&1 | tee "$evidence/cppcheck.log" \
            || echo "::warning::cppcheck reported findings"
        ;;
    AUDIT) advisory bash deploy/safety_audit.sh ;;
    PYTHON)
        "$python" -m pytest tests/test_orchestrator/ tests/benchmark/ \
            tests/test_lib_check_contacts.py tests/test_lib_check_proximity.py \
            tests/test_lib_check_cosys_collisions.py \
            tests/test_scenario_recording_shutdown.py -v --tb=short
        ;;
    PR_SIZE|BOUNDARIES)
        check_base
        bash deploy/ci_pr_check.sh "$1" "$base" "${CI_HEAD_BRANCH:-$(git branch --show-current)}"
        ;;
    TIDY)
        advisory env CI_COMPILATION_DIR="$build_root/coverage" bash deploy/run_clang_tidy.sh --changed "$base"
        ;;
    COVDELTA) advisory coverage_delta ;;
    *) echo "Unknown CI check: ${1:-<missing>}" >&2; exit 2 ;;
esac
