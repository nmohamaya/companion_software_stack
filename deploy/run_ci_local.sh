#!/usr/bin/env bash
# Run the repository's shared CI checks locally with independent results.
set -euo pipefail

here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
matrix=(FMT DOC BUILD ASAN TSAN UBSAN COV CPPCHECK AUDIT PYTHON PR_SIZE BOUNDARIES)

case "$#:${1:-}" in
    0:) selected=("${matrix[@]}") ;;
    1:--quick|1:-q) selected=(FMT DOC BUILD) ;;
    2:--job|2:-j)
        case "$2" in
            FMT|DOC|BUILD|ASAN|TSAN|UBSAN|COV|CPPCHECK|AUDIT|PYTHON|PR_SIZE|BOUNDARIES|TIDY|COVDELTA)
                selected=("$2") ;;
            *) echo "Unknown CI check: $2" >&2; exit 2 ;;
        esac
        ;;
    1:--help|1:-h)
        echo "Usage: bash deploy/run_ci_local.sh [--quick | --job TAG]"
        echo "Full matrix: ${matrix[*]}"
        echo "Additional individual checks: TIDY COVDELTA"
        exit 0
        ;;
    *) echo "Use --help for supported arguments" >&2; exit 2 ;;
esac

failed=()
for job in "${selected[@]}"; do
    echo "=== $job ==="
    launcher=()
    if [[ "$job" == TSAN ]]; then
        random_bits="$(sysctl -n vm.mmap_rnd_bits 2>/dev/null || true)"
        if [[ ! "$random_bits" =~ ^[0-9]+$ ]] || (( random_bits > 28 )); then
            # Wrap compilation as well as CTest because GoogleTest discovery
            # executes instrumented binaries during the build.
            launcher=(setarch "$(uname -m)" -R)
        fi
    fi
    # Errexit stays active in a separate shell even though the driver checks
    # its status and continues with subsequent independent jobs.
    if "${launcher[@]}" bash "$here/ci_check.sh" "$job"; then
        echo "PASS $job"
    else
        failed+=("$job")
        echo "FAIL $job"
    fi
done
if (( ${#failed[@]} )); then
    echo "Failed jobs: ${failed[*]}" >&2
    exit 1
fi
echo "Passed jobs: ${selected[*]}"
