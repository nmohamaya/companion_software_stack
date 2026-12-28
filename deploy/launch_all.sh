#!/usr/bin/env bash
# deploy/launch_all.sh — Launch all 7 processes in correct order.
#
# Two modes:
#   --supervised   P7 (system_monitor) forks+execs P1–P6 internally.
#                  The script only manages one process.
#   (default)      The script launches all 7 processes directly (legacy).
#
# Usage: ./deploy/launch_all.sh [--supervised] [--config path] [--sim] [--log-level debug]
set -euo pipefail
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_DIR="$(dirname "$SCRIPT_DIR")"
BIN_DIR="${PROJECT_DIR}/build/bin"

if [[ ! -d "$BIN_DIR" ]]; then
    echo "ERROR: Build directory not found. Run deploy/build.sh first."
    exit 1
fi

# Check for --supervised and --config flags, collect extra args in an array
SUPERVISED=false
CONFIG_PATH=""
extra_args=()
while [[ $# -gt 0 ]]; do
    case "$1" in
        --supervised)  SUPERVISED=true ;;
        --config)
            CONFIG_PATH="${2:-}"
            if [[ -z "$CONFIG_PATH" ]]; then
                echo "ERROR: --config requires a path argument."
                exit 1
            fi
            if [[ ! -f "$CONFIG_PATH" ]]; then
                echo "ERROR: Config file not found: ${CONFIG_PATH}"
                exit 1
            fi
            extra_args+=("--config" "$CONFIG_PATH")
            shift  # consume the path
            ;;
        *)  extra_args+=("$1") ;;
    esac
    shift
done

LOG_DIR="${PROJECT_DIR}/drone_logs"

# Ensure system libstdc++ is used instead of Anaconda's older version
export LD_LIBRARY_PATH="/usr/lib/x86_64-linux-gnu${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"

mkdir -p "$LOG_DIR"
export DRONE_LOG_DIR="$LOG_DIR"

echo "══════════════════════════════════════════"
echo "  Drone Companion Stack — Launching"
echo "  Binaries : ${BIN_DIR}"
echo "  Logs     : ${LOG_DIR}"
echo "  Args     : ${extra_args[*]:-}"
[[ -n "$CONFIG_PATH" ]] && echo "  Config   : ${CONFIG_PATH}"
echo "══════════════════════════════════════════"

PIDS=()
RECORDER_PID=""
RECORDER_START_STATUS=0

stop_recorder() {
    if [[ -z "$RECORDER_PID" ]]; then
        return "$RECORDER_START_STATUS"
    fi

    kill -SIGTERM "$RECORDER_PID" 2>/dev/null || true
    for _ in {1..80}; do
        kill -0 "$RECORDER_PID" 2>/dev/null || break
        sleep 0.1
    done
    if kill -0 "$RECORDER_PID" 2>/dev/null; then
        echo "ERROR: Flight recorder shutdown timed out. Sending SIGKILL." >&2
        kill -SIGKILL "$RECORDER_PID" 2>/dev/null || true
        return 124
    fi

    local status=0
    wait "$RECORDER_PID" || status=$?
    if (( status != 0 )); then
        echo "ERROR: Flight recorder exited with status $status." >&2
    else
        echo "Flight recorder shut down successfully."
    fi
    return "$status"
}

cleanup() {
    local status="$1"
    trap '' INT TERM
    echo ""
    echo "Shutting down all processes..."
    for pid in "${PIDS[@]}"; do
        if kill -0 "$pid" 2>/dev/null; then
            kill -SIGINT "$pid" 2>/dev/null || true
        fi
    done
    # Wait for graceful shutdown
    sleep 2
    for pid in "${PIDS[@]}"; do
        if kill -0 "$pid" 2>/dev/null; then
            kill -SIGKILL "$pid" 2>/dev/null || true
        fi
    done
    stop_recorder || status=$?
    echo "All processes stopped."
    exit "$status"
}
trap 'cleanup "$?"' EXIT
trap 'exit 0' INT TERM

RECORDER_CONFIG="${CONFIG_PATH:-${PROJECT_DIR}/config/default.json}"
if python3 -c 'import json, sys; sys.exit(json.load(open(sys.argv[1])).get("recorder", {}).get("enabled") is not True)' \
    "$RECORDER_CONFIG" 2>/dev/null; then
    if [[ -x "${BIN_DIR}/flight_recorder" ]]; then
        "${BIN_DIR}/flight_recorder" "${extra_args[@]}" --config "$RECORDER_CONFIG" &
        RECORDER_PID=$!
    else
        echo "ERROR: Flight recording requested but flight_recorder is not built." >&2
        RECORDER_START_STATUS=1
    fi
fi

# ═══════════════════════════════════════════════════════════
# Supervised mode: P7 fork+execs P1–P6 internally
# ═══════════════════════════════════════════════════════════
if [[ "$SUPERVISED" == "true" ]]; then
    echo "  Mode     : SUPERVISED (P7 manages P1–P6)"
    echo "══════════════════════════════════════════"
    echo ""
    echo "Starting system_monitor in supervisor mode..."
    "${BIN_DIR}/system_monitor" --supervised "${extra_args[@]}" &
    PIDS+=($!)
    echo "system_monitor PID: ${PIDS[0]}"

    # Health check: wait for SHM health segment to appear (up to 10s)
    echo -n "Waiting for health segment..."
    HEALTH_READY=false
    for _ in $(seq 1 20); do
        if [[ -f /dev/shm/system_health ]]; then
            HEALTH_READY=true
            break
        fi
        echo -n "."
        sleep 0.5
    done
    if [[ "$HEALTH_READY" == "true" ]]; then
        echo -e " ready!"
    else
        echo -e " timeout (health segment not found — supervisor may still be starting)"
    fi

    echo "Press Ctrl+C to stop the stack."
    echo ""
    wait "${PIDS[0]}" 2>/dev/null || true
    echo "system_monitor exited."
    exit 0
fi

# ═══════════════════════════════════════════════════════════
# Legacy mode: script launches all 7 processes directly
# ═══════════════════════════════════════════════════════════
echo "  Mode     : LEGACY (script manages all 7 processes)"
echo "══════════════════════════════════════════"

# Launch order matches dependency graph:

echo "[1/7] Starting system_monitor..."
"${BIN_DIR}/system_monitor" "${extra_args[@]}" &
PIDS+=($!)
sleep 0.5

echo "[2/7] Starting video_capture..."
"${BIN_DIR}/video_capture" "${extra_args[@]}" &
PIDS+=($!)
sleep 0.5

echo "[3/7] Starting comms..."
"${BIN_DIR}/comms" "${extra_args[@]}" &
PIDS+=($!)
sleep 0.5

echo "[4/7] Starting perception..."
"${BIN_DIR}/perception" "${extra_args[@]}" &
PIDS+=($!)
sleep 0.5

echo "[5/7] Starting slam_vio_nav..."
"${BIN_DIR}/slam_vio_nav" "${extra_args[@]}" &
PIDS+=($!)
sleep 0.5

echo "[6/7] Starting mission_planner..."
"${BIN_DIR}/mission_planner" "${extra_args[@]}" &
PIDS+=($!)
sleep 0.5

echo "[7/7] Starting payload_manager..."
"${BIN_DIR}/payload_manager" "${extra_args[@]}" &
PIDS+=($!)

echo ""
echo "All 7 processes launched."
echo "PIDs: ${PIDS[*]}"
echo "Press Ctrl+C to stop all processes."
echo ""

# Wait for any process to exit
wait -n "${PIDS[@]}" 2>/dev/null || true
echo "A process exited — shutting down stack."
