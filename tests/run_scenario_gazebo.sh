#!/usr/bin/env bash
# tests/run_scenario_gazebo.sh
# ═══════════════════════════════════════════════════════════════
# Tier 2 Gazebo SITL Scenario Runner
#
# Launches PX4 SITL + Gazebo + companion stack, injects faults,
# and verifies pass criteria against real MAVLink + Gazebo sensors.
#
# Usage:
#   ./tests/run_scenario_gazebo.sh <scenario_json>
#   ./tests/run_scenario_gazebo.sh config/scenarios/01_nominal_mission.json
#   ./tests/run_scenario_gazebo.sh --list
#   ./tests/run_scenario_gazebo.sh --all
#   ./tests/run_scenario_gazebo.sh --all --gui       # with Gazebo 3D window
#
# Options:
#   --base-config <path>    Base config (default: config/gazebo_sitl.json)
#   --log-dir <path>        Log output directory (default: drone_logs/scenarios_gazebo)
#   --timeout <seconds>     Override scenario timeout
#   --dry-run               Parse scenario, show plan, don't execute
#   --verbose               Extra verbose output
#   --gui                   Launch Gazebo GUI (3D visualisation)
#   --json-logs             Enable structured JSON log output
#   --ipc <shm|zenoh>       Override IPC backend (default: from base config)
#
# Environment variables:
#   PX4_DIR                 Path to PX4-Autopilot (default: ~/PX4-Autopilot)
#   GZ_WORLD                Path to world SDF (default: sim/worlds/test_world.sdf)
#
# Exit codes:
#   0  All checks passed
#   1  One or more checks failed
#   2  Setup / launch failure
# ═══════════════════════════════════════════════════════════════
set -uo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_DIR="$(dirname "$SCRIPT_DIR")"
source "${SCRIPT_DIR}/lib_scenario_logging.sh"
BIN_DIR="${PROJECT_DIR}/build/bin"
SCENARIOS_DIR="${PROJECT_DIR}/config/scenarios"
DEPLOY_DIR="${PROJECT_DIR}/deploy"
FAULT_INJECTOR="${BIN_DIR}/fault_injector"
DEFAULT_BASE_CONFIG="${PROJECT_DIR}/config/gazebo_sitl.json"
DEFAULT_LOG_DIR="${PROJECT_DIR}/drone_logs/scenarios_gazebo"

# ── PX4 / Gazebo paths ───────────────────────────────────────
PX4_DIR="${PX4_DIR:-${HOME}/PX4-Autopilot}"
GZ_WORLD="${GZ_WORLD:-${PROJECT_DIR}/sim/worlds/test_world.sdf}"

# ── Colours ───────────────────────────────────────────────────
RED='\033[0;31m'
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
CYAN='\033[0;36m'
BOLD='\033[1m'
NC='\033[0m'

# ── State ─────────────────────────────────────────────────────
PASS=0
FAIL=0
TOTAL=0
LAUNCHER_PID=""
SCENARIO_NAME=""
# Issue #740 Layer 3 — Gate 1 (contact sensor) state.
CONTACT_CAPTURE_PID=""
CONTACT_CAPTURE_LOG=""
# Issue #796 — proximity collision gate (ground-truth odometry) state.
POSE_CAPTURE_PID=""
POSE_CAPTURE_LOG=""
WORLD_NAME=""

# ── Parse args ────────────────────────────────────────────────
SCENARIO_FILE=""
BASE_CONFIG="$DEFAULT_BASE_CONFIG"
LOG_DIR="$DEFAULT_LOG_DIR"
TIMEOUT_OVERRIDE=""
DRY_RUN=false
VERBOSE=false
RUN_ALL=false
LIST_ONLY=false
GUI_FLAG=""
JSON_LOGS=""
IPC_BACKEND=""

while [[ $# -gt 0 ]]; do
    case "$1" in
        --list)         LIST_ONLY=true ;;
        --all)          RUN_ALL=true ;;
        --base-config)  BASE_CONFIG="$2"; shift ;;
        --log-dir)      LOG_DIR="$2"; shift ;;
        --timeout)      TIMEOUT_OVERRIDE="$2"; shift ;;
        --dry-run)      DRY_RUN=true ;;
        --verbose)      VERBOSE=true ;;
        --gui)          GUI_FLAG="--gui" ;;
        --json-logs)    JSON_LOGS="--json-logs" ;;
        --ipc)
            IPC_BACKEND="$2"
            if [[ "$IPC_BACKEND" != "shm" && "$IPC_BACKEND" != "zenoh" ]]; then
                echo -e "${RED}ERROR: --ipc must be 'shm' or 'zenoh'${NC}"
                exit 2
            fi
            shift ;;
        -h|--help)
            echo "Usage: $0 <scenario_json> [options]"
            echo "       $0 --list"
            echo "       $0 --all [--gui]"
            echo ""
            echo "Options:"
            echo "  --base-config <path>  Base config (default: config/gazebo_sitl.json)"
            echo "  --log-dir <path>      Log directory (default: drone_logs/scenarios_gazebo)"
            echo "  --timeout <seconds>   Override scenario timeout"
            echo "  --dry-run             Parse and show plan only"
            echo "  --verbose             Extra output"
            echo "  --gui                 Launch Gazebo 3D GUI"
            echo "  --json-logs           Enable structured JSON log output"
            echo "  --ipc <shm|zenoh>     Override IPC transport backend"
            echo "  --list                List available scenarios"
            echo "  --all                 Run all Tier 2 scenarios"
            exit 0
            ;;
        *)
            if [[ -z "$SCENARIO_FILE" ]]; then
                SCENARIO_FILE="$1"
            else
                echo -e "${RED}ERROR: Unknown argument: $1${NC}"
                exit 2
            fi
            ;;
    esac
    shift
done

# ── Helpers ───────────────────────────────────────────────────

# JSON query helper (uses python3 since jq may not be installed)
# Variables are passed via sys.argv to avoid shell injection into Python code.
# Optional 3rd argument is the default value returned when the key is absent
# (or any intermediate key in the dotted path is missing).  Without it, an
# absent key returns the empty string — preserved for backwards compatibility
# with existing call sites that test for `-n "$val"`.
json_get() {
    local file="$1"
    local query="$2"
    local default="${3-}"
    python3 - "$file" "$query" "$default" <<'PYEOF'
import json, sys
with open(sys.argv[1]) as f:
    data = json.load(f)
keys = sys.argv[2].split('.')
default = sys.argv[3]
val = data
found = True
for k in keys:
    if isinstance(val, dict) and k in val:
        val = val[k]
    else:
        found = False
        break
if not found:
    print(default)
elif isinstance(val, bool):
    # PR #776 review fix (Copilot): JSON booleans must print as `true`/`false`,
    # not Python's `True`/`False`.  Without this, bash callers comparing
    # `"$val" == "true"` always evaluate false even when the JSON value is
    # `true` — silently disabling boolean-gated features (e.g., the #744
    # contact-sensor gate at line ~660 of this script — every scenario run
    # had the gate inactive pre-fix).
    print('true' if val else 'false')
elif isinstance(val, (dict, list)):
    print(json.dumps(val))
else:
    print(val)
PYEOF
}

json_get_array() {
    local file="$1"
    local query="$2"
    python3 - "$file" "$query" <<'PYEOF'
import json, sys
with open(sys.argv[1]) as f:
    data = json.load(f)
keys = sys.argv[2].split('.')
val = data
for k in keys:
    if isinstance(val, dict) and k in val:
        val = val[k]
    else:
        val = []
        break
if isinstance(val, list):
    for item in val:
        if isinstance(item, dict):
            print(json.dumps(item))
        else:
            print(item)
PYEOF
}

# Merge scenario config_overrides into base config
merge_configs() {
    local base="$1"
    local scenario="$2"
    local output="$3"
    python3 - "$base" "$scenario" "$output" <<'PYEOF'
import json, sys

def deep_merge(base, override):
    result = base.copy()
    for key, value in override.items():
        if key in result and isinstance(result[key], dict) and isinstance(value, dict):
            result[key] = deep_merge(result[key], value)
        else:
            result[key] = value
    return result

with open(sys.argv[1]) as f:
    base_cfg = json.load(f)
with open(sys.argv[2]) as f:
    scenario_cfg = json.load(f)

overrides = scenario_cfg.get('config_overrides', {})
merged = deep_merge(base_cfg, overrides)

with open(sys.argv[3], 'w') as f:
    json.dump(merged, f, indent=4)
PYEOF
}

check() {
    local desc="$1"
    local result="$2"
    TOTAL=$((TOTAL + 1))
    if [[ "$result" -eq 0 ]]; then
        echo -e "  ${GREEN}✓${NC} ${desc}"
        PASS=$((PASS + 1))
    else
        echo -e "  ${RED}✗${NC} ${desc}"
        FAIL=$((FAIL + 1))
    fi
}

# ── Prerequisite checks ──────────────────────────────────────
check_prerequisites() {
    local ok=true
    PX4_BIN="${PX4_DIR}/build/px4_sitl_default/bin/px4"
    # Dry runs merge and validate inputs without starting the stack.
    if [[ "$DRY_RUN" == "false" ]]; then
        if [[ ! -x "$PX4_BIN" ]]; then
            echo -e "${RED}ERROR: PX4 SITL binary not found at ${PX4_BIN}${NC}"
            echo -e "${RED}       Build PX4: cd ${PX4_DIR} && make px4_sitl_default${NC}"
            ok=false
        fi
        if ! command -v gz &>/dev/null; then
            echo -e "${RED}ERROR: 'gz' command not found — install Gazebo Harmonic${NC}"
            ok=false
        fi
        if [[ ! -d "$BIN_DIR" ]]; then
            echo -e "${RED}ERROR: Build directory not found. Build the project first.${NC}"
            ok=false
        fi
    fi
    if [[ ! -f "$GZ_WORLD" ]]; then
        echo -e "${RED}ERROR: World file not found: ${GZ_WORLD}${NC}"
        ok=false
    fi
    if [[ ! -f "$BASE_CONFIG" ]]; then
        echo -e "${RED}ERROR: Base config not found: ${BASE_CONFIG}${NC}"
        ok=false
    fi
    [[ "$ok" == "false" ]] && exit 2
}

# ── List scenarios ────────────────────────────────────────────
list_scenarios() {
    echo -e "${BOLD}Available Scenarios (Tier 2 — Gazebo SITL):${NC}"
    echo ""
    printf "%-4s %-30s %-6s %s\n" "#" "Name" "Tier" "Description"
    echo "───────────────────────────────────────────────────────────────────────────────────"
    for f in "${SCENARIOS_DIR}"/[0-9]*.json; do
        [[ -f "$f" ]] || continue
        local name tier desc
        name=$(json_get "$f" "scenario.name")
        tier=$(json_get "$f" "scenario.tier")
        desc=$(json_get "$f" "scenario.description")
        local num
        num=$(basename "$f" | cut -d_ -f1)
        if [[ ${#desc} -gt 50 ]]; then
            desc="${desc:0:47}..."
        fi
        printf "%-4s %-30s %-6s %s\n" "$num" "$name" "$tier" "$desc"
    done
    echo ""
    echo "All scenarios run in Gazebo SITL mode (PX4 + MAVLink + Gazebo sensors)."
    echo ""
}

if [[ "$LIST_ONLY" == "true" ]]; then
    list_scenarios
    exit 0
fi

# ── Validate inputs ──────────────────────────────────────────
if [[ "$RUN_ALL" == "false" && -z "$SCENARIO_FILE" ]]; then
    echo -e "${RED}ERROR: Specify a scenario file or --all / --list${NC}"
    echo "Usage: $0 <scenario_json> [options]"
    exit 2
fi

check_prerequisites

# ── Run all scenarios ─────────────────────────────────────────
if [[ "$RUN_ALL" == "true" ]]; then
    echo -e "${BOLD}════════════════════════════════════════════════════${NC}"
    echo -e "${BOLD}  Gazebo SITL Scenario Runner — All Scenarios${NC}"
    echo -e "  PX4    : ${PX4_DIR}"
    echo -e "  World  : ${GZ_WORLD}"
    echo -e "  Config : ${BASE_CONFIG}"
    echo -e "${BOLD}════════════════════════════════════════════════════${NC}"
    echo ""

    TOTAL_SCENARIOS=0
    PASSED_SCENARIOS=0
    FAILED_SCENARIOS=0

    for f in "${SCENARIOS_DIR}"/[0-9]*.json; do
        [[ -f "$f" ]] || continue

        TOTAL_SCENARIOS=$((TOTAL_SCENARIOS + 1))
        scenario_name=$(json_get "$f" "scenario.name")
        echo -e "${CYAN}━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━${NC}"
        echo -e "${BOLD}  Running: ${scenario_name}${NC}"
        echo -e "${CYAN}━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━${NC}"

        args=("$f" --base-config "$BASE_CONFIG" --log-dir "$LOG_DIR")
        [[ -n "$TIMEOUT_OVERRIDE" ]] && args+=(--timeout "$TIMEOUT_OVERRIDE")
        [[ -n "$IPC_BACKEND" ]] && args+=(--ipc "$IPC_BACKEND")
        [[ -n "$GUI_FLAG" ]] && args+=("$GUI_FLAG")
        [[ -n "$JSON_LOGS" ]] && args+=(--json-logs)
        [[ "$DRY_RUN" == "true" ]] && args+=(--dry-run)
        [[ "$VERBOSE" == "true" ]] && args+=(--verbose)

        if "$0" "${args[@]}"; then
            PASSED_SCENARIOS=$((PASSED_SCENARIOS + 1))
        else
            FAILED_SCENARIOS=$((FAILED_SCENARIOS + 1))
        fi
        echo ""
    done

    echo -e "${BOLD}════════════════════════════════════════════════════${NC}"
    echo -e "  ${BOLD}Summary:${NC} ${PASSED_SCENARIOS}/${TOTAL_SCENARIOS} scenarios passed"
    if [[ $FAILED_SCENARIOS -gt 0 ]]; then
        echo -e "  ${RED}${FAILED_SCENARIOS} scenario(s) FAILED${NC}"
    else
        echo -e "  ${GREEN}ALL SCENARIOS PASSED${NC}"
    fi
    echo -e "${BOLD}════════════════════════════════════════════════════${NC}"
    [[ $FAILED_SCENARIOS -eq 0 ]] && exit 0 || exit 1
fi

# ═══════════════════════════════════════════════════════════════
# Single scenario execution
# ═══════════════════════════════════════════════════════════════

if [[ ! -f "$SCENARIO_FILE" ]]; then
    if [[ -f "${SCENARIOS_DIR}/${SCENARIO_FILE}" ]]; then
        SCENARIO_FILE="${SCENARIOS_DIR}/${SCENARIO_FILE}"
    else
        echo -e "${RED}ERROR: Scenario file not found: ${SCENARIO_FILE}${NC}"
        exit 2
    fi
fi

# Extract scenario metadata
SCENARIO_NAME=$(json_get "$SCENARIO_FILE" "scenario.name")
SCENARIO_DESC=$(json_get "$SCENARIO_FILE" "scenario.description")
SCENARIO_TIER=$(json_get "$SCENARIO_FILE" "scenario.tier")
SCENARIO_TIMEOUT=$(json_get "$SCENARIO_FILE" "scenario.timeout_s")

[[ -n "$TIMEOUT_OVERRIDE" ]] && SCENARIO_TIMEOUT="$TIMEOUT_OVERRIDE"

# Gazebo scenarios need longer timeouts (PX4 boot + takeoff = ~20s)
# Enforce a minimum of 120s unless explicitly overridden
if [[ -z "$TIMEOUT_OVERRIDE" ]] && [[ -n "$SCENARIO_TIMEOUT" ]] && [[ "$SCENARIO_TIMEOUT" -lt 120 ]] 2>/dev/null; then
    echo -e "  ${YELLOW}Bumping timeout from ${SCENARIO_TIMEOUT}s to 120s (Gazebo minimum)${NC}"
    SCENARIO_TIMEOUT=120
fi

# Sanitize SCENARIO_NAME
SCENARIO_NAME_SAFE=$(echo "$SCENARIO_NAME" | tr -cd 'A-Za-z0-9_-')
if [[ "$SCENARIO_NAME_SAFE" != "$SCENARIO_NAME" ]]; then
    echo -e "${YELLOW}WARNING: Scenario name sanitized: '${SCENARIO_NAME}' → '${SCENARIO_NAME_SAFE}'${NC}"
    SCENARIO_NAME="$SCENARIO_NAME_SAFE"
fi
if [[ -z "$SCENARIO_NAME" ]]; then
    echo -e "${RED}ERROR: Scenario name is empty after sanitization${NC}"
    exit 2
fi

RUN_START_EPOCH=$(date +%s)
SCENARIO_LOG_DIR=$(create_run_dir "$LOG_DIR" "$SCENARIO_NAME")

echo ""
echo -e "${BOLD}════════════════════════════════════════════════════${NC}"
echo -e "  ${BOLD}Scenario: ${SCENARIO_NAME}  (Gazebo SITL)${NC}"
echo -e "  ${SCENARIO_DESC}"
echo -e "  Tier     : ${SCENARIO_TIER}"
echo -e "  Timeout  : ${SCENARIO_TIMEOUT}s"
echo -e "  PX4      : ${PX4_DIR}"
echo -e "  World    : $(basename "$GZ_WORLD")"
echo -e "  GUI      : ${GUI_FLAG:-off}"
echo -e "  Logs     : ${SCENARIO_LOG_DIR}"
echo -e "${BOLD}════════════════════════════════════════════════════${NC}"

# ── Merge configs ─────────────────────────────────────────────
MERGED_CONFIG="${SCENARIO_LOG_DIR}/merged_config.json"
echo ""
echo "Phase 1: Merging configs..."
merge_configs "$BASE_CONFIG" "$SCENARIO_FILE" "$MERGED_CONFIG"

# Apply --ipc override
if [[ -n "$IPC_BACKEND" ]]; then
    python3 - "$MERGED_CONFIG" "$IPC_BACKEND" <<'PYEOF'
import json, sys
with open(sys.argv[1]) as f:
    cfg = json.load(f)
cfg['ipc_backend'] = sys.argv[2]
with open(sys.argv[1], 'w') as f:
    json.dump(cfg, f, indent=4)
PYEOF
fi
echo -e "  ${GREEN}✓${NC} Config merged → ${MERGED_CONFIG} (ipc=${IPC_BACKEND:-default})"

# Resolve effective IPC backend
EFFECTIVE_IPC="${IPC_BACKEND}"
if [[ -z "$EFFECTIVE_IPC" ]]; then
    EFFECTIVE_IPC=$(python3 -c "import json,sys; print(json.load(open(sys.argv[1])).get('ipc_backend','shm'))" "$MERGED_CONFIG" 2>/dev/null || echo "shm")
fi

# ── Preflight: every model_path in the merged config must exist (Issue #625) ──
# Implementation lives in lib_scenario_logging.sh — shared with the cosys runner.
# See preflight_model_paths() for the path-traversal + json-parse hardening
# (PR #628 review-security P3, review-code-quality P2).
# Three exit-code branches (mirroring run_scenario_cosys.sh — previously this
# runner only checked stdout-empty, so a parse error with rc=2 was silently
# treated as success.  Aligned with cosys runner via #729 Copilot review):
#   0 — clean: no missing files, no path-traversal
#   1 — missing files OR path-traversal entries (stdout lists them)
#   2 — JSON parse error (stderr already printed by preflight_model_paths)
MISSING_MODELS=$(preflight_model_paths "$MERGED_CONFIG" "$PROJECT_DIR")
PREFLIGHT_RC=$?
if [[ $PREFLIGHT_RC -eq 2 ]]; then
    echo -e "  ${RED}✗ Preflight failed: scenario config could not be parsed${NC}" >&2
    SCENARIO_LOG_DIR=$(abort_run_dir "$SCENARIO_LOG_DIR")
    exit 1
fi
if [[ $PREFLIGHT_RC -ne 0 ]]; then
    echo -e "  ${RED}✗ Preflight failed: missing model file(s) or path-traversal entry referenced by scenario config${NC}" >&2
    echo "" >&2
    echo "$MISSING_MODELS" | while IFS=$'\t' read -r key path; do
        echo "    config key:  $key" >&2
        echo "    expected at: $path" >&2
        case "$path" in
            *escapes\ project\ root*)
                echo "    → SECURITY: model path resolves outside project tree — refusing" >&2 ;;
            *yolov8n*)             echo "    → run: bash models/download_yolov8n.sh"          >&2 ;;
            *yolov8s*)             echo "    → run: bash models/download_yolov8n.sh # use 'n' variant" >&2 ;;
            *yolov8*visdrone*)     echo "    → run: bash models/download_yolov8n_visdrone.sh"  >&2 ;;
            *fastsam*)             echo "    → run: bash models/download_fastsam.sh"           >&2 ;;
            *depth_anything_v2*)   echo "    → run: bash models/download_depth_anything_v2.sh" >&2 ;;
            *)                     echo "    → no known download script; check models/ for the matching .sh" >&2 ;;
        esac
        echo "" >&2
    done
    echo -e "  ${YELLOW}Tip:${NC} models/ is gitignored — every fresh checkout needs the download scripts run." >&2
    echo "" >&2
    SCENARIO_LOG_DIR=$(abort_run_dir "$SCENARIO_LOG_DIR")
    exit 1
fi
echo -e "  ${GREEN}✓${NC} Preflight: all referenced model files present"

# ── Dry run ───────────────────────────────────────────────────
if [[ "$DRY_RUN" == "true" ]]; then
    echo ""
    echo -e "${YELLOW}DRY RUN — showing execution plan:${NC}"
    echo ""
    echo "Base config    : ${BASE_CONFIG}"
    echo "Scenario file  : ${SCENARIO_FILE}"
    echo "Merged config  : ${MERGED_CONFIG}"
    echo "Launcher       : deploy/launch_gazebo.sh"
    echo "PX4 model      : x500_companion"
    echo ""
    echo "Fault injection sequence:"
    json_get_array "$SCENARIO_FILE" "fault_sequence.steps" | while read -r step; do
        action=$(echo "$step" | python3 -c "import json,sys; d=json.load(sys.stdin); print(d.get('action',''))" 2>/dev/null)
        delay=$(echo "$step" | python3 -c "import json,sys; d=json.load(sys.stdin); print(d.get('delay_s',0))" 2>/dev/null)
        comment=$(echo "$step" | python3 -c "import json,sys; d=json.load(sys.stdin); print(d.get('_comment',''))" 2>/dev/null)
        echo "  +${delay}s → ${action}: ${comment}"
    done
    echo ""
    echo "Pass criteria:"
    json_get_array "$SCENARIO_FILE" "pass_criteria.log_contains" | while read -r item; do
        echo "  log MUST contain: ${item}"
    done
    json_get_array "$SCENARIO_FILE" "pass_criteria.log_must_not_contain" | while read -r item; do
        echo "  log must NOT contain: ${item}"
    done
    echo ""
    echo -e "${YELLOW}DRY RUN complete — no processes were launched.${NC}"
    exit 0
fi

# Ensure system libstdc++ is used (arch-conditional for cross-platform support)
SYS_ARCH=$(dpkg --print-architecture 2>/dev/null || uname -m)
case "$SYS_ARCH" in
    amd64|x86_64)  SYS_LIB_DIR="/usr/lib/x86_64-linux-gnu" ;;
    arm64|aarch64) SYS_LIB_DIR="/usr/lib/aarch64-linux-gnu" ;;
    *)             SYS_LIB_DIR="" ;;
esac
if [[ -n "$SYS_LIB_DIR" ]]; then
    export LD_LIBRARY_PATH="${SYS_LIB_DIR}${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
fi

# ── Launch PX4 + Gazebo + companion stack ─────────────────────
echo ""
echo "Phase 2: Launching PX4 SITL + Gazebo + companion stack..."

# Clean stale SHM
rm -f /dev/shm/drone_* /dev/shm/detected_objects /dev/shm/slam_pose \
      /dev/shm/mission_status /dev/shm/trajectory_cmd /dev/shm/payload_commands \
      /dev/shm/fc_state /dev/shm/gcs_commands /dev/shm/payload_status \
      /dev/shm/system_health /dev/shm/fc_commands /dev/shm/mission_upload \
      /dev/shm/fault_overrides 2>/dev/null || true

# Kill any leftover PX4/Gazebo processes from a previous run
pkill -9 -f "gz sim" 2>/dev/null || true
pkill -9 -f "ruby.*gz" 2>/dev/null || true
# Only kill PX4 process if it's our SITL instance (not system services)
pkill -9 -f "px4.*sitl" 2>/dev/null || true
# Issue #719 — PX4 leaves `/tmp/px4-sock-N` UNIX domain sockets when SIGKILLed
# (no destructor runs).  The next PX4 boot detects the socket as a running
# instance and exits with return code 2.  Remove pre-flight; wildcard covers
# all multi-vehicle SITL instance IDs.
rm -f /tmp/px4-sock-* 2>/dev/null || true
# Issue #708 — also kill any leftover companion binaries from prior runs.
# Without this loop, a stale `comms` process holding UDP 14540 (or any
# other Zenoh-publishing companion left behind by a crashed/aborted run)
# silently corrupts the new run with `BindError` or stale-publisher races.
# The post-run cleanup_scenario() trap below covers normal exit paths, but
# this pre-cleanup is the catch-all for orphaned processes from sessions
# that died without firing their trap (e.g. terminal closed, parent shell
# SIGKILLed, OOM kill).
for _bin in video_capture perception slam_vio_nav mission_planner \
            comms payload_manager system_monitor; do
    pkill -9 -f "build/bin/$_bin" 2>/dev/null || true
done
sleep 1

cleanup_scenario() {
    echo ""
    echo "Cleaning up Gazebo scenario..."
    # If run directory still has _RUNNING suffix, rename to _ABORTED
    if [[ -n "${SCENARIO_LOG_DIR:-}" && "$SCENARIO_LOG_DIR" == *_RUNNING ]]; then
        SCENARIO_LOG_DIR=$(abort_run_dir "$SCENARIO_LOG_DIR")
    fi
    if [[ -n "$LAUNCHER_PID" ]] && kill -0 "$LAUNCHER_PID" 2>/dev/null; then
        kill -SIGINT "$LAUNCHER_PID" 2>/dev/null || true
        sleep 3
        if kill -0 "$LAUNCHER_PID" 2>/dev/null; then
            kill -SIGKILL "$LAUNCHER_PID" 2>/dev/null || true
        fi
    fi
    # Send SIGTERM to companion processes, PX4, and Gazebo
    pkill -f "build/bin/video_capture" 2>/dev/null || true
    pkill -f "build/bin/perception" 2>/dev/null || true
    pkill -f "build/bin/slam_vio_nav" 2>/dev/null || true
    pkill -f "build/bin/mission_planner" 2>/dev/null || true
    pkill -f "build/bin/comms" 2>/dev/null || true
    pkill -f "build/bin/payload_manager" 2>/dev/null || true
    pkill -f "build/bin/system_monitor" 2>/dev/null || true
    pkill -f "gz sim" 2>/dev/null || true
    pkill -f "ruby.*gz" 2>/dev/null || true
    pkill -f "px4.*sitl" 2>/dev/null || true
    # Issue #740 Layer 3 — stop the contact-sensor capture if it was started.
    # `gz topic -e` doesn't exit cleanly on SIGTERM in some gz-transport
    # versions, so we follow up with SIGKILL after a brief grace period.
    if [[ -n "$CONTACT_CAPTURE_PID" ]] && kill -0 "$CONTACT_CAPTURE_PID" 2>/dev/null; then
        kill -SIGTERM "$CONTACT_CAPTURE_PID" 2>/dev/null || true
        sleep 1
        kill -SIGKILL "$CONTACT_CAPTURE_PID" 2>/dev/null || true
    fi
    # Issue #796 — stop the odometry capture for the proximity gate.
    if [[ -n "$POSE_CAPTURE_PID" ]] && kill -0 "$POSE_CAPTURE_PID" 2>/dev/null; then
        kill -SIGTERM "$POSE_CAPTURE_PID" 2>/dev/null || true
        sleep 1
        kill -SIGKILL "$POSE_CAPTURE_PID" 2>/dev/null || true
    fi
    sleep 2
    # Force kill any stragglers that ignored SIGTERM
    pkill -9 -f "build/bin/video_capture" 2>/dev/null || true
    pkill -9 -f "build/bin/perception" 2>/dev/null || true
    pkill -9 -f "build/bin/slam_vio_nav" 2>/dev/null || true
    pkill -9 -f "build/bin/mission_planner" 2>/dev/null || true
    pkill -9 -f "build/bin/comms" 2>/dev/null || true
    pkill -9 -f "build/bin/payload_manager" 2>/dev/null || true
    pkill -9 -f "build/bin/system_monitor" 2>/dev/null || true
    pkill -9 -f "gz sim" 2>/dev/null || true
    pkill -9 -f "px4.*sitl" 2>/dev/null || true
    wait "$LAUNCHER_PID" 2>/dev/null || true
    # Wait until UDP port 14540 is fully released (prevents stale-socket race)
    for _pw in $(seq 1 30); do
        if ! ss -ulnp 2>/dev/null | grep -q ":14540"; then
            break
        fi
        sleep 0.5
    done
    # Clean SHM
    rm -f /dev/shm/drone_* /dev/shm/detected_objects /dev/shm/slam_pose \
          /dev/shm/mission_status /dev/shm/trajectory_cmd /dev/shm/payload_commands \
          /dev/shm/fc_state /dev/shm/gcs_commands /dev/shm/payload_status \
          /dev/shm/system_health /dev/shm/fc_commands /dev/shm/mission_upload \
          /dev/shm/fault_overrides 2>/dev/null || true
    # Issue #719 — PX4 leaves /tmp/px4-sock-N when SIGKILLed (no destructor
    # runs).  Without this cleanup, the next PX4 boot detects the socket as
    # a running instance and exits with return code 2.
    rm -f /tmp/px4-sock-* 2>/dev/null || true
}
trap cleanup_scenario EXIT INT TERM

# Launch via launch_gazebo.sh with merged config
LOG_DIR="$SCENARIO_LOG_DIR" \
CONFIG_FILE="$MERGED_CONFIG" \
PX4_DIR="$PX4_DIR" \
GZ_WORLD="$GZ_WORLD" \
    "${DEPLOY_DIR}/launch_gazebo.sh" $GUI_FLAG $JSON_LOGS \
    > "${SCENARIO_LOG_DIR}/launcher.log" 2>&1 &
LAUNCHER_PID=$!

echo -e "  Launcher PID: ${LAUNCHER_PID}"

# Wait for PX4 MAVLink + companion stack startup
echo -n "  Waiting for PX4 + stack startup"
STARTUP_OK=false
for _ in $(seq 1 60); do
    if ! kill -0 "$LAUNCHER_PID" 2>/dev/null; then
        echo ""
        echo -e "  ${RED}Launcher exited prematurely${NC}"
        break
    fi
    # Check if all 7 companion processes are running
    if pgrep -f "build/bin/mission_planner" > /dev/null 2>&1 && \
       pgrep -f "build/bin/comms" > /dev/null 2>&1 && \
       pgrep -f "build/bin/system_monitor" > /dev/null 2>&1; then
        STARTUP_OK=true
        break
    fi
    echo -n "."
    sleep 1
done
echo ""

if [[ "$STARTUP_OK" == "true" ]]; then
    check "PX4 + Gazebo + Stack started" 0
    # Extra settle time for PX4 to fully boot and start publishing telemetry
    echo -e "  ${CYAN}Settling (5s) — waiting for MAVLink telemetry...${NC}"
    sleep 5

    # ── Issue #740 Layer 3 Gate 1 — start contact-sensor capture ──
    # Scenario flight-quality gate: parse Gazebo's `/world/<name>/contacts`
    # topic post-hoc to catch drone-vs-obstacle physical contact that the
    # existing log-pattern checks miss (#727 reproduction: scenarios 25, 26
    # report PASS while the drone visibly hits cylinders / objects).
    #
    # Gate runs unless the scenario explicitly opts out via
    # `flight_quality_gates.contact_sensor_enabled: false`.  We default
    # ON because the user reported 50% of cold-starts had visible flight
    # quality issues that the runner falsely reported as PASS.
    CONTACT_GATE_ENABLED=$(json_get "$SCENARIO_FILE" \
        "flight_quality_gates.contact_sensor_enabled" "true")
    if [[ "$CONTACT_GATE_ENABLED" == "true" ]]; then
        # Extract world name from the SDF that Gazebo loaded.  `gz topic`
        # needs the world name (not the SDF path) to construct the topic.
        # Sanitize aggressively before interpolating into a shell argument:
        # a malicious or malformed SDF attribute value could otherwise inject
        # backticks / $() into the `gz topic -t /world/${WORLD_NAME}/contacts`
        # invocation below.  World names in Gazebo are always
        # `[A-Za-z0-9_-]+` in practice.
        WORLD_NAME=$(grep -oP '<world\s+name="\K[^"]+' "$GZ_WORLD" 2>/dev/null \
                     | head -1 | tr -cd 'A-Za-z0-9_-')
        if [[ -z "$WORLD_NAME" ]]; then
            # FAIL the run instead of silently skipping — a broken SDF or
            # an unusual `<world>` attribute format would otherwise let the
            # scenario pass with no flight-quality coverage at all, which
            # is the exact false-PASS class this gate exists to prevent.
            echo -e "  ${RED}ERROR: could not extract <world name=...> from ${GZ_WORLD};${NC}"
            echo -e "  ${RED}       contact-sensor gate cannot run.${NC}"
            check "Contact-sensor: world-name extraction failed (gate could not start)" 1
        elif ! command -v gz >/dev/null 2>&1; then
            # Same reasoning — the Gazebo runner shouldn't be invoked on a
            # host without `gz`; treat its absence as an infrastructure
            # failure rather than a silent skip.
            echo -e "  ${RED}ERROR: 'gz' CLI not in PATH — contact-sensor gate cannot run.${NC}"
            check "Contact-sensor: 'gz' CLI missing (gate could not start)" 1
        else
            CONTACT_CAPTURE_LOG="${SCENARIO_LOG_DIR}/gz_contacts.log"
            echo -e "  ${CYAN}Starting contact-sensor capture on /world/${WORLD_NAME}/contacts${NC}"
            # `gz topic -e -t ...` echoes the topic in text format.  We don't
            # set a duration — it runs until killed in cleanup_scenario.
            # stderr captured separately so we can debug subscription issues
            # without polluting the contact log we'll parse.
            gz topic -e -t "/world/${WORLD_NAME}/contacts" \
                > "$CONTACT_CAPTURE_LOG" \
                2> "${SCENARIO_LOG_DIR}/gz_contacts.stderr" &
            CONTACT_CAPTURE_PID=$!
        fi
    else
        echo -e "  ${CYAN}Contact-sensor gate disabled by scenario config.${NC}"
    fi

    # ── Issue #796 — start ground-truth odometry capture for the proximity
    #    collision gate.  Independent backstop to the contact gate: it compares
    #    the drone's ground-truth pose against the world-SDF obstacle geometry,
    #    so a real strike is caught even if static-obstacle contact sensors
    #    don't fire in this gz version.  The drone model runs
    #    gz-sim-odometry-publisher-system, so /model/<drone>/odometry is always
    #    published (no WORLD_NAME extraction needed). ──
    PROXIMITY_GATE_ENABLED=$(json_get "$SCENARIO_FILE" \
        "flight_quality_gates.proximity_gate_enabled" "true")
    if [[ "$PROXIMITY_GATE_ENABLED" == "true" ]] && command -v gz >/dev/null 2>&1; then
        PROX_DRONE_MODEL=$(json_get "$SCENARIO_FILE" \
            "flight_quality_gates.contact_drone_pattern" "x500_companion")
        POSE_CAPTURE_LOG="${SCENARIO_LOG_DIR}/gz_odometry.log"
        # Issue #802 — PX4's gz-bridge spawns the model as
        # "${PX4_SIM_MODEL}_${instance}" (e.g. x500_companion_0), so the
        # odometry topic carries the instance suffix. Discover the advertised
        # topic instead of assuming the bare model name — a bare-name
        # subscribe binds to a never-advertised topic, captures 0 bytes, and
        # trips the fail-closed proximity gate on every run.
        # `contact_drone_pattern` is a SUBSTRING matcher (same semantics as
        # lib_check_contacts.py), so match it anywhere within the model-name
        # segment. Single-vehicle assumption: first match wins.
        PROX_ODOM_TOPIC=$(gz topic -l 2>/dev/null \
            | grep -m1 -E "^/model/[^/]*${PROX_DRONE_MODEL}[^/]*/odometry$" || true)
        if [[ -z "$PROX_ODOM_TOPIC" ]]; then
            # Fall back to the constructed name; the downstream fail-closed
            # empty-log check flags it loudly if this is also silent.
            PROX_ODOM_TOPIC="/model/${PROX_DRONE_MODEL}/odometry"
            echo -e "  ${YELLOW}WARN: no advertised /model/${PROX_DRONE_MODEL}*/odometry topic;${NC}"
            echo -e "  ${YELLOW}      falling back to ${PROX_ODOM_TOPIC} (gate fails closed if silent)${NC}"
        fi
        echo -e "  ${CYAN}Starting odometry capture on ${PROX_ODOM_TOPIC}${NC}"
        gz topic -e -t "${PROX_ODOM_TOPIC}" \
            > "$POSE_CAPTURE_LOG" \
            2> "${SCENARIO_LOG_DIR}/gz_odometry.stderr" &
        POSE_CAPTURE_PID=$!
    fi
else
    check "PX4 + Gazebo + Stack started" 1
    echo -e "${RED}  Stack failed to start. Check:${NC}"
    echo -e "${RED}    ${SCENARIO_LOG_DIR}/launcher.log${NC}"
    echo -e "${RED}    ${SCENARIO_LOG_DIR}/px4_sitl.log${NC}"
fi

# ── Timeout enforcement ──────────────────────────────────────
SCENARIO_START=$SECONDS

check_deadline() {
    if [[ -n "$SCENARIO_TIMEOUT" && "$SCENARIO_TIMEOUT" -gt 0 ]] 2>/dev/null; then
        local elapsed=$(( SECONDS - SCENARIO_START ))
        if [[ $elapsed -ge $SCENARIO_TIMEOUT ]]; then
            echo -e "${RED}TIMEOUT: scenario exceeded ${SCENARIO_TIMEOUT}s (elapsed ${elapsed}s)${NC}"
            exit 2
        fi
    fi
}

# ── Phase 3: Fault injection ─────────────────────────────────
check_deadline
echo ""
echo "Phase 3: Executing fault injection sequence..."

STEPS_JSON=$(json_get "$SCENARIO_FILE" "fault_sequence.steps")
if [[ "$STEPS_JSON" != "[]" && -n "$STEPS_JSON" ]]; then
    if [[ -x "$FAULT_INJECTOR" ]]; then
        FAULT_SEQ_FILE="${SCENARIO_LOG_DIR}/fault_sequence.json"
        python3 - "$SCENARIO_FILE" "$FAULT_SEQ_FILE" <<'PYEOF'
import json, sys
with open(sys.argv[1]) as f:
    data = json.load(f)
seq = data.get('fault_sequence', {})
with open(sys.argv[2], 'w') as f:
    json.dump(seq, f, indent=2)
PYEOF
        echo -e "  Fault sequence: ${FAULT_SEQ_FILE}"
        "${FAULT_INJECTOR}" --config "$MERGED_CONFIG" sequence "$FAULT_SEQ_FILE" 2>&1 |
            tee "${SCENARIO_LOG_DIR}/fault_injector.log"
        check "Fault injection sequence completed" $?
    else
        echo -e "  ${YELLOW}WARNING: fault_injector not found at ${FAULT_INJECTOR}${NC}"
        check "Fault injector available" 1
    fi
else
    echo -e "  ${CYAN}(no fault injection steps for this scenario)${NC}"
fi

# ── Phase 4: Collection window ────────────────────────────────
check_deadline
COLLECTION_TIME=10
# Use remaining timeout budget for collection (leave 10s for verification)
if [[ -n "$SCENARIO_TIMEOUT" && "$SCENARIO_TIMEOUT" -gt 0 ]] 2>/dev/null; then
    ELAPSED=$(( SECONDS - SCENARIO_START ))
    REMAINING=$(( SCENARIO_TIMEOUT - ELAPSED - 10 ))
    if [[ $REMAINING -gt $COLLECTION_TIME ]]; then
        COLLECTION_TIME=$REMAINING
    fi
fi
echo ""
echo "Phase 4: Post-injection collection (${COLLECTION_TIME}s)..."
sleep "$COLLECTION_TIME"

# ── Phase 5: Verification ────────────────────────────────────
check_deadline
echo ""
echo "Phase 5: Verification..."

# Gazebo launcher writes individual log files.  Combine them for
# pattern matching.  Also include the launcher wrapper log.
COMBINED_LOG="${SCENARIO_LOG_DIR}/combined.log"
cat "${SCENARIO_LOG_DIR}"/*.log > "$COMBINED_LOG" 2>/dev/null || true

# Check log_contains
echo ""
echo "Log-contains checks:"
while read -r pattern; do
    [[ -z "$pattern" ]] && continue
    if grep -qai "$pattern" "$COMBINED_LOG" 2>/dev/null; then
        check "Log contains: ${pattern}" 0
    else
        check "Log missing: ${pattern}" 1
        if [[ "$VERBOSE" == "true" ]]; then
            echo -e "    ${YELLOW}(searched $(wc -l < "$COMBINED_LOG") lines across all logs)${NC}"
        fi
    fi
done < <(json_get_array "$SCENARIO_FILE" "pass_criteria.log_contains")

# Check log_must_not_contain
echo ""
echo "Log-must-not-contain checks:"
while read -r pattern; do
    [[ -z "$pattern" ]] && continue
    if grep -qai "$pattern" "$COMBINED_LOG" 2>/dev/null; then
        check "Log unexpectedly contains: ${pattern}" 1
        if [[ "$VERBOSE" == "true" ]]; then
            echo -e "    ${YELLOW}First match:${NC}"
            grep -ai "$pattern" "$COMBINED_LOG" | head -1 | sed 's/^/    /'
        fi
    else
        check "Log correctly does NOT contain: ${pattern}" 0
    fi
done < <(json_get_array "$SCENARIO_FILE" "pass_criteria.log_must_not_contain")

# ── Issue #740 Layer 3 Gate 1 — contact-sensor verification ──
# Parse the captured `gz topic -e -t /world/<name>/contacts` log for
# drone-vs-obstacle physical contact during the run.  Closes the
# observability gap surfaced by #727 evidence (scenarios 25 / 26 reported
# PASS while the drone visibly hit objects in the Gazebo GUI).
if [[ -n "$CONTACT_CAPTURE_PID" ]]; then
    echo ""
    echo "Flight-quality gates:"
    # PR #744 Copilot review: detect early `gz topic` exit before signalling.
    # `gz topic -e` is designed to run forever (streaming events).  If it
    # exited before the scenario end, the capture log is unreliable — either
    # subscription failed (bad world name, gz transport issue) or the
    # process was killed by something other than our cleanup.  Distinguish
    # this from "no contacts because the scenario was clean" — without the
    # check, an empty log silently maps to PASS.
    if kill -0 "$CONTACT_CAPTURE_PID" 2>/dev/null; then
        CONTACT_CAPTURE_ALIVE=true
        # Process was still running — normal stop via SIGTERM then SIGKILL.
        # `gz topic -e` doesn't always exit on SIGTERM cleanly, so follow up
        # with SIGKILL after a grace period.  The cleanup_scenario trap will
        # also try to kill it; that's idempotent (the `kill -0` above in
        # the trap protects against PID-reuse).
        kill -SIGTERM "$CONTACT_CAPTURE_PID" 2>/dev/null || true
        sleep 1
        kill -SIGKILL "$CONTACT_CAPTURE_PID" 2>/dev/null || true
    else
        CONTACT_CAPTURE_ALIVE=false
        echo -e "  ${YELLOW}WARN: contact-sensor capture exited early — gz_contacts.stderr:${NC}"
        if [[ -s "${SCENARIO_LOG_DIR}/gz_contacts.stderr" ]]; then
            sed 's/^/    /' "${SCENARIO_LOG_DIR}/gz_contacts.stderr" | head -10
        else
            echo -e "    ${YELLOW}(stderr empty — gz topic may have exited silently)${NC}"
        fi
    fi
    wait "$CONTACT_CAPTURE_PID" 2>/dev/null || true
    CONTACT_CAPTURE_PID=""

    # If the capture process exited early AND the log is empty, the gate
    # cannot make a flight-quality assessment — emit a distinct
    # infrastructure-failure check rather than letting the helper's
    # "empty log → PASS" path silently mask the failure.
    if [[ "$CONTACT_CAPTURE_ALIVE" == "false" && ! -s "$CONTACT_CAPTURE_LOG" ]]; then
        check "Contact-sensor: capture exited early with empty log (infrastructure failure)" 1
        echo -e "    ${YELLOW}Capture log:${NC} $CONTACT_CAPTURE_LOG"
        echo -e "    ${YELLOW}gz stderr:${NC}   ${SCENARIO_LOG_DIR}/gz_contacts.stderr"
    else

    # Build the allowlist.  Default: `ground_plane` (covers Gazebo's
    # default ground at takeoff / landing).  Scenario can extend via
    # `flight_quality_gates.contact_allowlist` JSON array — values are
    # comma-joined for the Python helper.
    CONTACT_ALLOWLIST="ground_plane"
    EXTRA_ALLOW=$(json_get_array "$SCENARIO_FILE" \
        "flight_quality_gates.contact_allowlist" | paste -sd, -)
    if [[ -n "$EXTRA_ALLOW" ]]; then
        CONTACT_ALLOWLIST="${CONTACT_ALLOWLIST},${EXTRA_ALLOW}"
    fi

    CONTACT_DRONE_PATTERN=$(json_get "$SCENARIO_FILE" \
        "flight_quality_gates.contact_drone_pattern" "x500_companion")

    # Issue #791 — fail-closed.  With contact sensors on the obstacles AND
    # ground_plane (test_world.sdf), a real flight ALWAYS logs ground contacts at
    # takeoff/landing, so an EMPTY contacts log means /world/<name>/contacts isn't
    # publishing (Contact system plugin or sensors missing/broken) — the gate then
    # cannot certify no-collision and must FAIL, not silently PASS (the exact gap
    # that let #789's takeoff strike report PASS).  Default true; a scenario that
    # legitimately expects zero contacts can opt out.
    CONTACT_EXPECT_NONEMPTY=$(json_get "$SCENARIO_FILE" \
        "flight_quality_gates.contact_expect_nonempty" "true")
    # Issue #799 — fail-SAFE default: the gate stays fail-closed UNLESS the
    # scenario *explicitly* opts out with "false".  The old test
    # (`== "true"` → set flag) was fail-OPEN: any other value — a json_get
    # error returning "", a non-canonical "True", a typo — silently dropped the
    # flag and let an empty contacts log report PASS (the exact silent no-op
    # #791/#794 set out to kill, observed again on the scenario-18 run that
    # triggered #799).  Bias toward keeping the gate armed.
    CONTACT_EXPECT_FLAG="--expect-nonempty"
    [[ "$CONTACT_EXPECT_NONEMPTY" == "false" ]] && CONTACT_EXPECT_FLAG=""

    # Capture Python helper exit code separately so we can distinguish
    # exit 1 (drone-vs-obstacle contact) from exit 2 (capture file missing
    # / unreadable — an infrastructure failure, not a flight-quality
    # failure).  Without this, both report the same misleading "contact
    # detected" message.
    CONTACT_HELPER_OUT="${SCENARIO_LOG_DIR}/contact_helper.out"
    python3 "${SCRIPT_DIR}/lib_check_contacts.py" "$CONTACT_CAPTURE_LOG" \
            --drone-pattern "$CONTACT_DRONE_PATTERN" \
            --allowlist "$CONTACT_ALLOWLIST" \
            ${CONTACT_EXPECT_FLAG} \
            > "$CONTACT_HELPER_OUT" 2>&1
    CONTACT_HELPER_RC=$?
    tee -a "$COMBINED_LOG" < "$CONTACT_HELPER_OUT"
    if [[ $CONTACT_HELPER_RC -eq 0 ]]; then
        check "Contact-sensor: no drone-vs-obstacle contacts" 0
    elif [[ $CONTACT_HELPER_RC -eq 2 ]]; then
        check "Contact-sensor: capture file missing (infrastructure failure)" 1
        echo -e "    ${YELLOW}Capture log:${NC} $CONTACT_CAPTURE_LOG"
        echo -e "    ${YELLOW}gz stderr:${NC}   ${SCENARIO_LOG_DIR}/gz_contacts.stderr"
    elif [[ $CONTACT_HELPER_RC -eq 3 ]]; then
        check "Contact-sensor: missing usable evidence for the selected drone" 1
        echo -e "    ${YELLOW}Capture log:${NC} $CONTACT_CAPTURE_LOG"
        echo -e "    ${YELLOW}gz stderr:${NC}   ${SCENARIO_LOG_DIR}/gz_contacts.stderr"
    else
        check "Contact-sensor: drone-vs-obstacle contact(s) detected" 1
        if [[ "$VERBOSE" == "true" ]]; then
            echo -e "    ${YELLOW}Capture log:${NC} $CONTACT_CAPTURE_LOG"
        fi
    fi
    fi  # end "CONTACT_CAPTURE_ALIVE && log non-empty" branch
fi

# ── Issue #796 — proximity collision gate (ground-truth pose vs obstacles) ──
# Independent backstop to the contact gate (#791): compares the drone's
# ground-truth odometry trace against the world-SDF obstacle geometry, so a real
# strike FAILs even if static-obstacle contact sensors don't publish in this gz
# version.  Odometry comes from the drone model's own publisher, so it's always
# present — an empty capture is a real infra failure (fail-closed).
if [[ -n "$POSE_CAPTURE_PID" ]]; then
    echo ""
    echo "Flight-quality gates (proximity):"
    if kill -0 "$POSE_CAPTURE_PID" 2>/dev/null; then
        kill -SIGTERM "$POSE_CAPTURE_PID" 2>/dev/null || true
        sleep 1
        kill -SIGKILL "$POSE_CAPTURE_PID" 2>/dev/null || true
    fi
    wait "$POSE_CAPTURE_PID" 2>/dev/null || true
    POSE_CAPTURE_PID=""

    PROX_DRONE_RADIUS=$(json_get "$SCENARIO_FILE" \
        "flight_quality_gates.proximity_drone_radius_m" "0.35")
    PROX_NEAR_MISS=$(json_get "$SCENARIO_FILE" \
        "flight_quality_gates.proximity_near_miss_margin_m" "0.0")
    PROX_HELPER_OUT="${SCENARIO_LOG_DIR}/proximity_helper.out"
    python3 "${SCRIPT_DIR}/lib_check_proximity.py" "$POSE_CAPTURE_LOG" \
            --world-sdf "$GZ_WORLD" \
            --drone-radius "$PROX_DRONE_RADIUS" \
            --near-miss-margin "$PROX_NEAR_MISS" \
            --expect-nonempty \
            > "$PROX_HELPER_OUT" 2>&1
    PROX_HELPER_RC=$?
    tee -a "$COMBINED_LOG" < "$PROX_HELPER_OUT"
    if [[ $PROX_HELPER_RC -eq 0 ]]; then
        check "Proximity: no drone-vs-obstacle penetration" 0
    elif [[ $PROX_HELPER_RC -eq 2 ]]; then
        check "Proximity: pose log / world SDF missing (infrastructure failure)" 1
        echo -e "    ${YELLOW}Pose log:${NC} $POSE_CAPTURE_LOG"
        echo -e "    ${YELLOW}gz stderr:${NC} ${SCENARIO_LOG_DIR}/gz_odometry.stderr"
    elif [[ $PROX_HELPER_RC -eq 3 ]]; then
        check "Proximity: odometry empty but expected — pose topic not publishing (fail-closed #796)" 1
        echo -e "    ${YELLOW}Pose log:${NC} $POSE_CAPTURE_LOG"
        echo -e "    ${YELLOW}gz stderr:${NC} ${SCENARIO_LOG_DIR}/gz_odometry.stderr"
    else
        check "Proximity: drone-vs-obstacle penetration detected" 1
    fi
fi

# Check processes alive
echo ""
echo "Process liveness checks:"
while read -r proc; do
    [[ -z "$proc" ]] && continue
    if pgrep -f "build/bin/${proc}" > /dev/null 2>&1; then
        check "Process alive: ${proc}" 0
    else
        check "Process NOT alive: ${proc}" 1
    fi
done < <(json_get_array "$SCENARIO_FILE" "pass_criteria.processes_alive")

# Check SHM segments (only meaningful for SHM backend)
echo ""
echo "SHM segment checks:"
if [[ "$EFFECTIVE_IPC" == "zenoh" ]]; then
    echo "  (skipped — Zenoh transport does not use POSIX SHM)"
else
    while read -r seg; do
        [[ -z "$seg" ]] && continue
        if [[ -f "/dev/shm/${seg}" ]]; then
            check "SHM: ${seg}" 0
        else
            check "SHM missing: ${seg}" 1
        fi
    done < <(json_get_array "$SCENARIO_FILE" "pass_criteria.shm_segments_exist")
fi

# PX4-specific checks
echo ""
echo "PX4 SITL checks:"
if pgrep -f "px4" > /dev/null 2>&1; then
    check "PX4 process alive" 0
else
    check "PX4 process alive" 1
fi

# ── Results ───────────────────────────────────────────────────
echo ""
echo -e "${BOLD}════════════════════════════════════════════════════${NC}"
echo -e "  ${BOLD}Scenario: ${SCENARIO_NAME}  (Gazebo SITL)${NC}"
echo -e "  Logs: ${SCENARIO_LOG_DIR}"
echo -e "  Results: ${PASS} passed, ${FAIL} failed, ${TOTAL} total"
if [[ $FAIL -gt 0 ]]; then
    echo -e "  ${RED}FAILED${NC}"
else
    echo -e "  ${GREEN}PASSED${NC}"
fi
echo -e "${BOLD}════════════════════════════════════════════════════${NC}"

# ── Finalize run: rename dir, generate report, update index ──
RUN_END_EPOCH=$(date +%s)
SCENARIO_LOG_DIR=$(finalize_run_dir "$SCENARIO_LOG_DIR" "$PASS" "$FAIL")

SCENARIO_BASE_DIR="${LOG_DIR}/${SCENARIO_NAME}"
update_latest_symlink "$SCENARIO_BASE_DIR" "$(basename "$SCENARIO_LOG_DIR")"

write_run_metadata "${SCENARIO_LOG_DIR}/run_metadata.json" \
    "$SCENARIO_NAME" "gazebo" "$SCENARIO_FILE" \
    "$RUN_START_EPOCH" "$RUN_END_EPOCH" \
    "$PASS" "$FAIL" "$TOTAL" "$PROJECT_DIR"

REPORT_FILE=$(generate_run_report "$SCENARIO_LOG_DIR" "$SCENARIO_NAME" "gazebo" \
    "$PASS" "$FAIL" "$TOTAL" "$SCENARIO_FILE" "$PROJECT_DIR")

append_to_index "${LOG_DIR}/runs.jsonl" \
    "${SCENARIO_LOG_DIR}/run_metadata.json" \
    "${SCENARIO_NAME}/$(basename "$SCENARIO_LOG_DIR")"

echo ""
echo -e "  ${CYAN}Report : ${REPORT_FILE}${NC}"
echo -e "  ${CYAN}Logs   : ${SCENARIO_LOG_DIR}${NC}"

if [[ $FAIL -gt 0 ]]; then
    exit 1
elif ! kill -0 "$LAUNCHER_PID" 2>/dev/null; then
    echo -e "${RED}Launcher process died unexpectedly${NC}"
    exit 1
else
    exit 0
fi
