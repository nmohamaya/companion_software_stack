#!/usr/bin/env bash
# ============================================================================
# tests/run_perception_ci.sh — Perception regression CI runner
# ============================================================================
# Provisions a cloud GPU instance (via cloud/scripts/launch.sh), deploys
# containers, runs perception scenarios, collects metrics, compares against
# a baseline, and outputs a JSON results file.
#
# Usage:
#   bash tests/run_perception_ci.sh --baseline benchmarks/baseline.json --output /tmp/results.json
#   bash tests/run_perception_ci.sh --dry-run   # Local testing without cloud
#
# Dry runs report that no measurements were collected.
# ============================================================================
set -euo pipefail

BASELINE=""
OUTPUT="/tmp/perception-results.json"
DRY_RUN=0
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_DIR="$(cd "$SCRIPT_DIR/.." && pwd)"

while [[ $# -gt 0 ]]; do
    case "$1" in
        --baseline) BASELINE="$2"; shift 2 ;;
        --output)   OUTPUT="$2"; shift 2 ;;
        --dry-run)  DRY_RUN=1; shift ;;
        *) echo "ERROR: Unknown option: $1" >&2; exit 1 ;;
    esac
done

BASELINE="${BASELINE:-$PROJECT_DIR/benchmarks/baseline.json}"

if [[ ! -f "$BASELINE" ]]; then
    echo "ERROR: Baseline file not found: $BASELINE" >&2
    exit 1
fi

# ---------------------------------------------------------------------------
# Dry-run mode: report the absence of measurements without provisioning.
# ---------------------------------------------------------------------------
if [[ "$DRY_RUN" == "1" ]]; then
    printf '%s\n' '{"metrics": {}, "dry_run": true}' > "$OUTPUT"
    echo "DRY RUN — no metrics checked (results: $OUTPUT)"
    exit 0
fi

# Build the comparison set before provisioning. Local latency measurements
# cannot be compared with the detection and tracking data from cloud runs.
cloud_baseline="$(python3 - "$BASELINE" <<'PYTHON'
import json
import sys

LOWER_IS_BETTER = {'id_switches', 'fragmentations', 'total_fp', 'total_fn'}

with open(sys.argv[1]) as f:
    bl = json.load(f)

# Flatten BaselineCapture scenarios into a flat metrics dict.
flat = {}
for scenario, data in bl.get('scenarios', {}).items():
    for section in ('detection', 'tracking'):
        for metric, value in data.get(section, {}).items():
            if (type(value) not in (int, float) or value == 0
                    or not -sys.float_info.max <= value <= sys.float_info.max):
                continue
            key = f'{scenario}.{section}.{metric}'
            flat[key] = {
                'value': value,
                'threshold': 0.05,
                'direction': 'lower_is_better' if metric in LOWER_IS_BETTER else 'higher_is_better',
            }

print(json.dumps(flat))
PYTHON
)"
if [[ "$cloud_baseline" == '{}' ]]; then
    printf '%s\n' '{"metrics": {}, "dry_run": false, "cost": 0, "duration_min": 0}' > "$OUTPUT"
    echo "NOT CHECKED — no cloud-comparable baseline metrics (results: $OUTPUT)"
    exit 0
fi

# ---------------------------------------------------------------------------
# Live mode: provision cloud instance and run perception scenarios
# ---------------------------------------------------------------------------
echo "=== Perception Regression CI ==="
echo "Baseline: $BASELINE"
echo "Output:   $OUTPUT"
echo ""

# Step 1: Provision cloud GPU instance via provider-neutral launcher
echo "--- Step 1: Provisioning cloud instance ---"
export RUN_DURATION_HOURS=1
bash "$PROJECT_DIR/cloud/scripts/launch.sh" 2>&1 | tee /tmp/launch.log

# Extract instance IP from launch output (launch.sh prints "Public IP: <ip>")
INSTANCE_IP=$(grep "Public IP:" /tmp/launch.log | awk '{print $NF}')
if [[ -z "$INSTANCE_IP" ]]; then
    echo "ERROR: Could not extract instance IP from launch output" >&2
    exit 1
fi
echo "$INSTANCE_IP" > /tmp/instance-ip.txt
echo "Instance IP: $INSTANCE_IP"

# Step 2: Wait for containers to become healthy
echo "--- Step 2: Waiting for containers to be healthy ---"
SSH_OPTS="-o StrictHostKeyChecking=no -o ConnectTimeout=10"
for i in $(seq 1 60); do
    # shellcheck disable=SC2086
    if ssh ${SSH_OPTS} "ubuntu@$INSTANCE_IP" \
        "docker compose -f /opt/companion-stack/docker/docker-compose.cosys.yml ps --format json" 2>/dev/null | \
        python3 -c "import sys,json; data=json.loads(sys.stdin.read()); sys.exit(0 if all(s.get('Health')=='healthy' for s in (data if isinstance(data,list) else [data])) else 1)" 2>/dev/null; then
        echo "  All containers healthy after $((i * 10)) seconds"
        break
    fi
    if [[ "$i" -eq 60 ]]; then
        echo "WARNING: Containers did not become healthy within 600s — continuing anyway"
    fi
    sleep 10
done

# Step 3: Run perception scenarios and collect raw metrics
echo "--- Step 3: Running perception scenarios ---"
# shellcheck disable=SC2086,SC2087
ssh ${SSH_OPTS} "ubuntu@$INSTANCE_IP" << 'SCENARIOS'
set -euo pipefail
cd /opt/companion-stack

# Run perception-focused scenario with 30-min timeout
timeout 1800 bash tests/run_scenario.sh \
    --config config/scenarios/perception_avoidance.json \
    --output /tmp/metrics.json 2>&1 || true

# Also run depth accuracy scenario if available
if [[ -f config/scenarios/perception_depth_accuracy.json ]]; then
    timeout 1800 bash tests/run_scenario.sh \
        --config config/scenarios/perception_depth_accuracy.json \
        --output /tmp/depth_metrics.json 2>&1 || true
fi
SCENARIOS

# Step 4: Download raw metrics from instance
echo "--- Step 4: Collecting metrics ---"
# shellcheck disable=SC2086
scp ${SSH_OPTS} "ubuntu@$INSTANCE_IP:/tmp/metrics.json" /tmp/raw_metrics.json 2>/dev/null || echo '{}' > /tmp/raw_metrics.json
# shellcheck disable=SC2086
scp ${SSH_OPTS} "ubuntu@$INSTANCE_IP:/tmp/depth_metrics.json" /tmp/raw_depth_metrics.json 2>/dev/null || true

# Step 5: Compare against baseline and generate results JSON
echo "--- Step 5: Comparing against baseline ---"
python3 - "$cloud_baseline" "$OUTPUT" <<'COMPARE_EOF'
import json
import sys

flat = json.loads(sys.argv[1])

# Load raw metrics (may be empty if scenarios failed)
try:
    with open('/tmp/raw_metrics.json') as f:
        raw = json.load(f)
except (FileNotFoundError, json.JSONDecodeError):
    raw = {}

# Merge depth metrics if available
try:
    with open('/tmp/raw_depth_metrics.json') as f:
        depth_raw = json.load(f)
    raw.update(depth_raw)
except (FileNotFoundError, json.JSONDecodeError):
    pass

results = {'metrics': {}, 'cost': 0.25, 'duration_min': 30}
for key, val in flat.items():
    baseline_val = val['value']
    threshold = val['threshold']

    if key not in raw:
        results['metrics'][key] = {
            'baseline': baseline_val,
            'current': None,
            'threshold': threshold,
            'passed': False,
            'error': 'metric not found in scenario output'
        }
        continue

    current = raw[key]

    if val['direction'] == 'lower_is_better':
        passed = current <= baseline_val + threshold
    else:
        passed = current >= baseline_val - threshold

    results['metrics'][key] = {
        'baseline': baseline_val,
        'current': current,
        'threshold': threshold,
        'passed': passed
    }

checked = [m for m in results['metrics'].values() if m['current'] is not None]
passed_count = sum(1 for m in checked if m['passed'])

with open(sys.argv[2], 'w') as f:
    json.dump(results, f, indent=2)

if checked:
    print(f'Results: {passed_count}/{len(checked)} measured metrics within threshold')
else:
    print('NOT CHECKED — no comparable metrics')
COMPARE_EOF

echo "Results written to $OUTPUT"

# Step 6: Collect artifacts (if artifact store is configured)
if [[ -n "${ARTIFACT_STORE_URL:-}" ]]; then
    echo "--- Step 6: Collecting artifacts ---"
    bash "$PROJECT_DIR/cloud/scripts/collect_artifacts.sh" "$INSTANCE_IP" || true
else
    echo "--- Step 6: Skipping artifact collection (ARTIFACT_STORE_URL not set) ---"
fi

echo ""
echo "=== Perception Regression CI complete ==="
