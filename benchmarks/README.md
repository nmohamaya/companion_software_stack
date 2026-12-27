# Perception Benchmark Baseline

[baseline.json](baseline.json) contains the measured P2 stage latency reference
for Scenario 09 (Perception Tracking). The scenario runs the simulated detector
and the real ByteTrack and fusion pipeline. This reference covers processing
latency on the capture host. Detection and tracking accuracy require matched
ground-truth frames and are pending for the Gazebo and Cosys scenarios.

## Capture Scenario 09

Use a Release build and a comparable machine with background builds and
simulators stopped. Run the default headless scenario with P2 profiling enabled.

```bash
capture_dir="$(mktemp -d)"
jq --arg dir "$capture_dir" \
    '.benchmark.profiler = {enabled: true, output_dir: $dir}' \
    config/default.json > "$capture_dir/config.json"

bash tests/run_scenario.sh 09 --base-config "$capture_dir/config.json"
```

Perception writes `latency_perception.json` after graceful shutdown. Require a
passing scenario and a profiler snapshot with samples before comparing.

```bash
jq -e '
  .stages
  | with_entries(select(.value.count > 0 and .value.p95_ns > 0))
  | select(length > 0)
  | {version: 1, scenarios: {perception_tracking: {latency: {stages: .}}}}
' "$capture_dir/latency_perception.json" > "$capture_dir/current.json"

build/bin/compare_to_baseline \
    --baseline benchmarks/baseline.json --current "$capture_dir/current.json"
```

The comparator checks p95 stage latency against a 20% increase threshold by
default. Exit code 0 means at least one metric was checked and the comparison
passed. Code 1 means a regression or missing scenario, 2 means invalid input,
and 3 means no metrics could be compared. The Python dashboard accepts the
same baseline and current-run files.

Retain the source commit, host CPU, and stage sample counts for any updated
reference. Keep routine before-and-after results as evidence for the PR. Update
the shared reference when the scenario, capture setup, or hardware changes
enough to make direct comparisons invalid.

## Accuracy captures

Use paired detection and ground-truth frames with
[`BaselineCapture`](../tests/benchmark/baseline_capture.h) to produce precision,
recall, mAP, MOTA, and MOTP. Planned sources include Gazebo Scenarios 02, 18, and 21
and Cosys Scenarios 29 and 30. The scenario runners currently lack a capture
option for paired frames. Add scenarios to the reference once measured metrics
are available.

The advisory cloud workflow reports `NOT CHECKED` on dry runs and when no
comparable metrics are available. The headless latency comparison above runs
locally.
