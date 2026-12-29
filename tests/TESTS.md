# Test Documentation — Companion Software Stack

> Comprehensive index of all unit tests, integration tests, and end-to-end
> smoke tests.  **Keep this file up to date** when adding or modifying tests.
>
> **Framework:** Google Test 1.14.0 (`TEST()` / `TEST_F()`)  
> **Standard:** C++17  
> **Run all:** `./tests/run_tests.sh` or `ctest --test-dir build --output-on-failure -j$(nproc)`

---

## Running Tests

### Quick Start

```bash
# Run all tests
./tests/run_tests.sh

# Run a specific module
./tests/run_tests.sh watchdog
./tests/run_tests.sh perception
./tests/run_tests.sh ipc

# Fast tests only (skip fork/exec, Zenoh sessions, E2E)
./tests/run_tests.sh quick

# Zenoh end-to-end integration (launches all 7 processes)
./tests/run_tests.sh zenoh-e2e

# Gazebo SITL integration (requires PX4 + Gazebo Harmonic)
./tests/run_tests.sh gazebo-e2e

# Gazebo SITL scenario runner (all 25 scenarios with PX4 + Gazebo + Zenoh)
./tests/run_scenario_gazebo.sh --all
./tests/run_scenario_gazebo.sh --all --gui   # with 3D window
./tests/run_scenario_gazebo.sh config/scenarios/02_obstacle_avoidance.json

# Run Zenoh E2E
./tests/run_tests.sh zenoh-e2e

# List available modules
./tests/run_tests.sh list
```

### Module Filters

| Module | Description | Approx. Tests |
|--------|-------------|---------------|
| `ipc` | Zenoh IPC primitives, message bus, wire format, serializer | ~296 |
| `watchdog` | Thread heartbeat, health publisher, restart policy, process graph, supervisor | ~86 |
| `perception` | Kalman tracker, fusion engine (UKF+camera+radar), color contour, YOLOv8 | ~189 |
| `mission` | Mission FSM, FaultManager, D* Lite, ObstacleAvoider3D, geofence, event bus | ~291 |
| `comms` | MavlinkSim and GCSLink | ~13 |
| `hal` | Simulated, Gazebo, MAVLink, and plugin HAL backends | ~137 |
| `payload` | GimbalController servo simulation | ~34 |
| `monitor` | P7 system monitor (CPU/memory/thermal, ISysInfo, process context) | ~64 |
| `util` | Config, Result, latency tracker, JSON log, correlation, replay dispatch | ~251 |
| `interfaces` | IProcessMonitor interface tests | ~7 |
| `zenoh` | All Zenoh-specific tests | ~154 |
| `network` | Network transport, wire format, liveliness | ~51 |
| `quick` | All fast unit tests (excludes slow/resource-heavy) | ~1200 |
| `zenoh-e2e` | Zenoh end-to-end integration smoke test (shell script) | N/A |
| `gazebo-e2e` | Gazebo SITL integration smoke test (shell script) | N/A |

### Options

```bash
./tests/run_tests.sh watchdog --verbose       # Show individual test output
./tests/run_tests.sh --parallel 4             # Limit parallelism
./tests/run_tests.sh ipc --repeat 5           # Stress-test (run 5x)
./tests/run_tests.sh --build                  # Rebuild before testing
./tests/run_tests.sh --asan                   # Rebuild with AddressSanitizer
./tests/run_tests.sh --tsan                   # Rebuild with ThreadSanitizer
./tests/run_tests.sh --coverage               # Generate coverage report after tests
./tests/run_tests.sh --coverage --build       # Rebuild with coverage, test + report
./tests/run_tests.sh --no-build --coverage    # Coverage report only (skip rebuild)
```

### Build + Test Shortcut

```bash
# Build and run all tests in one command
bash deploy/build.sh --test

# Build and run only watchdog tests
bash deploy/build.sh --test-filter watchdog
```

---

## Summary

| Category | Files | Tests | Description |
|----------|-------|-------|-------------|
| [IPC — Core](#ipc--core) | 2 | 24 | SPSC ring buffer, message bus abstraction |
| [IPC — Zenoh](#ipc--zenoh) | 3 | 121 | Zenoh pub/sub, services, SHM zero-copy, liveliness, network/wire format |
| [IPC — Cross-Process Correlation](#ipc--cross-process-correlation) | 1 | 33 | Correlation IDs, ScopedCorrelation, WireHeader v2, SHM + log integration |
| [HAL — Simulated](#hal--simulated) | 1 | 33 | Simulated hardware backends and HAL factory |
| [HAL — Gazebo](#hal--gazebo) | 2 | 25 | Gazebo camera and IMU backends |
| [HAL — MAVLink](#hal--mavlink) | 1 | 14 | MavlinkFCLink (MAVSDK-based flight controller) |
| [HAL — Radar](#hal--radar) | 1 | 29 | IRadar interface, SimulatedRadar, factory, config, topic |
| [P2 — Perception](#p2--perception) | 6 | 219 | Kalman filter + Hungarian solver + per-class motion model, ByteTrack (two-stage IoU), fusion (UKF+camera+radar+dormant re-ID+covariance depth+height priors+radar-learned heights), color contour, YOLOv8, world transform |
| [P4 — Mission Planner](#p4--mission-planner) | 8 | 237 | Mission FSM, FaultManager, StaticObstacleLayer, GCSCommandHandler, FaultResponseExecutor, MissionStateTick, D* Lite planner, ObstacleAvoider3D (+ per-class overrides) |
| [P5 — Comms](#p5--comms) | 1 | 13 | MavlinkSim and GCSLink |
| [P6 — Payload Manager](#p6--payload-manager) | 1 | 9 | GimbalController servo simulation |
| [P7 — System Monitor](#p7--system-monitor) | 2 | 53 | CPU/memory/thermal monitoring, ISysInfo abstraction, ProcessManager supervisor |
| [Watchdog — Thread Heartbeat](#watchdog--thread-heartbeat) | 1 | 25 | ThreadHeartbeatRegistry, ScopedHeartbeat, ThreadWatchdog |
| [Watchdog — Thread Health Publisher](#watchdog--thread-health-publisher) | 1 | 16 | ThreadHealth structs and sampled heartbeat classification |
| [Watchdog — Restart Policy](#watchdog--restart-policy) | 1 | 17 | RestartPolicy backoff/thermal, StackStatus, ProcessConfig from_json |
| [Watchdog — Process Graph](#watchdog--process-graph) | 1 | 27 | Dual-edge dependency graph, topo sort, cascade targets, cycle detection |
| [Utility](#utility) | 6 | 165 | Config, Result<T,E>, config validator, per-class config, JSON log sink, latency tracker |
| [P3 — SLAM / VIO](#p3--slam--vio) | 3 | 49 | Feature extractor, stereo matcher, IMU pre-integrator, VIO backend (covariance quality) |
| [Utility — Diagnostics](#utility--diagnostics) | 1 | 12 | FrameDiagnostics collector, ScopedDiagTimer, merge, severity |
| [P4 — Collision Recovery](#p4--collision-recovery) | 1 | 14 | Post-collision FSM state, waypoint skip, recovery logic |
| [P4 — Obstacle Prediction](#p4--obstacle-prediction) | 1 | 10 | Dynamic obstacle prediction via UKF velocity vectors |
| [P6 — Gimbal Auto-Tracker](#p6--gimbal-auto-tracker) | 1 | 25 | Gimbal auto-tracking of highest-priority tracked object |
| [P3 — Rate Clamping](#p3--rate-clamping) | 1 | 27 | Config-driven loop rate clamping for P3 threads |
| [P2 — Simulated Detector](#p2--simulated-detector) | 1 | 13 | SimulatedDetector extraction, detection generation |
| [Flight Data Recorder](#flight-data-recorder) | 1 | 20 | Ring-buffer flight recorder, payload storage handoff, IPC replay |
| [Cross-Cutting Interfaces](#cross-cutting-interfaces) | 1 | 7 | IProcessMonitor, ISysInfo |
| [Integration (shell)](#integration-tests) | 2 | 42+ | Full-stack E2E: Zenoh smoke test, Gazebo SITL integration |
| [IPC — Validation](#ipc--validation) | 1 | 56 | IPC struct validation (dimensions, NaN/Inf, oversized) |
| [IPC — Semantic Voxels](#ipc--validation) | 1 | 20 | `SemanticVoxel` / `SemanticVoxelBatch` default-init, `validate()` (incl. `[0,1]` boundaries + `ObjectClass` range), topic mapping, byte round-trip via `std::copy`; compile-time `offsetof` / `sizeof` ABI guards (PATH A wire type, Issue #608) |
| [Utility — Triple Buffer](#utility--triple-buffer) | 1 | 10 | Lock-free triple buffer latest-value handoff |
| [Utility — sd_notify](#utility--sd_notify) | 1 | 9 | systemd sd_notify wrapper (ready, watchdog, stopping, status) |
| [Scenario Integration](#run_scenariosh--scenario-driven-integration-runner) | 2 | 250+ | 25 scenarios via `run_scenario.sh` + `run_scenario_gazebo.sh` (20 Tier 1 + 5 Tier 2) |
| [IPC — TopicResolver](#ipc--topicresolver) | 1 | 17 | Vehicle_id namespace resolution, validation, Zenoh pub/sub round-trip |
| [IPC — Serializer](#ipc--serializer) | 1 | 21 | ISerializer<T> interface, RawSerializer round-trip, wire-format compat, null safety |
| [IPC — Contracts Manifest](#ipc--contracts-manifest) | 1 | 6 | `contracts/topics.json` ↔ compiled-struct drift gate: kWireVersion match, per-topic struct names + `sizeof`, bidirectional topic coverage (Issue #806 / ADR-017) |
| [HAL — PluginLoader](#hal--pluginloader) | 2 | 13 | PluginHandle RAII, PluginLoader dlopen/dlsym, PluginRegistry (HAVE_PLUGINS only) |
| [HAL — Depth Anything V2](#hal--depth-anything-v2) | 2 | 16 | DA V2 OpenCV DNN backend: model load, input validation, known-scene golden test, depth range (OPENCV_FOUND only) |
| [HAL — Camera Lifetime](#test_hal_camera_lifetimecpp--7-tests) | 1 | 7 | CapturedFrame owned data lifetime safety: survives next capture, dimension match, close survival |
| [HAL — Cosys-AirSim Camera Config](#test_cosys_camera_configcpp--6-tests) | 1 | 6 | CosysCameraBackend name-resolution precedence: per-section → top-level → default, plus symmetric empty-value-not-shadowing for vehicle_name (gated on `HAVE_COSYS_AIRSIM`) |
| [HAL — Inference Backend](#hal--inference-backend) | 1 | 7 | IInferenceBackend + SimulatedInferenceBackend: init, infer, null/zero validation, factory |
| [HAL — Volumetric Map](#hal--volumetric-map) | 1 | 9 | IVolumetricMap + SimulatedVolumetricMap: init, insert/query, clear, same-voxel merge, factory |
| [HAL — Event Camera](#hal--event-camera) | 1 | 9 | PixelFormat channels, IEventCamera + SimulatedEventCamera: open/close, events, factory |
| [HAL — Semantic Projector](#hal--semantic-projector) | 1 | 14 | ISemanticProjector + CpuSemanticProjector: pinhole back-projection, depth NaN/zero, mask, factory |
| [Benchmark — Perception Metrics](#test_perception_metricscpp--25-tests) | 1 | 25 | TP/FP/FN, per-class AP (PASCAL VOC 11-point), MOTA/MOTP, ID switches, fragmentations, confusion matrix, IoU math, N=1000×1000 perf budget |
| [Benchmark — Latency Profiler](#test_latency_profilercpp--15-tests) | 1 | 15 | Per-stage percentile aggregation, correlation-ID-tagged trace ring, ScopedLatency RAII timer, thread-safe concurrent writes, JSON snapshot, overhead budget |
| [Benchmark — Profiler Dump Smoke](#test_latency_profiler_dumpcpp--3-tests) | 1 | 3 | Simulated P2/P4 wiring pattern — concurrent workers record via ScopedLatency, dump to JSON on disk, parse back, verify no lost records |
| [Benchmark — GT Emitter](#test_gt_emittercpp--13-tests) | 1 | 13 | GtClassMap pattern match (exact / wildcard / first-wins); load-from-scenario-config (well-formed, missing, malformed); JSONL serialisation round-trip with quote-and-backslash escaping; review fixes: config key validation, error path coverage |
| [Benchmark — Baseline Capture](#test_baseline_capturecpp--17-tests) | 1 | 17 | Metric accumulation, per-class breakdown with class names, multi-scenario insertion order, JSON round-trip (write + load + full field verification), latency content fidelity, tracking metrics (MOTP bounds, ID switches, fragmentations), empty/nonexistent/duplicate scenarios, malformed/wrong-schema JSON, state preservation on load failure |
| [Benchmark — Baseline Comparator](#test_baseline_comparatorcpp--21-tests) | 1 | 21 | Regression detection (recall/precision/mAP/MOTA/MOTP/latency), configurable thresholds, zero-baseline skip, missing scenario detection, boundary tests, latency defensive paths, format rendering, partial failure |
| Benchmark — Dashboard Renderer | 7 | 29 | Baseline loading (valid/missing/invalid/no-scenarios), scenario comparison (improvement/regression/boundary/zero-skip/missing/latency-string), PR comment rendering (sections/vacuous-warning/missing), full report rendering (detail/missing/skipped), top-changes ranking (higher/lower-is-better/skipped), latency deserialization, CLI main |
| **Total** | **107 C++ + 5 shell + 1 Python** | **2210 (no SDK) / 2218 (+SDK) + 42 + 29 + 250+** | Includes the obstacle-radius, velocity-quality and radar mount-angle regressions. Use `ctest -N --test-dir build` for the configured count. |

---

## IPC — Core

> The legacy `test_shm_ipc.cpp` (9 tests for `ShmWriter`/`ShmReader`) was removed in Issue #126
> when the POSIX SHM backend was deleted. The SPSC ring buffer and message bus tests remain.

### test_spsc_ring.cpp — 7 tests

**What it tests:** `SPSCRing<T, N>` — a lock-free single-producer
single-consumer fixed-capacity ring buffer used for zero-allocation IPC
message queues.

| Suite | Tests | What is validated |
|-------|-------|-------------------|
| `SPSCRingTest` | 7 | Push/pop round-trip, pop on empty returns `nullopt`, full ring rejects push, index wrap-around on capacity boundary, `available()` count, concurrent producer–consumer stress test (10k items), struct payload (non-trivial types) |

**Why these tests matter:** The SPSC ring is a foundational lock-free
primitive.  A single off-by-one in the head/tail indices would silently
corrupt messages or stall a pipeline.  The concurrent test runs a real
producer and consumer thread to flush out memory-ordering bugs under TSan.

**Key files under test:** `util/spsc_ring.h`

---

### test_message_bus.cpp — 17 tests

**What it tests:** The `ShmMessageBus` abstraction layer and
`IPublisher` / `ISubscriber` / `IServiceChannel` interfaces over SHM.

| Suite | Tests | What is validated |
|-------|-------|-------------------|
| `ShmMessageBusTest` | 4 | Bus creation, advertise/subscribe, pub/sub round-trip with unique segment names |
| `ShmPublisherTest` | 4 | SHM publisher topic name, readiness, publish mechanics |
| `ShmSubscriberTest` | 5 | SHM subscriber connection, receive, topic name |
| `ServiceChannelInterface` | 4 | Service request/response types, poll semantics |

**Key files under test:** `ipc/shm_message_bus.h`, `ipc/shm_publisher.h`, `ipc/shm_subscriber.h`, `ipc/iservice_channel.h`

---

## IPC — Zenoh

### test_zenoh_ipc.cpp — 71 tests

**What it tests:** The Zenoh IPC backend — message bus, pub/sub, services,
SHM zero-copy, and session management.  Tests are split into *always-compiled*
(logic/mapping) and `HAVE_ZENOH`-guarded (live Zenoh session).

| Suite | Tests | What is validated |
|-------|-------|-------------------|
| `ZenohSession` | 1 | Session opens on demand |
| `ZenohPublisher` | 1 | Topic name and publisher readiness |
| `ZenohSubscriber` | 2 | Connection, topic name, and repeated delivery across teardown |
| `ZenohPubSub` | 6 | Round trips, independent topics, and idle receive |
| `ZenohMessageBus` | 4 | Advertise, subscribe, lazy subscribe, and factory round trip |
| `ZenohTopicMapping` | 15 | Key-expression generation from IPC keys |
| `ZenohMigration` | 13 | Message round trips, concurrent channels, and high-rate publishing |
| `ZenohShmProvider` | 4 | SHM buffer allocation, provider readiness, and pool size |
| `ZenohShmPublish` | 6 | Bytes and SHM publish paths, including sustained video |
| `ZenohServiceChannel` | 12 | Zenoh queryable service request and response |
| `MessageBusFactory` | 7 | Backend selection and publisher, subscriber, and service creation |

**Key files under test:** `ipc/zenoh_message_bus.h`, `ipc/zenoh_publisher.h`, `ipc/zenoh_subscriber.h`, `ipc/zenoh_session.h`, `ipc/zenoh_service_client.h`, `ipc/zenoh_service_server.h`, `ipc/message_bus_factory.h`

---

### test_zenoh_coverage.cpp — 38 tests

**What it tests:** Targeted branch-coverage tests for Zenoh internals —
error paths, fallback branches, and edge cases not reached by the happy-
path tests in `test_zenoh_ipc.cpp` and `test_zenoh_network.cpp`.  All
tests require `HAVE_ZENOH`; under SHM-only builds the file compiles to a
single stub test.

| Suite | Tests | What is validated |
|-------|-------|-------------------|
| `ZenohNetworkConfigBranch` | 9 | `from_app_config()` JSON field branches, `to_json()` endpoint serialization |
| `ZenohSubscriberBranch` | 8 | Size-mismatch `on_sample`, latency conditional, validate-fail path |
| `ZenohSessionBranch` | 6 | Configure-after-open guards |
| `ZenohServiceBranch` | 5 | `poll` when empty, `send_response` with bad correlation id, no-match poll |
| `ZenohStaleMessageFilter` | 4 | Issue #722 wrapper-level stale-message filter — pre-birth drop, opt-out, fresh accept, zero-timestamp sentinel pass-through |
| `ZenohPublisherBranch` | 3 | SHM-disabled fallback, constructor error count |
| `LivelinessBranch` | 3 | Destructor branch, `extract_process_name` fallback |

**Key files under test:** `ipc/zenoh_subscriber.h`, `ipc/zenoh_publisher.h`, `ipc/zenoh_network_config.h`, `ipc/zenoh_session.h`, `ipc/zenoh_service_client.h`, `ipc/zenoh_service_server.h`, `ipc/zenoh_liveliness.h`

---

### test_zenoh_liveliness.cpp — 28 tests

**What it tests:** Zenoh Phase F liveliness tokens for process health
monitoring.

| Suite | Tests | What is validated |
|-------|-------|-------------------|
| `LivelinessToken` | 6 | Token declaration, key expression format, validity |
| `LivelinessMonitor` | 6 | Monitoring alive/dead processes, callback dispatch |
| `LivelinessConstants` | 4 | Prefix and wildcard string constants |
| `LivelinessExtract` | 4 | `extract_process_name()` utility parsing |
| `ProcessHealthEntry` | 4 | `ProcessHealthEntry` struct defaults and transitions |
| `ShmSystemHealth` | 4 | `ShmSystemHealth` struct layout, active process bitmask |

**Key files under test:** `ipc/zenoh_liveliness.h`, `ipc/ipc_types.h`

---

### test_zenoh_network.cpp — 23 tests

**What it tests:** Zenoh Phase E network transport — binary wire format and
network configuration.

| Suite | Tests | What is validated |
|-------|-------|-------------------|
| `WireFormat` | 13 | 24-byte header layout, magic bytes, serialize/deserialize round-trip, validation (truncated, bad version, too small), `key_to_wire_type()` mapping |
| `ZenohNetworkConfig` | 6 | Config generation for peer/router/client modes, JSON output |
| `ConfigAwareFactory` | 4 | Config-driven ZenohMessageBus creation with network settings |

**Key files under test:** `ipc/wire_format.h`, `ipc/zenoh_network_config.h`, `ipc/message_bus_factory.h`

---

## IPC — Validation

### test_ipc_validation.cpp — 54 tests

**What it tests:** `validate()` methods on all IPC structs — boundary checks for dimensions, NaN/Inf rejection, oversized payloads, and quality field range.

| Suite | Tests | What is validated |
|-------|-------|-------------------|
| `IpcValidation` | 54 | VideoFrame (valid dims, zero width/height/channels, max exceeded), StereoFrame (valid, zero/max dims), DetectedObject (valid, NaN fields, negative confidence, label overflow), DetectedObjectList (valid, count exceeded, invalid nested object), Pose (valid, NaN position/quaternion, quality range), SystemHealth (valid fields), FCState (valid, NaN battery), TrajectoryCmd (valid, NaN velocity), ThreadHealth (valid, name overflow) |

**Key files under test:** `ipc/ipc_types.h`

### test_semantic_voxels.cpp — 20 tests

**What it tests:** `SemanticVoxel` / `SemanticVoxelBatch` IPC wire types added by PATH A integration (Epic #520, Issue #608). Default construction, `validate()` coverage (including exact `[0, 1]` boundaries, negative-confidence reject, and `ObjectClass` enum-range reject), Zenoh topic mapping, full-batch `num_voxels = MAX` acceptance, and a byte round-trip using `std::copy` on byte iterators.

| Suite | Tests | What is validated |
|-------|-------|-------------------|
| `SemanticVoxel` | 9 | Default zero-init; `validate()` accepts well-formed voxels and exact `0.0` / `1.0` boundaries on `occupancy` / `confidence`; rejects NaN / Inf positions, out-of-range occupancy (above / negative), out-of-range confidence (above / negative), and out-of-range `ObjectClass` byte |
| `SemanticVoxelBatch` | 7 | Default zero-init for all 1024 slots; `validate()` on empty batch even with garbage tail, full `num_voxels = MAX` batch accept, count-over-max reject, bad-voxel-in-batch reject, bad-voxel-at-last-slot reject, voxels past `num_voxels` correctly ignored; byte round-trip (`std::copy` of a `sizeof(batch)` iterator span) preserves all fields |
| `SemanticVoxelsTopicMapping` | 2 | `/semantic_voxels` ↔ `drone/perception/voxels`, constant matches legacy name |

**Compile-time contract guards** in `ipc_types.h` (not counted as tests): `sizeof(SemanticVoxel) == 32`, `offsetof` of every `SemanticVoxel` field, `offsetof(SemanticVoxelBatch, num_voxels) == 16`, `offsetof(SemanticVoxelBatch, voxels) == 24`, and an `alignas(64)`-aware `sizeof(SemanticVoxelBatch)` check. Any future field reorder / resize fails the build.

**Key files under test:** `ipc/ipc_types.h` (`SemanticVoxel`, `SemanticVoxelBatch`, `MAX_VOXELS_PER_BATCH`, `topics::SEMANTIC_VOXELS`), `ipc/zenoh_message_bus.h` (topic-mapping table).

---

## HAL — Simulated

### test_hal.cpp — 33 tests

**What it tests:** All 5 simulated hardware backends and the HAL factory.

| Suite | Tests | What is validated |
|-------|-------|-------------------|
| `SimulatedCameraTest` | 4 | Open/close, frame dimensions, sequence progression, capture while closed |
| `SimulatedIMUTest` | 3 | Init/read lifecycle, data plausibility, increasing timestamps |
| `SimulatedFCLinkTest` | 6 | Open/close, trajectory send, arm/disarm, mode switch, state receive |
| `SimulatedGCSLinkTest` | 7 | Open/close, telemetry send, command polling, configured RTL delay, disabled RTL, invalid delay |
| `SimulatedGimbalTest` | 6 | Init, target set and update, image capture, recording toggle, pitch limits |
| `HALFactoryTest` | 7 | Backend creation, backend defaults, unknown backend, one RTL after the default delay |

**Key files under test:** `hal/hal_factory.h`, `hal/icamera.h`, `hal/iimu_source.h`, `hal/ifc_link.h`, `hal/igcs_link.h`, `hal/igimbal.h`

---

### test_hal_camera_lifetime.cpp — 7 tests

**What it tests:** CapturedFrame owned data lifetime safety (Issue #452).
Verifies that frame data survives beyond subsequent capture() calls, matches
expected dimensions, and remains valid after camera close.

| Suite | Tests | What is validated |
|-------|-------|-------------------|
| `CameraLifetimeTest` | 6 | Frame data survives next capture, size matches w*h*c, invalid frame empty, multiple frames independent, grayscale size, data survives close |
| `CapturedFrameDefault` | 1 | Default-constructed CapturedFrame has empty data |

**Key files under test:** `hal/icamera.h`, `hal/simulated_camera.h`

---

## HAL — Gazebo

### test_gazebo_camera.cpp — 13 tests

**What it tests:** `GazeboCameraBackend` — the Gazebo Transport camera HAL.
Tests compile with `HAVE_GAZEBO`.  Live-session tests gracefully handle
missing Gazebo runtime.

| Suite | Tests | What is validated |
|-------|-------|-------------------|
| `GazeboCameraTest` | 13 | Factory creation, topic-based naming, `is_open()/close` lifecycle, capture timeout without Gazebo, double-open rejection, pixel format helpers |

**Key files under test:** `hal/gazebo_camera_backend.h`, `hal/hal_factory.h`

---

### test_gazebo_imu.cpp — 12 tests

**What it tests:** `GazeboIMUBackend` — the Gazebo Transport IMU HAL.

| Suite | Tests | What is validated |
|-------|-------|-------------------|
| `GazeboIMUTest` | 8 | Factory creation, topic-based naming, subscription via `init()`, double-init rejection, graceful behavior without Gazebo |
| `GazeboIMUFallbackTest` | 4 | Fallback to simulated IMU when Gazebo is unavailable |

**Key files under test:** `hal/gazebo_imu_backend.h`, `hal/hal_factory.h`

---

## HAL — MAVLink

### test_mavlink_fc_link.cpp — 14 tests

**What it tests:** `MavlinkFCLink` — MAVSDK-based flight controller backend.
Compiled with `HAVE_MAVSDK`.  Tests gracefully handle missing PX4 SITL.

| Suite | Tests | What is validated |
|-------|-------|-------------------|
| `MavlinkFCLinkTest` | 14 | Factory creation, `name()`, graceful connection failure, flight mode string mapping, arm/disarm commands, trajectory send, interface compliance |

**Key files under test:** `hal/mavlink_fc_link.h`, `hal/hal_factory.h`

---

## HAL — Cosys-AirSim Flight Controller

### test_cosys_fc_link.cpp — 8 tests

**What it tests:** `CosysFCLink` — SimpleFlight flight controller driven through AirSim RPC (Issue #490). Compiled under `HAVE_COSYS_AIRSIM`.  Tests run WITHOUT a live AirSim RPC server: they construct the backend against an unconnected `CosysRpcClient` and verify that every command path returns false rather than crashing or hanging.

| Suite | Tests | What is validated |
|-------|-------|-------------------|
| `CosysFCLinkTest` | 8 | Construction with a disconnected client; `name() == "CosysFCLink"`; default `FCState{}` before `open()`; `is_connected()` false before open; `open("", 0)` returns false when the RPC server is unreachable; `send_arm/send_mode/send_takeoff/send_trajectory` all return false when disconnected; unknown flight-mode codes (4, 255) rejected without RPC; `close()` is idempotent on a never-opened link |

**Key files under test:** `hal/cosys_fc_link.h`, `hal/cosys_rpc_client.h`, `hal/hal_factory.h`

**Why:** Tier 3 (Cosys-AirSim) uses SimpleFlight instead of PX4 because PX4+Cosys HIL is broken upstream (PX4 #24033, AirSim #5018). This backend is the Tier-3 counterpart to `MavlinkFCLink`. The tests verify the failure paths that flight-critical code depends on (no crash, no hang, no arbitrary truthy result when the simulator isn't running).

---

## HAL — Cosys-AirSim Camera Config

### test_cosys_camera_config.cpp — 6 tests

**What it tests:** `CosysCameraBackend::resolve_camera_name` / `resolve_vehicle_name` — the name-resolution precedence ladder introduced to fix Issue #499, Bug #1. Whole TU is gated on `HAVE_COSYS_AIRSIM`; machines without the SDK compile it to empty.

| Suite | Tests | What is validated |
|-------|-------|-------------------|
| `CosysCameraConfigTest` | 6 | `<section>.camera_name` overrides `cosys_airsim.camera_name`; top-level used when per-section absent; defaults `"front_center"` / `"Drone0"` used when neither set; empty section falls through to top-level; empty per-section value treated as absent for both camera_name and vehicle_name (does not shadow top-level) |

**Key files under test:** `hal/cosys_name_resolver.h` (free functions `resolve_camera_name`, `resolve_vehicle_name`, `resolve_airsim_name`), `hal/cosys_camera.h` (thin static wrappers).

**Why:** Regression test for the silent 256×144 downgrade that made scenario 30 produce zero detections for 39 YOLO inference frames. No RPC required — the helpers are `static` by design so the resolution logic can be unit-tested without instantiating the backend (which would need a live AirSim server). See BUG_FIXES.md → Fix #499a.

---

## HAL — Inference Backend

### test_inference_backend.cpp — 7 tests

**What it tests:** `IInferenceBackend` interface and `SimulatedInferenceBackend` — the HAL abstraction for ML inference engines (ONNX Runtime, TensorRT, etc.). The simulated backend returns N deterministic synthetic detections with configurable count.

| Suite | Tests | What is validated |
|-------|-------|-------------------|
| `InferenceBackend` | 7 | `name()` returns `"SimulatedInferenceBackend"`; `init()` returns true; `infer()` returns correct detection count with valid bbox/confidence; null frame pointer returns error; zero dimensions returns error; factory creates simulated backend; factory throws on unknown backend |

**Key files under test:** `hal/iinference_backend.h`, `hal/simulated_inference_backend.h`, `hal/hal_factory.h`

---

## HAL — Volumetric Map

### test_volumetric_map.cpp — 9 tests

**What it tests:** `IVolumetricMap` interface and `SimulatedVolumetricMap` — a hash-map-based 3D voxel store that discretizes positions into grid cells. Used for semantic 3D scene representation.

| Suite | Tests | What is validated |
|-------|-------|-------------------|
| `VolumetricMap` | 9 | `name()` correct; `init()` with valid resolution; `init()` rejects zero/negative resolution; insert + query round-trip (occupancy, semantic label, confidence); query miss returns nullopt; `clear()` empties map; two inserts to same voxel (via discretization) keep latest; factory creates simulated backend; factory throws on unknown backend |

**Key files under test:** `hal/ivolumetric_map.h`, `hal/simulated_volumetric_map.h`, `hal/hal_factory.h`

---

## HAL — Event Camera

### test_event_camera.cpp — 9 tests

**What it tests:** `PixelFormat` enum channel helper and `IEventCamera` + `SimulatedEventCamera` — the HAL abstraction for dynamic vision sensors (DVS/event cameras). The simulated backend generates deterministic synthetic events.

| Suite | Tests | What is validated |
|-------|-------|-------------------|
| `PixelFormat` | 1 | `pixel_format_channels()` returns correct channel count for GRAY8(1), RGB8(3), BGR8(3), RGBA8(4), THERMAL_8(1), THERMAL_16(1), EVENT_CD(0) |
| `EventCamera` | 8 | `name()` correct; open/close lifecycle; zero-dimension open fails; read when closed returns invalid batch; read produces correct event count with valid coordinates and polarity; pixel format is EVENT_CD; factory creates simulated backend; factory throws on unknown backend |

**Key files under test:** `hal/pixel_format.h`, `hal/ievent_camera.h`, `hal/simulated_event_camera.h`, `hal/hal_factory.h`

---

## HAL — Semantic Projector

### test_semantic_projector.cpp — 14 tests

**What it tests:** `ISemanticProjector` interface and `CpuSemanticProjector` — pinhole-model back-projection of 2D detections + depth maps into 3D `VoxelUpdate` structs. The CPU implementation handles both bbox-centre sampling and sparse grid sampling within detection masks.

| Suite | Tests | What is validated |
|-------|-------|-------------------|
| `SemanticProjector` | 14 | `name()` correct; init with valid intrinsics; init rejects zero dimensions; init rejects zero focal length; project before init fails; empty detections returns empty updates; single detection back-projects to correct 3D position; NaN depth skipped; zero depth skipped; camera pose translation applied to world frame; invalid (empty) depth map returns error; masked detection produces 4×4=16 voxel updates; factory creates CPU backend; factory throws on unknown backend |

**Key files under test:** `hal/isemantic_projector.h`, `hal/cpu_semantic_projector.h`, `hal/hal_factory.h`

---

### test_perception_metrics.cpp — 25 tests

**What it tests:** `drone::benchmark::perception_metrics` — pure-C++ metrics library that scores the perception pipeline against ground truth. Foundation layer for the Epic #523 benchmark harness; consumed by later sub-issues (latency profiler, CI gating, dashboard).

| Suite | Tests | What is validated |
|-------|-------|-------------------|
| `BBox2D` | 4 | `area()` and identity IoU=1; disjoint boxes → IoU 0; zero-area box → IoU 0; half-overlap IoU = 50/150 |
| `ClassMetrics` | 2 | `precision/recall/f1` math; zero denominators don't NaN |
| `DetectionMetrics` | 9 | Empty frames; all-FP when no GT; all-FN when no predictions; perfect overlap → all TP, mAP=1; class mismatch → FP+FN with confusion-matrix cell filled; below-IoU-threshold pair is FP+FN (same pair passes at lower threshold); greedy matches highest-confidence prediction first; confusion-matrix dimensions are `[num_classes+1]²` with background slot; multi-IoU returns one `DetectionMetrics` per threshold |
| `AP` | 2 | Empty preds or empty GT → AP 0; perfect preds across multiple classes → AP 1 |
| `Tracking` | 5 | Empty frames → zero metrics; perfect track over 5 frames → MOTA=MOTP=1, no switches/fragmentations; ID swap between frames detected as id_switch=1; 3-frame sequence with a 1-frame gap detected as fragmentation=1; unmatched prediction counts as FP with total_gt=0 yielding MOTA=0 (defined, not -∞) |
| `Performance` | 1 | N=1000 preds × 1000 GT in < 100 ms (measured ≈5 ms) |

**Why these tests matter:** Every subsequent PR in the perception-v2 rewrite (Epics E2-E11) has to prove it doesn't regress detection/tracking quality. The scorer is the shared contract — if this math is wrong, every downstream comparison is wrong. Corner-case tests enforce the "no zero-denominator NaN" invariant used by CI gating; the perf test keeps the scorer fast enough to run on every scenario run without bloating wall-clock.

**Key files under test:** `tests/benchmark/perception_metrics.h`, `tests/benchmark/perception_metrics.cpp`

---

## HAL — Radar

### test_radar_hal.cpp — 30 tests

**What it tests:** `IRadar` interface, `SimulatedRadar` backend, HAL factory radar path, config-driven construction, and the `/radar_detections` IPC topic constant.

| Suite | Tests | What is validated |
|-------|-------|-------------------|
| `RadarDetectionValidation` | 6 | Valid detection accepted; negative range rejected; confidence above 1.0 rejected; confidence below 0.0 rejected; zero range valid; boundary confidence (0.0 and 1.0) valid |
| `RadarDetectionListValidation` | 4 | Valid list accepted; empty list (count=0) valid; max-capacity list (count=MAX_RADAR_DETECTIONS) valid; overflow (count > MAX_RADAR_DETECTIONS) rejected |
| `RadarDetectionTriviallyCopyable` | 1 | `static_assert(std::is_trivially_copyable_v<RadarDetection>)` and `RadarDetectionList` pass |
| `SimulatedRadarTest` | 11 | `init()` returns true; `is_active()` false before init; `name()` returns `"SimulatedRadar"`; `read()` returns empty list before init; `read()` returns valid list after init; target count matches config; FoV limits clamp azimuth; range limits clamp detections; all detections have confidence in [0, 1]; noise distribution is non-trivial over many samples; consecutive reads have non-decreasing timestamps |
| `RadarFactoryTest` | 3 | `create_radar("simulated")` returns `SimulatedRadar`; default backend is `"simulated"`; unknown backend throws `std::runtime_error` |
| `SimulatedRadarConfigTest` | 1 | Custom `fov_azimuth_rad`, `fov_elevation_rad`, `max_range_m`, `num_targets`, `noise.*` from config are applied |
| `RadarTopicTest` | 1 | `ipc::topics::RADAR_DETECTIONS` constant equals `"/radar_detections"` |

**Why these tests matter:** Radar is a safety-critical sensor path — incorrect range or confidence values flowing into the obstacle avoidance stack could suppress or trigger avoidance incorrectly. The validation tests enforce the wire-format invariants that downstream processes depend on. The noise distribution test guards against bias that would systematically shift range estimates.

**Key files under test:** `hal/iradar.h`, `hal/simulated_radar.h`, `hal/hal_factory.h`, `ipc/ipc_types.h`

---

### test_gazebo_radar.cpp — 23 tests

**What it tests:** `GazeboRadarBackend` — Gazebo radar HAL that converts gpu_lidar rays + odometry into `RadarDetectionList` with noise and Doppler.

| Suite | Tests | What is validated |
|-------|-------|-------------------|
| `GazeboRadarTest` | 15 | Factory creation, topic-based naming, subscription via `init()`, double-init rejection, empty read before data, message counts, `ray_to_detection()` conversion (zero velocity, forward Doppler, oblique Doppler, vertical Doppler), SNR vs range, FOV mapping (single ray, multi-ray horizontal, vertical), factory gazebo/simulated backends |
| `GazeboRadarFallbackTest` | 2 | Fallback to simulated when `HAVE_GAZEBO` is not defined; gazebo backend throws `std::runtime_error` |
| `GazeboRadarGroundGate` | 6 | Issue #816 PR2 — HAL attitude-aware ground gate (first HAL ground-filter coverage): mount rotation emits body-frame angles, real 1.7 m obstacle kept across a ±25° pitch sweep, level-flight near ground rejected, no-attitude/no-altitude fail-safe keeps, floor-height return kept (margin false-accept bias). PR #819 review follow-up (#816): `MountAngleNormalizationPreservesRayOrientation` checks the rotated ray for 3π/2 and −π/2 |

**Key files under test:** `hal/gazebo_radar.h`, `hal/hal_factory.h`

---

## HAL — Depth Anything V2

### test_depth_anything_v2.cpp — 16 tests

**What it tests:** `DepthAnythingV2Estimator` — ML monocular depth estimation via OpenCV DNN. Tests run with and without the ONNX model file (model-dependent tests use `GTEST_SKIP`). Requires `OPENCV_FOUND` at build time.

| Suite | Tests | What is validated |
|-------|-------|-------------------|
| `DepthAnythingV2Test` | 9 | Name, model-not-found, estimate-returns-error, path traversal (direct + middle), null frame, zero dimensions, invalid channels (0/1/2/5), config construction with assert-load |
| `DAv2ModelTest` | 7 | Model loads, valid frame produces depth map, source dimensions set correctly, **depth values positive/bounded with >1m variation**, **known-scene left/right depth differs by >2m**, RGBA frame, max_depth config affects output |

**Key assertions:**
- `DepthValuesPositiveAndBounded`: gradient input must produce `max_d - min_d > 1.0m` (catches conversion formulas that collapse to uniform output — see Fix #51)
- `KnownSceneLeftRightDepthDiffers`: half-black/half-white frame must produce >2m mean depth difference between halves (golden test for formula correctness)

**Key files under test:** `hal/depth_anything_v2.h`, `hal/depth_anything_v2.cpp`, `hal/hal_factory.h`

---

## P2 — Perception

### test_kalman_tracker.cpp — 18 tests

**What it tests:** Tracking building blocks — Kalman filter (8D state, constant
velocity model, per-class motion model) and O(n³) Munkres Hungarian assignment
solver. These are shared infrastructure used by ByteTrackTracker.

| Suite | Tests | What is validated |
|-------|-------|-------------------|
| `KalmanBoxTrackerTest` | 7 | Init from detection, predict step, update step, age increment, `is_confirmed()` after N updates, `is_stale()` after M misses, velocity initially zero |
| `HungarianSolverTest` | 8 | Empty input, single match, perfect diagonal, max-cost gating, all-too-expensive, rectangular matrices, Munkres optimality (greedy-beats cases) |
| `MotionModelTest` | 3 | `motion_model_from_string()` mapping, CONSTANT_ACCELERATION higher velocity noise than CONSTANT_VELOCITY, default model is CONSTANT_VELOCITY |

**Key files under test:** `perception/kalman_tracker.h`

---

### test_fusion_engine.cpp — 101 tests

**What it tests:** CameraOnlyFusionEngine, UKFFusionEngine (per-object UKF with radar),
IFusionEngine factory, altitude gate, ground filter, dormant re-identification (Issue #237),
radar-primary architecture (radar detection reservation, orphan output gating, radar-confirmed
depth promotion — Issue #237 Phase D), covariance-weighted depth confidence (Issue #420),
multi-class height priors (Issue #423), radar-learned object heights (Issue #422),
depth edge cases (Issue #419).

| Suite | Tests | What is validated |
|-------|-------|-------------------|
| `FusionEngineTest` | 4 | Empty inputs → empty output, camera-only fusion, depth estimation from bbox height, multiple tracked objects |
| `FusionFactoryTest` | 3 | Factory creates `camera_only` and `ukf` backends, unknown backend throws |
| `UKFFusionEngineTest` | 6 | Empty input, 3D position estimate, covariance convergence, reset clears state, name, radar range adopts PERSON height prior |
| `CameraOnlyFusionEngineTest` | 1 | Name returns "camera_only" |
| `DormantReIDTest` | 8 | Radar-confirmed track creates dormant entry, re-ID merges at similar world position, world-frame flag output, pool cap respected, reset clears state, no dormant without pose, camera-only excluded from pool, distant tracks get separate entries |
| `RadarFusionTest` | 16 | Radar measurement model, covariance reduction, azimuth sign convention, radar-initialized depth override, camera+radar tighter than either, gate rejects outlier, noise config, disabled-by-default, set_radar_detections+fuse, has_radar flag, ground filter (reject/pass/disabled), altitude gate (reject/accept/configurable), radar detection reservation prevents double-init, orphan output gating by radar_orphan_min_hits |
| `RadarPrimaryTest` | 11 | Radar-primary depth override, reservation prevents double-init, orphan output gating, radar update count, multi-radar association |
| `RadarOnlyTrackTest` | 8 | Radar-only track creation, output gating, camera adoption, depth confidence |
| `RadarOrphanMofN` | 7 | Issue #799 Phase A — M-of-N orphan init confirmation: one-shot false alarms never create tracks/dormants, persistent return confirms on hit M with single dormant registration, `orphan_init_hits=1` legacy bypass, stale-candidate expiry + fresh reconfirmation, same-frame twin returns count once, lowest-hits-first eviction preserves multi-hit candidates under a saturating clutter storm, pose-arrival clears body-frame candidates (PR #814 review fixes) |
| `RadarOrphanClamp` | 4 | Issue #799 Phase A fail-safe bounds via the **production factory** (`create_fusion_engine` + on-disk `drone::Config`): `orphan_init_hits` 99→10 and 0/−5→1; window/radius clamped to [0.1, 10]; behavioural proof that a typo'd hits=99 still confirms a real obstacle at the clamped 10th hit (DR-056 (b)+(c)) |
| `CovarianceConfidenceTest` | 4 | Monotonic confidence decay with range, close range high confidence, far range low confidence, kDepthMaxM penalty preserved |
| `HeightPriorsTest` | 3 | Class-specific depth differs by class, UNKNOWN uses default 3.0m, config override applied |
| `RadarLearnedHeightTest` | 4 | Radar back-calculates height, EMA converges, learned height overrides class prior, new track uses prior |
| `DepthConfidenceTest` | 4 | Covariance-based confidence output, close range near 1.0, far range near 0.0, smooth degradation |
| `DepthEdgeCaseTest` | 2 | Zero bbox_h does not crash, zero bbox_noise_px produces full confidence |

**Key files under test:** `perception/fusion_engine.h`, `perception/ifusion_engine.h`, `perception/ukf_fusion_engine.h`

---

### test_world_transform.cpp — 5 tests

**What it tests:** Camera-to-world coordinate transform using full VIO quaternion rotation
(Issue #421). Validates that pitch/roll from the IMU are properly applied when converting
camera-frame 3D positions to world-frame NEU coordinates.

| Suite | Tests | What is validated |
|-------|-------|-------------------|
| `WorldTransformTest` | 5 | Identity quaternion matches z-flip, pure yaw 90° rotates forward to east, 10° pitch nose-down shifts vertical, combined yaw+pitch composition, velocity not affected by drone position offset |

**Key files under test:** `process2_perception/src/main.cpp` (camera→world transform block)

---

### test_color_contour_detector.cpp — 53 tests

**What it tests:** `ColorContourDetector` — HSV-based object detection using
synthetic test images with known colored rectangles.

| Suite | Tests | What is validated |
|-------|-------|-------------------|
| `HsvRangeTest` | 6 | HSV range struct, containment checks, wrap-around hue |
| `RgbToHsvTest` | 6 | RGB→HSV conversion accuracy for pure colors and edge cases |
| `UnionFindTest` | 6 | Connected-component labeling (union-find data structure) |
| `ComponentBBoxTest` | 6 | Bounding box extraction from labeled components |
| `ColorContourDetectorTest` | 23 | Detection on synthetic images: single/multi object, config thresholds, area filtering, subsampling (stride 1 + 2), single-pass multi-color, max_fps config, `subsample=0` clamping, `kNoColor` sentinel, odd-dimension bbox clamping |
| `DetectorFactoryTest` | 6 | Factory creates `ColorContourDetector` from config |

**Key files under test:** `perception/color_contour_detector.h`, `perception/detector_interface.h`

---

### test_opencv_yolo_detector.cpp — 24 tests

**What it tests:** `OpenCvYoloDetector` (YOLOv8-nano via OpenCV DNN) and the
YOLO factory.  COCO mapping tests always compile; inference tests now enabled
with model file `models/yolov8n.onnx` (13 MB, copied from companion_software_stack).

| Suite | Tests | What is validated |
|-------|-------|-------------------|
| `CocoMappingTest` | 6 | COCO class ID → `ObjectClass` enum mapping (person, car, truck, etc.) |
| `YoloModelTest` | 6 | Model loading, black/colored/gradient image detection, high confidence threshold reduces detections |
| `OpenCvYoloDetectorTest` | 8 | Inference on synthetic images, NMS, confidence thresholds, config construction |
| `YoloFactoryTest` | 4 | Factory creation for `"yolov8"` backend with config |

**Key files under test:** `perception/opencv_yolo_detector.h`, `perception/detector_interface.h`

---

### test_bytetrack_tracker.cpp — 18 tests

**What it tests:** ByteTrack two-stage association tracker — IoU computation,
cost matrix, two-stage matching (high-conf then low-conf), track lifecycle,
occlusion recovery, config/factory integration.

| Suite | Tests | What is validated |
|-------|-------|-------------------|
| `ByteTrackIoU` | 3 | Perfect overlap (IoU=1.0), no overlap (IoU=0.0), partial overlap (known geometry) |
| `ByteTrackCostMatrix` | 2 | Single track/det (1×1 matrix), multiple tracks/dets (2×3 matrix with expected costs) |
| `ByteTrackAssociation` | 4 | High-conf matched first, low-conf recovers unmatched track, low-conf doesn't create new track, only high-conf creates new tracks |
| `ByteTrackLifecycle` | 3 | Empty detections, single detection becomes confirmed after `min_hits`, stale tracks pruned after `max_age` |
| `ByteTrackOcclusion` | 1 | Occlusion recovery (high→low→high conf preserves track ID) |
| `ByteTrackConfig` | 5 | Default params, factory with null config, `name()` returns "bytetrack", factory creates working tracker, unknown backend throws |

**Key files under test:** `perception/bytetrack_tracker.h`, `perception/itracker.h`, `perception/kalman_tracker.h`

---

## P4 — Mission Planner

### test_mission_fsm.cpp — 27 tests

**What it tests:** `MissionFSM` state machine + `StuckDetector` — the core
flight mission lifecycle plus the Issue #503 stuck detector.

| Suite | Tests | What is validated |
|-------|-------|-------------------|
| `MissionFSMTest` | 20 | Start state (`IDLE`), full lifecycle (arm → preflight → takeoff → survey → navigate → loiter → RTL → land → idle), waypoint load/advance/reached, emergency transition from any state, overshoot detection (past WP, before WP, last WP, lateral offset, far from WP), next_waypoint accessor, SURVEY state transition, snap offset acceptance (Issue #394: snapped position, far-from-both, no-snap fallback, within-radius boundary), NAVIGATE ↔ NAVIGATE_UNSTUCK transitions (#503) |
| `StuckDetectorTest` | 7 | Triggers when pose stationary over full window (no avoider-activity gate — the gate was removed in #503 live-flight debugging because LiDAR loses returns on collision and a gate would suppress firing in exactly the scenario it was built to catch), triggers even when avoider was never active, resets on movement > min_movement_m, disabled never fires, window-not-full does not fire, span-gate boundary below threshold (0.75 × window) does not fire, span-gate boundary above threshold (0.85 × window) fires (#503) |

**Key files under test:** `planner/mission_fsm.h`

---

### test_fault_manager.cpp — 55 tests

**What it tests:** `FaultManager` graceful degradation engine — config-driven
fault evaluation with escalation-only policy.

| Suite | Tests | What is validated |
|-------|-------|-------------------|
| `FaultManagerTest` | 54 | Nominal health, battery and thermal escalation, process and FC loss, pose freshness across clock changes and configured limits, retained escalations, geofence and VIO quality |
| `FaultFlagsStringTest` | 1 | Fault labels for reporting |

**Key files under test:** `planner/fault_manager.h`

---

### test_static_obstacle_layer.cpp — 12 tests

**What it tests:** `StaticObstacleLayer` — HD-map static obstacle management
including loading, camera cross-check confirmation, collision detection, and
unconfirmed approach warnings.

| Suite | Tests | What is validated |
|-------|-------|-------------------|
| `StaticObstacleLayerTest` | 12 | Load empty/single/multi, cross-check 2-hit confirmation, low-quality pose skip, distant detection skip, collision within margin, no collision when far, cooldown throttle, height check, unconfirmed approach warning, confirmed obstacle no-warn |

**Key files under test:** `planner/static_obstacle_layer.h`

---

### test_gcs_command_handler.cpp — 24 tests

**What it tests:** `GCSCommandHandler` — GCS command dispatch (RTL, LAND,
MISSION_UPLOAD) with deduplication by timestamp and correlation ID propagation.

| Suite | Tests | What is validated |
|-------|-------|-------------------|
| `GCSCommandHandlerTest` | 21 | RTL dispatch + FSM transition, LAND dispatch + land_sent flag, duplicate timestamp ignored, correlation ID persists, mission upload loads waypoints, disconnected subscriber ignored, pause position and heading, resume during regular LOITER, resume blocked during a comms Hold, ABORT command, waypoint upload validation, geofence upload |

**Key files under test:** `planner/gcs_command_handler.h`

---

### test_fault_response_executor.cpp — 7 tests

**What it tests:** `FaultResponseExecutor` — fault response execution with
escalation-only policy (never downgrade from a previously applied action).

| Suite | Tests | What is validated |
|-------|-------|-------------------|
| `FaultResponseExecutorTest` | 7 | WARN action (no FC command), LOITER stops trajectory + transitions, RTL sends FC + transitions, EMERGENCY_LAND sends LAND, escalation-only (never downgrade), non-airborne states skipped, reset clears state |

**Key files under test:** `planner/fault_response_executor.h`

---

### test_gazebo_progress_clock.cpp — 2 tests

In Gazebo-enabled builds, verify that the startup wait expires without a
publisher and accepts a valid first sample from a delayed publisher.

### test_mission_state_tick.cpp — 69 tests

**What it tests:** `MissionStateTick` — per-tick FSM logic for all mission
states (PREFLIGHT, TAKEOFF, NAVIGATE, NAVIGATE_UNSTUCK, RTL, LAND) with
tracking variables.  Issue #716 added ARM-gating on FC preflight readiness
(`fc_state.armable`) and four PREFLIGHT-gate tests.  Issue #740 (epic #727
Layer 1) added the cold-start stability debounce on `armable` and four
`MissionStateTickDebounceTest` / `MissionStateTickDebounceConfigTest`
cases driven by `ScopedMockClock`.  PR #743 (review-fixes for #741) added
4 more debounce tests pinning the clock-rewind guard, retry × debounce
composition at production defaults, exact-window boundary semantics, and
the armed-transition reset path.  Issue #740 Layer 4 added the post-ARM,
pre-TAKEOFF settle gate (observation-counted, RTF-immune) and four
`MissionStateTickTakeoffSettleTest` / `MissionStateTickTakeoffSettleConfigTest`
cases.

| Suite | Tests | What is validated |
|-------|-------|-------------------|
| `MissionStateTickTakeoffResultTest` | 16 | Outcome and altitude delivery order, independent altitude freshness, outcome and altitude deadlines, home-pose readiness, FC-initiated RTL during confirmation and Hold renewal, and LAND priority. |
| `MissionStateTickTest` | 22 | Fresh zero-velocity setpoints during armed LOITER (#850), PREFLIGHT ARM retry, armed → TAKEOFF transition, SURVEY yaw sweep + grid promotion, waypoint reached + payload trigger, mission complete → RTL, disarm detection during NAVIGATE, NAVIGATE_UNSTUCK disarm-abort (#503), RTL disarm → IDLE, landed transition → IDLE + fault reset, land_sent guard, waypoint overshoot advances to next, survey target_yaw wrapping to [-π,π], **Issue #716 PREFLIGHT ARM gating**: waits when `fc_state.armable=false`, fires ARM on armable transition true, does not resend ARM within retry interval, handles armable true→false→true flicker without spurious re-arm |
| `MissionStateTickDebounceTest` | 7 | **Issue #740 ARM-gate stability debounce**: flicker resets the stability window (no premature ARM after EKF2 blip); continuous armable for the full window fires ARM exactly once; continuous armable below the window does not fire ARM. **PR #743 additions**: clock-rewind safety guard (false-green protection against unsigned-subtraction underflow); ARM-retry × debounce compose correctly at production defaults (no duplicate ARM within 3s retry, second ARM after 3s+); exact-window boundary semantics (3.0s == window_ns counts as elapsed); armed-transition resets `armable_first_seen_ns_` for future re-PREFLIGHT |
| `MissionStateTickDebounceConfigTest` | 1 | Zero-window config disables the debounce (preserves legacy single-tick behaviour for headless dev / non-Gazebo tests) |
| `MissionStateTickTakeoffSettleTest` | 6 | **Issue #740 Layer 4 post-ARM settle gate**: takeoff held until N consecutive settled (level + near-zero-velocity) FCState observations, fires exactly on the Nth; tilt excursion mid-window resets the counter; **velocity excursion** mid-window resets (PR #763 review); **non-finite (NaN) FC estimate** counts as excursion, isolating the `std::isfinite` guard (PR #763 review); a disarm mid-window clears the counter so a re-arm must re-accumulate the full N; **never-settles** holds PREFLIGHT indefinitely (fail-safe, escalation tracked in #718) |
| `MissionStateTickTakeoffSettleConfigTest` | 1 | `takeoff_settle_observations = 0` disables the Layer 4 gate (legacy immediate takeoff on first armed observation) |
| `MissionStateTickPreflightTimeoutTest` | 6 | **Issue #718 — PREFLIGHT timeout escalation**: Layer 1 (`armable` never stably true) AND Layer 4 (post-ARM attitude/velocity never settle) both trigger DISARM + FSM → IDLE + single-shot `FAULT_FC_PREFLIGHT_TIMEOUT` event after `preflight_timeout_s` wall-clock; WARN-log fires at `preflight_warn_s` before the timeout (escalation runway visibility); fast recovery (ARM fires within budget) does NOT trigger the timeout; the timeout WINS the timeout-vs-ARM race when both conditions are satisfied in the same tick (safety-first ordering); re-entry to PREFLIGHT after a prior timeout starts a fresh timer (outer-tick state-exit detector reset path). Drives all timing via `ScopedMockClock`. |
| `MissionStateTickPreflightTimeoutConfigTest` | 1 | `preflight_timeout_s = 0` disables the escalation entirely (legacy hold-forever behaviour preserved for headless dev configs + unit-test fixtures). |
| `MissionStateTickUnstuckTest` | 2 | NAVIGATE_UNSTUCK escalation behaviour (#503) |
| `MissionStateTickTest` | 2 | Gazebo time drives progress and backoff while paused, missing, and reset samples preserve steady command timestamps and recovery holds (#890) |
| `MissionStateTickInterruptedRecoveryTest` | 2 | A missing or rewound Gazebo clock interrupts a near-expired backoff, holds position, and replans once time returns (#890) |
| `Issue624YawRefreshTest` | 2 | Post-avoider yaw-towards-velocity refresh (#624) |

**Key files under test:** `planner/mission_state_tick.h`

---

### test_planner_stall_handler.cpp — 12 tests

**What it tests:** [`drone::planner::PlannerStallHandler`](../process4_mission_planner/include/planner/planner_stall_handler.h) — the `ThreadWatchdog::set_stuck_callback` handler installed by P4 main.cpp ([#718](https://github.com/nmohamaya/companion_software_stack/issues/718) + partial [#765](https://github.com/nmohamaya/companion_software_stack/issues/765)). Responsibilities: log diagnostic dump (LatencyProfiler snapshot + thread name) when any registered thread is detected stuck; set the `FAULT_PLANNER_STALL` event flag ONLY for the watched thread (`planning_loop` by default — other threads are logged but don't trigger LOITER escalation, they're handled by their own paths / process restart).

| Test | What is validated |
|------|-------------------|
| `ConsumeEventIsFalseInitially` | No stall events — `consume_event()` and `peek_event()` both return false |
| `WatchedThreadStallSetsEventFlag` | A stuck-event for the watched thread sets the flag; `consume_event()` returns true exactly once (single-shot semantics) |
| `NonWatchedThreadStallDoesNotSetEventFlag` | Stuck-events for OTHER threads (e.g. `fc_state_subscriber`) get logged but do NOT raise `FAULT_PLANNER_STALL` — only `planning_loop` escalates to LOITER |
| `MultipleStuckEventsLatchToSingleConsume` | 3 stuck-events collapse to one `consume_event()` returning true (intentional: FaultManager's escalation-only policy handles persistence, no need to re-raise each tick) |
| `DiagnosticDumpWithProfilerDoesNotCrash` | The LatencyProfiler-snapshot dump path (called with a non-null profiler) runs cleanly — no exceptions, no asan trips |
| `MakeCallbackProducesValidStuckCallback` | The callback object returned by `make_callback()` correctly captures the handler (the watchdog scan thread fires the callback; the handler must outlive it) |
| `ConsumeEventIsThreadSafeAcrossWatchdogAndPlanningLoop` | The `std::atomic<bool>` with explicit acquire/release ordering keeps the setter-thread (watchdog scan) + consumer-thread (planning loop) coherent under 1000-iteration contention |
| `TraceCapturerInvokedWithBeatTidAndName` (#765 PR 2) | When a `TraceCapturer` is injected, `on_stuck()` calls it with the stuck thread's `beat.tid` + name; the watched-thread fault still fires |
| `NoCapturerInstalledIsSafe` (#765 PR 2) | Default path (no capturer) does not crash; escalation still runs |
| `CapturerNotCalledWhenTidIsZero` (#765 PR 2) | A `beat.tid==0` (unregistered/synthetic) never reaches the capturer — guards `tgkill(0)` |
| `NonWatchedThreadStillTracedButNoFault` (#765 PR 2) | A non-watched stuck thread IS traced (the trace is the load-bearing diagnostic regardless of thread) but does NOT raise the planner-stall fault |
| `CapturerFailureDoesNotBlockEscalation` (#765 PR 2) | A capturer returning a failure status (kTimeout) does NOT suppress FAULT_PLANNER_STALL — escalation is independent of capture outcome |

**Why these tests matter:** The handler is the bridge between `ThreadWatchdog` (fires on the scan thread) and `FaultManager` (consumes on the planning loop thread). The atomic ordering MUST be right or stall events get lost in the race; the watched-thread filter MUST be right or every stuck thread escalates to LOITER (which is wrong — non-planner threads have their own recovery paths). Pre-#718, the watchdog only logged on stuck-detection — there was no escalation. This handler is the first time a stuck `planning_loop` actually triggers a fault response. PR 2 (#765) adds the injectable stack-trace capturer so `on_stuck()` records WHERE the thread is wedged.

**Still deferred from #765 acceptance** (tracked in the issue): mutex-snapshot ("which locks does the stuck thread hold" — needs codebase-wide instrumented mutex wrappers). Stack-trace capture itself is DONE (PR 1 #782 + this PR's wiring).

**Key files under test:** `process4_mission_planner/include/planner/planner_stall_handler.h`, `common/util/include/util/thread_watchdog.h`, `common/util/include/util/latency_profiler.h`

---

### test_clock_migration_767.cpp — 3 tests

**What it tests:** Documentation tests for the [#767](https://github.com/nmohamaya/companion_software_stack/issues/767) tactical clock migration (sub-issue of clock-modernisation epic [#766](https://github.com/nmohamaya/companion_software_stack/issues/766)). Three production sites were migrated from direct `std::chrono::steady_clock::now()` to `drone::util::get_clock()` so they share a clock domain with the existing `get_clock()` consumers and with future `MockClock` / `GazeboSimClock` ([#769](https://github.com/nmohamaya/companion_software_stack/issues/769)) / `FCSystemTimeClock` ([#770](https://github.com/nmohamaya/companion_software_stack/issues/770)) backends:

1. P3 cosys-passthrough pose stamp at `process3_slam_vio_nav/src/main.cpp:376` (producer of `pose.timestamp_ns`).
2. P5 `fc_tx_thread` uses the injectable monotonic clock for trajectory freshness, heartbeat replay and the switch to Hold.
3. P4 pose-staleness consumer at `process4_mission_planner/src/main.cpp:887` (the inline `now_ns` feeding both the SAFETY-CRITICAL inline staleness check at line 891 and `FaultManager.evaluate(... now_ns ...)` at line 943).

**Honest scope statement.** These tests do NOT regression-lock the migrated production lines — the sites are inside long thread loops that aren't extracted into separately-linkable functions, so a unit test cannot detect a revert from `get_clock()` back to `steady_clock::now()` at any specific call site. The PR review for #767 surfaced this gap (review-test-quality + Copilot, multiple-agent agreement); the honest framing here is documentation, not pretend-regression-lock. Real call-site coverage would need a static text-grep CI gate (tracked under the bulk-migration enforcement issue), an integration test running each process with mockable instrumentation, or a refactor extracting the time source into a separately-testable seam. All three are out of scope for the tactical migration tracked here.

| Suite / Test | What is verified |
|--------------|------------------|
| `ClockMigration767Test::P3PoseStampReadsActiveClock` | `pose.timestamp_ns = get_clock().now_ns()` reads the active clock — picks up `ScopedMockClock` initial value and advances on `advance_ms()`. Demonstrates the producer-side abstraction works. |
| `ClockMigration767Test::P4FaultManagerStaleCheckIsMockClockDriven` | **End-to-end producer (P3 stamp) ↔ consumer (P4 `FaultManager.evaluate`) coherence.** The actual `FaultManager` code path is exercised — not the inline check in P4 main.cpp's loop, which is not extracted. Drives `FAULT_POSE_STALE` from inactive to active via `advance_ms(501)` against the configured 500 ms `pose_stale_timeout_ns`. This is the architectural unlock — pre-migration the consumer's `now_ns` was raw `steady_clock`, so this end-to-end mock-clock scenario was impossible. |
| `ClockMigration767Test::P5HeartbeatStaleBoundIsMockClockDriven` | Mirrors the production heartbeat wiring with the **production constants** (`kHeartbeatPeriod{40}` and `kMaxHeartbeatStaleMs{5000}` from `process5_comms/src/main.cpp:154-155`). Drives `None → Send → SuppressStale` through `advance_ms(50)` + `advance_ms(4'951)` in microseconds. Pre-migration this gate was only exercisable via `sleep_for(>5'001 ms)` — CI-hostile. |

**Why these tests matter:** Pre-migration the producer/consumer sides of the pose-staleness fault path used different clock APIs — coherent in production (both reduce to the same syscall) but split under any future MockClock / GazeboSimClock backend. The P4 staleness test specifically demonstrates the end-to-end mock-clock coherence the migration was added to enable. The heartbeat test uses production constants so a future regression that changes the production threshold without updating the test will fail.

**Key files under test:** `process3_slam_vio_nav/src/main.cpp`, `process5_comms/src/main.cpp`, `process4_mission_planner/src/main.cpp`, `process4_mission_planner/include/planner/fault_manager.h`, `process5_comms/include/comms/heartbeat_decision.h`, `common/util/include/util/iclock.h`

---

### test_obstacle_avoider_3d.cpp — 40 tests

**What it tests:** ObstacleAvoider3D — 3D repulsive field with velocity prediction,
factory registration (including `"potential_field_3d"` alias), name accessor, vertical gain,
path-aware mode, Euclidean-magnitude clamp, close-regime path-aware bypass (Issue #503),
per-class config overrides (Epic #519), OOB class_id safety, Result<>-based factory errors,
brake-in-close-regime forward-component cancellation (Issue #513), multi-obstacle interference,
and NaN obstacle-position guards. PR #712 removed 12 dead-weight tests (post-correction final
clamp + AABB-aware distance) after empirical sweep showed Cosys scenario 33 passes without them.

| Suite | Tests | What is validated |
|-------|-------|-------------------|
| `ObstacleAvoider3DTest` | 7 | No objects pass-through, stale objects ignored, close object repels in XYZ, low confidence ignored, correction clamped, prediction shifts repulsion, NaN pose pass-through |
| `ObstacleAvoiderFactory` | 4 | `"3d"` registered, `"obstacle_avoider_3d"` registered, `"potential_field_3d"` registered, unknown returns Result error |
| `ObstacleAvoider3DTest` | 2 | Name is correct, convenience constructor |
| `ObstacleAvoider3DTest` | 1 | Very close object (< 0.1m) produces maximum repulsion (dead zone fix) |
| `ObstacleAvoider3DTest` | 2 | `vertical_gain=0` eliminates Z repulsion, `vertical_gain=1` produces Z repulsion |
| `ObstacleAvoider3DTest` | 5 | Path-aware mode: strips backward repulsion, preserves lateral, preserves same-direction, no Z-leak when vertical_gain=0, disabled fallback |
| `ObstacleAvoider3DTest` | 3 | Euclidean-magnitude clamp (not per-axis), close-regime bypass pushes opposite planner, bypass hysteresis prevents flip-flop (Issue #503) |
| `ObstacleAvoider3DTest` | 3 | Per-class influence radius (PERSON vs TRUCK at same distance), per-class confidence threshold (DRONE filtered at 0.5 when threshold=0.8), per-class prediction dt (BUILDING stationary vs DRONE aggressive prediction) (Epic #519) |
| `ObstacleAvoider3DTest` | 1 | Config-driven constructor loads per-class from JSON (PERSON influence=3.0, default=5.0) |
| `ObstacleAvoider3DTest` | 1 | OOB class_id (255) is safely skipped — no repulsion applied |
| `ObstacleAvoider3DTest` | 8 | `brake_in_close_regime` (Issue #513): cancels forward velocity component when in close regime, disabled leaves forward motion, linear proximity scaling, no effect outside close regime, obstacle-behind skips cancel but applies scale, min-brake-scale floor, hysteresis-exit disengages brake, zero-velocity input produces no NaN |
| `ObstacleAvoider3DTest` | 1 | Brake trace identifies the nearest predicted obstacle and its sensor provenance (#889) |
| `ObstacleAvoider3DTest` | 1 | Multi-obstacle interference still satisfies brake-arbitration safety contract |
| `ObstacleAvoider3DTest` | 1 | NaN obstacle position guarded and skipped (no propagation into `sqrt(dx²+dy²+dz²)`) |

**Key files under test:** `planner/obstacle_avoider_3d.h`, `planner/iobstacle_avoider.h`

---

### test_dstar_lite_planner.cpp — 125 tests

**What it tests:** D* Lite incremental path planner — occupancy grid basics (including
Issue #635 static-cell TTL + Issue #636 promotion-state reset + HD-map immunity + radar
promotion bypass + SAFETY-CRITICAL landing-pause override), change tracking, D* Lite
search algorithm, incremental replanning, wall-clock timeout, Z-band constraint,
km reinit, `DStarLitePlanner` integration (including snap-fallback/snap-accessor/snap-
invalidation), grid cell hashing, factory registration, fallback behaviour (Issue #237
keep-last-good-path + Issue #698 cached-path validation hover, both updated in PR #725),
hover-fallback counter (Issue #645), and pure-pursuit look-ahead.

| Suite | Tests | What is validated |
|-------|-------|-------------------|
| `OccupancyGrid3DTest` | 10 | Empty grid, world↔grid round-trip, in-bounds check, obstacle inflation, low-confidence skip, clear resets, configurable min_confidence threshold, default min_confidence backward compat, radar-confirmed promotion with configurable radar_promotion_hits, promotion suppression near static cells |
| `GridCellHashTest` | 2 | Different cells → different hashes, same cell → same hash |
| `ChangeTrackingTest` | 4 | New cell insertions recorded, expired cells recorded, drain clears buffer, static obstacle changes tracked |
| `DStarLiteSearchTest` | 6 | Trivial start=goal, straight line path, 3D obstacle detour, unreachable goal → direct fallback, blocked start BFS escape, out-of-bounds goal |
| `DStarLiteIncrementalTest` | 4 | New obstacle on path triggers replan (no occupied waypoints), obstacle removed shortens path, goal change reinitialises, drone movement updates km |
| `DStarLiteTimeoutTest` | 2 | Max search time enforced, fallback on timeout |
| `DStarLiteIntegrationTest` | 6 | Plan returns valid cmd, goal snapping works, EMA smoothing, speed ramping near target, update obstacles integration, factory registered |
| `DStarLiteNameTest` | 1 | Name is "DStarLitePlanner" |
| `GridPlannerConfigTest` | 1 | cell_ttl_s propagates through config to OccupancyGrid3D (cells expire after configured TTL) |
| `DStarLiteQueueTest` | 3 | Large grid with obstacles completes within timeout, incremental replan after obstacle insertion, planner returns valid cmd while meeting timing budget |
| `DStarLiteZBandTest` | 4 | Z-band constraint reduces search space, disabled Z-band searches full 3D, different start/goal altitudes compute correct band, km reinit prevents key churn after drone movement |
| `PathPlannerFactory` | 2 | Factory creates D* Lite, unknown backend throws |
| `CachedPathValidationTest` | 8 | Clear and blocked cache with backward detours and failed searches, both on the same plane and after descent (#881) |
| `ConsumedSnapPathTest` | 2 | After arrival at the old snap, accept a backward detour to the new snap or hover if the search fails (#881) |
| `Issue821PlannerDiag` | 3 | No-path result increments the no-path counter; the shadow-A* probe leaves the returned trajectory byte-identical (diagnostics on vs off → identical `valid`/velocity/`target_yaw`/`yaw_rate`); goal-flip counts as a re-init |
| `Issue824FloodGuard` | 3 | Checks the optional radius cap and verifies the default route clears a large single-track radar obstacle |

**Key files under test:** `planner/dstar_lite_planner.h`, `planner/occupancy_grid_3d.h`, `planner/grid_planner_base.h`, `planner/planner_factory.h`

---

## P5 — Comms

### test_comms_heartbeat.cpp — 17 tests

Covers trajectory age at the source, periodic replay before the deadline,
Hold at the deadline, rejected Hold retries, continued Hold after planner
input resumes, and fresh motion after a new successful arm. Transmit-loop
tests cover rejected LAND and RTL with no stop packet, commands after a
planner restart, stale command rejection and planner escalation after a short
comms Hold. TAKEOFF outcomes correlate to the original command. Recovery
Hold retries suspend trajectories and yield to LAND or FC-initiated RTL.


### test_comms.cpp — 13 tests

**What it tests:** `MavlinkSim` (simulated MAVLink FC link) and `GCSLink`
(ground control station link).

| Suite | Tests | What is validated |
|-------|-------|-------------------|
| `MavlinkSim` | 8 | Connection lifecycle, trajectory send requires connection, heartbeat battery drain simulation, arm/disarm, mode change, ground speed from trajectory |
| `GCSLink` | 5 | Connection lifecycle, telemetry send requires connection, initial poll → no command, `GCSMessageType` enum values |

**Key files under test:** `comms/mavlink_sim.h`, `comms/gcs_link.h`

---

## P6 — Payload Manager

### test_payload_manager.cpp — 9 tests

**What it tests:** `GimbalController` — simulated 2-axis gimbal servo.

| Suite | Tests | What is validated |
|-------|-------|-------------------|
| `GimbalController` | 9 | Initial state (zeroed), init success, pitch clamp [-90°, 30°], yaw clamp [-180°, 180°], smooth motion (rate-limited, not instant jump), recording start/stop toggle, image capture returns true when initialised |

**Key files under test:** `payload/gimbal_controller.h`

---

## P7 — System Monitor

### test_system_monitor.cpp — 36 tests

**What it tests:** System resource monitoring via Linux `/proc` filesystem.

| Suite | Tests | What is validated |
|-------|-------|-------------------|
| `SysInfo` | 11 | `CpuTimes` struct arithmetic (total/active), parsing `/proc/stat`, CPU usage percentage, zero-delta edge case, memory info, thermal zone reading, process enumeration |
| `ISysInfo` | 15 | ISysInfo interface abstraction — LinuxSysInfo (name, CPU, memory, thermal, process alive, repeated reads), MockSysInfo (name, injected values), JetsonSysInfo (name, thermal zones, millideg conversion), SysInfoFactory (platform detection, config override) |
| `ProcessMonitor` | 10 | IProcessMonitor threshold monitoring — default/custom thresholds, CPU/memory/thermal alerts, battery voltage/remaining, critical battery, overlapping thresholds |

**Key files under test:** `monitor/sys_info.h`, `util/isys_info.h`, `util/linux_sys_info.h`, `util/mock_sys_info.h`, `util/jetson_sys_info.h`, `util/sys_info_factory.h`, `monitor/iprocess_monitor.h`

---

### test_process_manager.cpp — 17 tests (+ test_crasher helper binary)

**What it tests:** `ProcessManager` — the Phase 3 process supervisor that
fork+exec's child processes, detects crashes via `waitpid(WNOHANG)`, and
restarts them with exponential backoff.  This is the most complex test file
in the project because it exercises *real OS-level process lifecycle*:
fork, exec, signals, zombie reaping, and PID management.

**test_crasher binary:**  A purpose-built ~50-line binary that behaves
differently based on its CLI argument: `exit0` (clean exit), `exit1`
(error exit), `crash` (raises SIGSEGV), `hang` (sleeps forever), or
`sleep_N` (sleep N seconds then exit).  This avoids testing the
supervisor against the real stack — every crash/exit mode is
deterministic and fast.

| Suite | Tests | What is validated | Why it catches bugs |
|-------|-------|-------------------|--------------------|
| `ProcessManagerTest` | `AddProcess` | Process registration, name + binary path stored correctly | Catches `safe_name_copy` truncation or buffer layout errors |
| | `FindByName` | Name-based lookup returns correct pointer; missing name → `nullptr` | Validates the linear scan doesn't go OOB or match substrings |
| | `NameTruncation` | 64-char name truncated to 31 + `\0` | Prevents buffer overflows in the 32-byte `name` field |
| | `LaunchSingleCleanExit` | fork+exec, PID > 0, state RUNNING; after exit → reaped, exit code 0 | Validates the core fork+exec+waitpid path works end-to-end |
| | `LaunchAllProcesses` | Two processes launched, distinct PIDs, both RUNNING | Catches iterator bugs when launching multiple children |
| | `LaunchUnknownProcessFails` | `launch("nonexistent")` returns false | Prevents silent failure on typo'd process names |
| | `StopGraceful` | SIGTERM → process exits → state STOPPED, pid reset to -1 | Validates graceful shutdown path; catches stale PID bugs |
| | `StopAllMultipleProcesses` | `stop_all()` stops both children; all pids -1 | Catches partial-stop bugs (e.g. break after first child) |
| | `DetectErrorExit` | Child exits with code 1 → death callback fires with code=1, state=RESTARTING | Validates `WIFEXITED` / `WEXITSTATUS` decoding in `reap_children()` |
| | `DetectCrash` | Child raises SIGSEGV → callback fires with signal=SIGSEGV, `was_signaled=true` | Validates `WIFSIGNALED` / `WTERMSIG` decoding.  Uses polling loop (100ms × 20) because SIGSEGV + core dump can take 500ms–1.5s |
| | `TickIgnoresAliveChild` | Long-running child still RUNNING after `tick()` | Ensures `waitpid(WNOHANG)` doesn't spuriously reap live children |
| | `MaxRestartsExhausted` | After `max_restarts` restart attempts → state FAILED, no more restarts | Catches the bug where `restart_count` never increments (fixed: increment before state transition) |
| | `BackoffIncreases` | After first crash → state RESTARTING; immediate `tick()` does NOT re-launch (backoff not elapsed) | Validates exponential backoff timing; catches immediate-restart storms |
| | `ExternalKillDetected` | External `kill(pid, SIGKILL)` → supervisor detects death, records `SIGKILL` | Simulates OOM-killer or manual intervention; validates signal recording |
| | `FullSupervisorCycle` | Launch 2 children → kill one → tick detects + schedules restart → backoff elapses → tick re-launches with new PID → stop all | End-to-end integration: exercises the full supervisor loop including restart with fresh PID |
| | `StateToString` | `to_string()` for all 4 `ProcessState` enum values | Guards against missing cases after adding new states |
| | `NoZombieProcesses` | Launch + reap 3 times → `pid == -1` after each reap | Validates `waitpid` is called for every child; prevents zombie accumulation |

**Bugs found during development (caught by these tests):**

1. **`restart_count` never incremented** — `MaxRestartsExhausted` failed
   because `launch_one()` set state to `RUNNING` *before* checking
   `if (state == RESTARTING)` to increment the counter.  The fix: move
   the increment before the state transition.

2. **uint64_t underflow in cooldown calculation** — `now_ns` was captured
   once at the top of `tick()`, but `started_at_ns` was set later by
   `launch_one()`.  The subtraction `now_ns - started_at_ns` wrapped to
   a huge positive value, falsely triggering "stable for 60s" and
   resetting the restart counter.  Fixed by adding a `continue` after
   the RESTARTING→launch path and capturing `now_ns` fresh per-process.

3. **DetectCrash flaky at 300ms** — SIGSEGV + core dump latency
   exceeded the original 300ms sleep.  Fixed with a polling loop
   (100ms × 20 = up to 2s), which is both more robust and exits early
   in the common case (~200ms for clean SIGSEGV, ~1.3s with core dump).

**Key files under test:** `monitor/process_manager.h`  
**Test support binary:** `tests/test_crasher.cpp` (built as `bin/test_crasher`)

---

## Watchdog — Thread Heartbeat

### test_thread_heartbeat.cpp — 27 tests

**What it tests:** Phase 1 of the Process & Thread Watchdog (Epic #88,
Issue #89).  Three layers:

1. **`ThreadHeartbeat`** struct — the per-thread data record
2. **`ThreadHeartbeatRegistry`** — singleton that manages up to
   `kMaxThreads` heartbeat slots with atomic touch timestamps
3. **`ScopedHeartbeat`** — RAII wrapper for register + auto-touch
4. **`ThreadWatchdog`** — background scanner that detects stuck threads
   (no heartbeat within `stuck_threshold`) and fires callbacks

| Suite | Tests | What is validated | Why it catches bugs |
|-------|-------|-------------------|--------------------|
| `ThreadHeartbeatTest` | `DefaultValues` | Struct zero-initialised: name empty, timestamp 0, not critical, tid 0 | Catches uninitialised memory in the heartbeat slot |
| | `CopyPreservesFields` | Copy constructor copies name, atomic timestamp, critical flag, tid | Validates the custom copy ctor for `std::atomic<uint64_t>` (atomics are not default-copyable) |
| | `RegisterCapturesTidOfRegisteringThread` | Worker thread registers → snapshot tid == worker's `gettid()` | Issue #765: StackTraceCapture needs the kernel tid to signal the stuck thread; catches registration running on the wrong thread |
| | `ResetForTestingClearsTid` | Reset → fresh registration carries the fresh thread's tid only | Prevents stale tids leaking across test fixtures |
| | `RegisterSingle` | Returns valid handle, count = 1 | Basic registration path |
| | `RegisterMultiple` | 3 registrations → 3 unique handles, count = 3 | Catches slot index collision |
| | `RegisterOverflowReturnsSentinel` | After `kMaxThreads` registrations → next returns `kInvalidHandle` | Prevents OOB write when registry is full |
| | `TouchUpdatesTimestamp` | Touch sets `last_touch_ns` > 0 | Validates the `steady_clock` timestamp path |
| | `TouchMonotonicallyIncreases` | Two touches 1ms apart → ts2 > ts1 | Catches stale/cached clock reads |
| | `TouchWithGraceBumpsTimestampForward` | `touch_with_grace(10s)` → timestamp jumps ~10s ahead | Validates the grace period mechanism (used for slow init phases like model loading) |
| | `SnapshotReturnsAll` | Snapshot contains all registered threads with correct names/flags | Validates the deep-copy snapshot path |
| | `SnapshotIsDeepCopy` | Touching after snapshot doesn't alter the returned snapshot | Catches aliased references to the live registry |
| | `TouchInvalidHandleIsSafe` | Touch with `kInvalidHandle`, `kMaxThreads`, `kMaxThreads+100` → no crash | Bounds-check validation; run under ASan to catch OOB |
| | `NameTruncation` | 50-char name → stored as 31 + `\0` | Prevents buffer overflow in the 32-byte name field |
| | `CriticalFlagPreserved` | Critical vs non-critical threads retain their flag after registration | Catches flag confusion in slot assignment |
| | `ScopedHeartbeatRegisters` | RAII wrapper registers + reports valid handle | Tests the convenience wrapper |
| | `ScopedHeartbeatCritical` | `ScopedHeartbeat("crit", true)` → critical flag set | Validates critical-flag forwarding |
| | `ScopedHeartbeatTouch` | `hb.touch()` → timestamp > 0 | Tests the RAII touch path |
| | `ScopedHeartbeatTouchWithGrace` | `hb.touch_with_grace(5s)` → timestamp jumps ~5s | Tests grace period through RAII wrapper |
| | `WatchdogHealthyThreadNotFlagged` | Actively touching thread for 500ms → callback never fires, `get_stuck_threads()` empty | Core negative test: healthy threads must not trigger alerts |
| | `WatchdogStuckThreadTriggersCallback` | Thread not touched for 500ms (threshold=200ms) → callback fires with correct name | Core positive test: stuck thread detection |
| | `WatchdogGracePeriodSuppressesCallback` | `touch_with_grace(5s)` → 500ms wait → no callback despite 200ms threshold | Validates that grace periods suppress false positives during slow operations |
| | `WatchdogCriticalFlagPropagated` | Stuck critical thread → callback receives `is_critical=true` | Ensures criticality reaches restart/alert logic |
| | `WatchdogIgnoresUnstartedThread` | Registered but never touched (ts=0) → no callback | Prevents false positives for threads that haven't started yet |
| | `WatchdogMultipleThreadsMixed` | 1 healthy + 1 stuck → only stuck fires callback | Validates per-thread independent evaluation |
| | `ConcurrentRegisterAndTouch` | 8 threads register + touch 100× concurrently → all registered, all timestamps > 0 | TSan-targeted: catches data races in the atomic slot array |
| | `ConcurrentTouchAndSnapshot` | Writer thread touches rapidly while reader takes 1000 snapshots → no torn reads | TSan-targeted: validates that snapshot copies are safe under contention |

**Key files under test:** `util/thread_heartbeat.h`, `util/thread_watchdog.h`

---

## Watchdog — Stuck-Thread Stack-Trace Capture

### test_stack_trace_capture.cpp — 10 tests

**What it tests:** Issue #765 — `StackTraceCapture`, the SIGUSR1-based
stack-trace capture of stuck threads.  The watchdog thread signals the
stuck thread via `tgkill`; the async-signal-safe handler claims an
exclusive write slot (`kRequested→kBusyWriting`), writes a raw
`backtrace()` into a static buffer, stamps its writer-tid, and publishes
`kDone`; the watchdog validates the writer-tid and symbolises+logs.
Covers the full lock-free state machine `{kIdle → kRequested →
kBusyWriting → kDone | kTimedOut}` including its subtle paths (late
handler after timeout, slot reclamation, concurrent-capture rejection,
rate-limit on the timeout path).

| Suite | Tests | What is validated | Why it catches bugs |
|-------|-------|-------------------|--------------------|
| `StackTraceCaptureTest` | `InstallIsIdempotent` | Second `install()` returns true, no double-install | Catches double-`sigaction` misbehaviour; config fixed at first install (no refresh race) |
| | `CaptureOnLiveSpinningThread` | Spinning thread → `kOk`, symbolised frames logged | Happy path: signal delivery + handler + symbolisation |
| | `CaptureOnThreadBlockedInCvWait` | Thread in `condition_variable::wait` → `kOk` | Validates capture of futex-blocked threads (SA_RESTART semantics) |
| | `TimeoutWhenTargetMasksSigusr1` | Target masks SIGUSR1 (deterministic D-state stand-in) → `kTimeout` | The likely real #765 scenario: signal cannot be delivered |
| | `TimedOutSlotIsReclaimedByNextCapture` | After a never-arriving handler, capture of a healthy thread → `kOk` | **Wedge-bug regression**: without leftover-slot reclamation, all later captures return `kBusy` forever |
| | `LateHandlerAfterTimeoutDoesNotCorruptNextCapture` | Late handler runs (positively confirmed) yet slot stays `kTimedOut`; next capture → `kOk` | **TOCTOU regression (#765 review #1)**: late handler must lose the `kRequested→kBusyWriting` CAS and write nothing — non-vacuous, asserts the lost-slot branch |
| | `RateLimitAppliesToTimeoutPathNotJustSuccess` | Two captures of a wedged (masked) tid → `kTimeout` then `kRateLimited` | **Regression (#765 review #2)**: a D-state thread must not be re-signalled every ~1 s forever |
| | `DeadTidReturnsSignalSendFailed` | tid outside our thread group → `kSignalSendFailed` (ESRCH) | Stale-heartbeat-slot path (slots are never unregistered) |
| | `RateLimitSuppressesRepeatCaptureUntilIntervalElapses` | Immediate re-capture → `kRateLimited`; after mock-clock +31 s → `kOk` | Watchdog callback fires every ~1 s while stuck — floor prevents log storms |
| | `RateLimitIsPerThread` | Thread B unaffected by thread A's floor | Catches a global (rather than per-tid) limiter regression |

Sanitizer handling: wait budgets ×8 under ASan/TSan/UBSan
(`test_helpers.h::is_sanitizer_build()`); correctness assertions never
skipped.  The `kNotInstalled` and `kBusy` branches are intentionally not
unit-tested — both are unreachable under the single-consumer contract
(process-wide signal disposition cannot be reverted between tests;
concurrent callers are forbidden) — see the fixture/handler comments.

**Key files under test:** `util/stack_trace_capture.h`,
`util/thread_heartbeat.h` (tid plumbing)

---

## Watchdog — Thread Health Publisher

### test_thread_health_publisher.cpp — 16 tests

**What it tests:** Phase 2 of the Process & Thread Watchdog (Epic #88,
Issue #90).  Two components:

1. **`ThreadHealth`** struct — fixed-layout IPC-transportable snapshot
   of up to 16 thread health entries per process
2. **`ThreadHealthPublisher`** — bridge that reads the heartbeat registry
   + watchdog stuck list and produces `ThreadHealth` for cross-process
   visibility

Uses a `MockPublisher` that captures the last published `ThreadHealth`
without needing a real Zenoh backend.

| Suite | Tests | What is validated | Why it catches bugs |
|-------|-------|-------------------|--------------------|
| `ThreadHealthStruct` | `TrivialCopyable` | `static_assert` that struct is trivially copyable | Guarantees safe IPC serialisation |
| | `ThreadHealthEntryTrivialCopyable` | `static_assert` for `ThreadHealthEntry` | Same guarantee for the per-thread sub-struct |
| | `DefaultValues` | Zero-initialised: `num_threads=0`, `timestamp_ns=0`, all entries healthy, names empty | Catches uninitialised SHM reads |
| | `MaxTrackedThreadsIs16` | `kMaxTrackedThreads == 16` | Documents the compile-time contract |
| | `ProcessNameFits31Chars` | 30-char name stored correctly in 32-byte field | Buffer size validation |
| `ThreadHealthPublisherTest` | `ZeroThreadsPublishesEmptySnapshot` | With no registered threads → publishes `num_threads=0`, process name set, timestamp > 0 | Validates the empty path doesn't crash or leave garbage |
| | `SingleThreadPopulatesCorrectly` | 1 critical thread → snapshot has correct name, critical flag, healthy=true, non-zero timestamp | End-to-end single-thread path |
| | `MultipleThreadsPopulateCorrectly` | 3 threads with mixed criticality → all 3 appear in snapshot with correct flags | Validates iteration over multiple heartbeat slots |
| | `StuckThreadMarkedUnhealthy` | Thread not touched for 120ms (threshold=50ms) → `healthy=false` in snapshot | The report applies the watchdog threshold |
| | `ClassifiesSampledHeartbeatsWhileDiagnosticsAreBlocked` | At threshold, just past it, and after a new beat | The published flags reflect the sampled ages while the diagnostic scan is blocked |
| | `HealthyThreadMarkedHealthy` | Thread touched recently (within 200ms threshold) → `healthy=true` | Negative case: ensures healthy threads aren't falsely flagged |
| | `MaxThreadsSaturates` | 16 threads registered → `num_threads=16`, all timestamps set | Boundary test at `kMaxTrackedThreads` |
| | `TimestampIsMonotonic` | Two publishes 1ms apart → `ts2 > ts1` | Catches stale snapshot timestamps |
| | `MultiplePublishCallsWork` | 5 sequential publishes → count = 5, no crash | Validates idempotent publish path |
| | `TwoThreadIntegration` | 1 active + 1 stuck thread → snapshot shows healthy + unhealthy correctly | Full integration: heartbeat registry + watchdog + publisher in one test |
| | `ProcessNameTruncatesGracefully` | 52-char process name → truncated to 31 + `\0`, no overflow | Prevents buffer overflow in the SHM struct |

**Key files under test:** `ipc/ipc_types.h` (`ThreadHealth`, `ThreadHealthEntry`), `util/thread_health_publisher.h`

---

## Watchdog — Restart Policy

### test_restart_policy.cpp — 17 tests

**What it tests:** Phase 4 of the Process & Thread Watchdog (Epic #88,
Issue #92).  Three components:

1. **`RestartPolicy`** struct — per-process restart parameters with
   exponential backoff calculation and thermal gate logic
2. **`StackStatus`** enum — NOMINAL / DEGRADED / CRITICAL with string
   conversion
3. **`ProcessConfig`** struct — JSON-deserialisable per-process configuration
   including policy overrides, launch dependencies, and cascade targets

| Suite | Tests | What is validated | Why it catches bugs |
|-------|-------|-------------------|--------------------|
| `RestartPolicy` | `BackoffDoublesEachAttempt` | Backoff doubles: 500 → 1000 → 2000 → 4000ms | Validates exponential scaling |
| | `BackoffCapsAtMax` | Backoff at attempt 20 capped at `max_backoff_ms` | Catches unbounded backoff overflow |
| | `BackoffWithLargeInitial` | 10000ms initial → caps at 30000ms correctly | Edge case for large starting values |
| | `BackoffFirstAttemptEqualsInitial` | Attempt 0 returns `initial_backoff_ms` | Validates off-by-one in shift |
| | `ThermalGateBlocksAtThreshold` | `thermal_gate=3`, zone=3 → blocked | Boundary condition: "at threshold means blocked" |
| | `ThermalGateZeroAlwaysBlocks` | `thermal_gate=0`, zone=0 → blocked | Ensures gate=0 means "always block" |
| | `ThermalGateFourNeverBlocks` | `thermal_gate=4`, zone=3 → not blocked | Gate=4 means "never block" (max zone is 3) |
| | `ThermalGateAtHot` | `thermal_gate=2`, zone=3 → blocked | Higher zone always exceeds lower gate |
| | `DefaultValues` | Default-constructed policy has expected field values | Documents the compile-time defaults |
| `StackStatus` | `ToStringCoversAllStates` | 3 enum values → correct strings | Guards against missing `to_string` cases |
| | `EnumValues` | NOMINAL=0, DEGRADED=1, CRITICAL=2 | Stable enum encoding for SHM transmission |
| `ProcessConfig` | `FromJsonFullConfig` | Full JSON → all fields parsed correctly | End-to-end JSON deserialization |
| | `FromJsonMissingFieldsUseDefaults` | Empty JSON → uses `RestartPolicy` defaults | Validates fallback behaviour |
| | `FromJsonPartialConfig` | Partial JSON with only some fields → correct merge | Selective override without breaking defaults |
| | `FromJsonEmptyArrays` | Empty `launch_after` / `restart_cascade` arrays → empty vectors | Edge case: explicit empty arrays |
| | `FromJsonInvalidArrayElementsIgnored` | Non-string elements in arrays → silently skipped | Robustness against bad config data |
| | `LoadFromDefaultJsonFile` | Loads `config/default.json`, validates comms=critical, slam=critical, video=non-critical | Integration: real config matches expectations (absolute path via PROJECT_CONFIG_DIR compile definition) |

**Key files under test:** `util/restart_policy.h`

---

## Watchdog — Process Graph

### test_process_graph.cpp — 27 tests

**What it tests:** Phase 4 of the Process & Thread Watchdog (Epic #88,
Issue #92).  The `ProcessGraph` class implements a dual-edge directed
graph where:
- **`launch_after`** edges define startup ordering (topological sort)
- **`restart_cascade`** edges define failure propagation (BFS transitive closure)

| Suite | Tests | What is validated | Why it catches bugs |
|-------|-------|-------------------|--------------------|
| `ProcessGraph` | `EmptyGraphHasNoProcesses` | Empty graph → size 0, empty launch order | Validates zero-state |
| | `SingleProcessLaunchOrder` | Single node → appears in launch order | Minimal graph works |
| | `LinearChainLaunchOrder` | A→B→C chain → [A, B, C] order | Basic topological sort |
| | `DiamondDependencyLaunchOrder` | Diamond (A→C, B→C) → A,B before C, alphabetical tiebreak | Non-trivial DAG with multiple valid orderings |
| | `IndependentProcessesAlphabetical` | 3 independent processes → alphabetical order | Deterministic tie-breaking via `std::set` |
| | `DirectCascadeTarget` | A cascades to B → `cascade_targets("A")` = {"B"} | Basic cascade edge query |
| | `TransitiveCascadeTarget` | A→B→C cascade chain → targets(A) = {B, C} | BFS transitive closure |
| | `DeepTransitiveCascade` | 3-level chain A→B→C→D → targets(A) = {B, C, D} | Deep BFS doesn't stop early |
| | `CascadeExcludesSelf` | Source never appears in its own cascade set | Prevents infinite restart loop |
| | `NoCascadeTargets` | Process with no cascade edges → empty set | Clean "no-op" path |
| | `CascadeDoesNotFollowLaunchEdges` | launch_after edges not traversed during cascade | Edge-type separation: launch ≠ cascade |
| | `LaunchDoesNotFollowCascadeEdges` | cascade edges don't affect launch ordering | Edge-type separation: cascade ≠ launch |
| | `PerceptionCrashIsolation` | Perception crash → no cascade targets (non-critical) | ADR-004 scenario: perception isolated |
| | `CommsCrashCascade` | Comms cascades to mission_planner + payload_manager | ADR-004 scenario: comms is critical |
| | `SlamCrashCascade` | SLAM cascades to perception | ADR-004 scenario: SLAM→perception dependency |
| | `LaunchCycleDetected` | A→B→A cycle → empty launch order (logs error) | Prevents infinite loop in Kahn's algorithm |
| | `LaunchCycleValidationFails` | validate() returns false on cycles, true on DAG | Surface cycle errors to operator |
| | `DanglingReferenceFails` | Reference to non-existent process → validate() fails | Catches typos in config |
| | `DefaultEdgeTableLaunchOrder` | `populate_defaults()` → comms and mission_planner come after video_capture | ADR-004 §2.3 default wiring |
| | `DefaultEdgeTableValidates` | Default graph passes `validate()` | Ensures built-in graph is acyclic |
| | `DefaultEdgeTableHasAllProcesses` | 6 processes registered by `populate_defaults()` | Documents expected process set |
| | `CascadeTargetsSorted` | Cascade output is alphabetically sorted | Deterministic output for testing |
| | `MultipleCascadeSourcesSameTarget` | Two sources both cascade to same target → each source lists it | Fan-in cascade correctness |
| | `ProcessListSorted` | `processes()` returns sorted vector | Deterministic enumeration |
| | `LaunchDepsQuery` | `launch_deps("X")` returns correct parent set | Direct predecessor query |
| | `HasProcess` | Registered → true, missing → false | Basic membership check |
| | `SizeMatchesProcessCount` | `size()` equals number of `add_process` calls | Consistency check |

**Key files under test:** `util/process_graph.h`

---

## Utility

### test_config.cpp — 23 tests

**What it tests:** `drone::Config` JSON configuration system.

| Suite | Tests | What is validated |
|-------|-------|-------------------|
| `ConfigTest` | 23 | Load valid/invalid/missing files, typed access (`get<string>`, `get<int>`, `get<float>`, `get<bool>`), nested dot-path keys, default values, `has()` check, `section()` sub-tree, `raw()` JSON access, `load_config()` → `Result`, `require<T>()` → `Result`, `default.json` integration |

**Key files under test:** `util/config.h`

---

### test_result.cpp — 35 tests

**What it tests:** `Result<T,E>` monadic error-handling type.

| Suite | Tests | What is validated |
|-------|-------|-------------------|
| `ErrorCodeTest` | 1 | `ErrorCode` enum values, string conversion |
| `ErrorTest` | 4 | `Error` construction, equality, message access |
| `ResultTest` | 26 | Success/error construction, `ok()`/`value()`/`error()`, `value_or()`, `map()`, `and_then()`, `map_error()`, move semantics, `Result<string>`, `Result<vector>`, custom error types, `map` with void return |
| `VoidResultTest` | 4 | `Result<void, E>` specialisation — success/error, `and_then()`, `map_error()` |

**Key files under test:** `util/result.h`

---

### test_config_validator.cpp — 28 tests

**What it tests:** `ConfigSchema` startup-time config validation with
builder-pattern constraints. Includes real config validation test
(`DefaultConfigPassesAllSchemas`) using absolute path resolution, and
per-class section validation (Epic #519).

| Suite | Tests | What is validated |
|-------|-------|-------------------|
| `ConfigValidatorTest` | 22 | Required field missing → error, type mismatch → error, range constraint (`.range()`), one-of constraint (`.one_of()`), custom predicate (`.satisfies()`), optional fields, required sections, **default.json validates against all schemas** (absolute path via PROJECT_CONFIG_DIR), multiple errors collected in single pass, pre-built process schemas |
| `ConfigValidatorTest` | 4 | Per-class section validation: valid section passes, typo class name ("personn") rejected, missing section OK, `_comment` keys allowed (Epic #519) |
| `ConfigValidatorTest` | 2 | Comms startup accepts an omitted, zero, or fractional simulated RTL delay and rejects strings, booleans, null, and negative delays |

**Key files under test:** `util/config_validator.h`, `util/per_class_config.h`

---

### test_per_class_config.cpp — 13 tests

**What it tests:** `per_class_config.h` — per-class config lookup utility (Epic #519).
Maps JSON sections like `{ "default": 5.0, "person": 2.0 }` into `std::array<T, 8>`
indexed by `ObjectClass` enum values.

| Suite | Tests | What is validated |
|-------|-------|-------------------|
| `PerClassConfig` | 2 | `class_name_to_index()` — all 8 valid class names, invalid name returns -1 |
| `PerClassConfig` | 8 | `load_per_class<T>()` — all classes specified, default fallback for unspecified, no default uses fallback, missing section, unknown keys collected, `_comment` keys ignored, type mismatch falls back to compiled default, string type support |
| `PerClassConfig` | 3 | `validate_per_class_section()` — valid section clean, unknown class name detected, missing section returns empty |

**Key files under test:** `util/per_class_config.h`

---

### test_json_log_sink.cpp — 36 tests

**What it tests:** `JsonLogSink` — structured JSON logging sink for
machine-parseable log output.  Each log line is a self-contained JSON
object with ISO 8601 timestamp, level, logger name, PID, thread ID,
and message.  Tests validate format correctness, special-character
escaping, and integration with `LogConfig` and `ArgParser`.

| Suite | Tests | What is validated |
|-------|-------|-------------------|
| `JsonSinkTest` | 23 | Output is valid JSON line (single `{…}`), required fields present (`timestamp`, `level`, `logger`, `message`, `pid`, `tid`), message content preserved, all 6 spdlog levels mapped correctly, ISO 8601 format, thread ID is numeric, PID matches `getpid()`, JSON escaping for double quotes / backslash / newline / tab / CR / control chars, file output, multi-line produces multi-line NDJSON, empty + long message handling |
| `JsonSinkMtTest` | 1 | Multi-threaded sink variant produces output without corruption |
| `JsonEscapeTest` | 4 | Escape utility: plain string unchanged, all special chars escaped, empty string, Unicode passthrough |
| `FormatTimestampTest` | 2 | ISO 8601 timestamp has correct length and contains `T` separator |
| `LevelToStrTest` | 1 | All spdlog levels → human-readable string mapping |
| `LogConfigJsonTest` | 2 | `LogConfig::init()` with JSON mode doesn't crash; human mode still works |
| `ArgParserJsonTest` | 3 | `--json-logs` flag parsed correctly, default is `false`, works alongside other flags |

**Why these tests matter:** Log output is consumed by ELK/Grafana pipelines
in production.  A single missing escape (e.g., a newline in a message)
breaks every downstream JSON parser.  The escaping tests exercise each
control character individually to prevent silent pipeline failures.

**Key files under test:** `util/json_log_sink.h`, `util/log_config.h`, `util/arg_parser.h`

---

### test_latency_tracker.cpp — 20 tests

**What it tests:** `LatencyTracker` — a fixed-capacity ring-buffer
histogram for measuring IPC and processing latencies in real-time
without heap allocation.  Computes P50/P90/P99 percentiles, mean,
and min/max.

| Suite | Tests | What is validated |
|-------|-------|-------------------|
| `LatencyTrackerTest` | 20 | Default construction (empty summary), custom capacity rounded to power-of-two, record increments count, ring wraps at capacity, empty tracker returns zeroed summary, single sample → all percentiles equal, uniform data → correct P50/P90/P99, outlier shifts P99, percentiles are monotonically non-decreasing, `reset()` clears state, reset allows reuse, nanosecond → µs / ms conversion helpers, `now_ns()` returns increasing values, `log_summary_due()` with too few samples → false, enough samples → true, custom `min_samples`, wrapped buffer reports most recent data, stress test with 100k records, integration with real `steady_clock` latency |

**Why these tests matter:** Latency measurement is used in the main loop
of every process to detect performance degradation.  A bug in the
ring-buffer indexing would produce nonsensical percentiles (e.g., P50 >
P99), misguiding performance investigations.  The power-of-two
capacity test validates the bitwise-mask wrap-around that avoids
expensive modulo operations.

**Key files under test:** `util/latency_tracker.h`

---

### test_latency_profiler.cpp — 15 tests

**What it tests:** `LatencyProfiler` + `ScopedLatency` — the per-stage, thread-safe latency profiler that sits on top of `LatencyTracker` for the Epic #523 benchmark harness. Aggregates percentile stats per named stage, maintains a bounded correlation-ID-tagged trace ring, and emits a stable JSON snapshot for baseline files.

| Suite | Tests | What is validated |
|-------|-------|-------------------|
| `LatencyProfiler` | 12 | Empty-profiler guards (no stages, no traces, summaries empty); per-stage tracker population from `record()`; `reset()` clears everything; percentile correctness against injected 1..100 ns durations (p50≈50, p90≈90, p95≈95, p99≈99 ±2); trace ring preserves oldest-first ordering of correlation IDs across mixed stages; ring-overflow test (cap 4, write 10 → retains last 4; per-stage aggregates still count all 10); zero-capacity trace ring disables tracing without affecting aggregates; 4-thread × 500-record concurrent-write stress (sum = 2000, no lost updates); `to_json()` contains both `stages` and `traces` sections even when empty; JSON escapes quotes and backslashes in stage names |
| `ScopedLatency` | 3 | Records duration on destructor (MockClock 42 µs → `min_ns == 42 000`); captures `CorrelationContext::get()` at construction and ignores mid-scope changes; non-monotonic clock (time goes backward inside the scope) → duration clamped to 0 ns, not wrapped to 2^64 |

**Why these tests matter:** The profiler is consumed by every subsequent PR in the perception-v2 rewrite (`ScopedLatency` guards wrap detector/tracker/grid-update/planner-tick). If percentile math is wrong, every baseline and every regression gate is wrong. The thread-safety test catches mutex gaps at lower cost than a TSan run. The non-monotonic-clock defence exists because sign extension bugs with signed durations have bitten us before (memory: `feedback_integer_conversion_safety.md`). The overhead sub-test (`OverheadUnderBudget`) measures `ScopedLatency` cost at 10 000 empty-scope records and asserts < 5 µs per record — three orders below the 2 % of a 30 Hz tick budget.

**Key files under test:** `util/latency_profiler.h`

---

### test_latency_profiler_dump.cpp — 3 tests

**What it tests:** The profiler-wiring pattern used in `process2_perception/src/main.cpp` and `process4_mission_planner/src/main.cpp`. Exercises the end-to-end contract — simulated worker threads record via `ScopedLatency`, main() dumps `LatencyProfiler::to_json()` to disk, the file parses back cleanly, and concurrent workers land all records (no mutex / ordering bugs).

| Suite | Tests | What is validated |
|-------|-------|-------------------|
| `LatencyProfilerDump` | 3 | (1) Simulated 3-stage perception run (100 frames × `Detect`/`Track`/`Fuse`) → valid JSON on disk → parse back, per-stage counts match, percentiles non-zero; (2) Disabled-profiler path: empty `std::optional<LatencyProfiler>` means no file gets written; (3) Concurrent 6-thread × 500-record stress confirms every `ScopedLatency` record lands (total count invariant) — same shape as P2's 6 threads |

**Why these tests matter:** DR-022 permits mutex-protected `ScopedLatency` on flight-critical threads under three conditions (priority isolation, bounded hold-time, config gating). This test guards condition 3 (the `std::optional` null path actually produces zero I/O) and the lossless-record invariant (no race dropping records). Without this, a refactor that breaks the "profiler → file" pipeline would only surface during a full scenario run.

**Key files under test:** `util/latency_profiler.h`, plus the main.cpp wiring patterns in `process2_perception/` and `process4_mission_planner/`.

---

### test_gt_emitter.cpp — 13 tests

**What it tests:** `drone::benchmark::GtClassMap` (scenario-config-driven class mapping) + `to_json_line` (JSONL serialisation) — the shared layer of the ground-truth emitter (#594 / Epic #523). The Cosys backend itself needs a live AirSim server and is covered by scenario integration tests (#29, #30).

| Suite | Tests | What is validated |
|-------|-------|-------------------|
| `GtClassMap` | 8 | Empty map → every lookup is nullopt; exact-match patterns (no wildcard) hit only the literal name; trailing `*` wildcard matches any prefix; first-registered pattern wins on overlap; `load(drone::Config)` reads the `gt_class_map` section correctly; missing key → empty map (no crash); malformed entries (non-object, missing `class_id`/`class_name`) are silently dropped; `patterns()` returns the registered pattern strings in order |
| `GtEmitterJson` | 3 | `to_json_line` produces single-line JSON (no embedded newlines), parses cleanly via `nlohmann::json`, round-trips every field (timestamp, frame_sequence, camera pose, per-object class/bbox/gt_track_id/occlusion/distance_m); empty objects array serialises cleanly; class_name containing `"` and `\` characters round-trips through parse without corruption |

**Why these tests matter:** The GT emitter is consumed by every baseline-capture run (#573) and every subsequent perception-v2 PR's scoring. A silent drop on a malformed config entry, an off-by-one on wildcard matching, or a JSON-escape bug in `to_json_line` would silently corrupt the TP/FP/FN numbers the whole rewrite is measured against.

**Key files under test:** `tests/benchmark/gt_emitter.h`, `tests/benchmark/gt_emitter.cpp`. The Cosys backend (`tests/benchmark/cosys_gt_emitter.cpp`) compiles into the test target for link-coverage but is not directly exercised (needs a live AirSim server).

### test_baseline_capture.cpp — 17 tests

**What it tests:** `drone::benchmark::BaselineCapture` — the metric accumulation and JSON serialisation layer that produces `benchmarks/baseline.json` (#573 / Epic #523). Consumes the same `FrameData` / `DetectionMetrics` / `TrackingMetrics` types from #570 and latency JSON from #571.

| Suite | Tests | What is validated |
|-------|-------|-------------------|
| `BaselineCaptureTest` | 17 | Perfect detection (10 TP, precision/recall = 1.0, mean_ap = 1.0); mixed TP/FP/FN counts; per-class breakdown with class-name map; multiple scenarios in insertion order; JSON round-trip (write + load with full field verification: detection, tracking, per-class, mean_ap); latency content fidelity (parsed JSON equality, not just non-empty); tracking metrics (MOTP bounded ≈0.81, zero ID switches on stable track); tracking ID switch detection (pred track ID change); tracking fragmentation detection (track lost then reacquired); finalise unknown scenario returns false; empty scenario (all zeros); load from nonexistent path; load malformed JSON; load wrong-schema JSON; state preserved on load failure; nonexistent scenario returns nullptr; duplicate scenario name reuses existing entry |

**Why these tests matter:** The baseline is the single reference point the entire perception v2 rewrite is measured against. A serialisation bug that silently drops a field, a finalise() that miscounts TP/FP, or a load() that corrupts the class breakdown would make every subsequent delta measurement wrong — and we wouldn't notice until live testing on hardware.

**Key files under test:** `tests/benchmark/baseline_capture.h`, `tests/benchmark/baseline_capture.cpp`. Delegates to `perception_metrics.h/cpp` (#570) for the actual TP/FP/FN and MOTA/MOTP computation.

---

### test_baseline_comparator.cpp — 23 tests

**What it tests:** `drone::benchmark::compare_baselines()` and `format_comparison()` — the regression detection engine that compares a current benchmark run against a stored baseline (#572 / Epic #523). Consumes `BaselineCapture` objects from #573 and enforces configurable percentage thresholds on detection, tracking, and latency metrics.

| Suite | Tests | What is validated |
|-------|-------|-------------------|
| `BaselineComparatorTest` | 23 | Improvement passes (higher metrics → pass, metrics_checked > 0); regression beyond threshold fails (10% recall drop exceeds 5% threshold); regression within threshold passes (3% drop within 5%); exact boundary passes (current = baseline × 0.95 → pass, >= inclusive); below boundary fails (current = 0.759 < 0.76 boundary); missing scenario in current run fails; zero-valued baseline metrics skipped (all-zero input reports NOT CHECKED); latency regression fails (30% p95 increase exceeds 20% threshold); latency improvement passes (20% decrease); latency within threshold passes (15% increase within 20%); latency skips missing or unsampled stages (only valid positive p95 measurements are compared); latency malformed JSON safe (no crash or false fail); format produces Markdown table with correct columns and summary; format renders **MISSING** for absent scenarios; format renders **FAIL** for regressed metrics; extra scenario in current ignored; custom thresholds respected (strict 5% fails, relaxed 15% passes); MOTA regression detected (17.6% drop exceeds 5%); MOTP-only regression detected (MOTA stable, MOTP drops 18.75%); MOTP uses independent threshold from MOTA (relaxed motp_drop_pct passes); multiple scenarios with partial failure (one good, one regressed) |

**Why these tests matter:** This is the CI gate — a bug here either lets regressions through silently or blocks valid PRs with false alarms. The zero-baseline skip is critical because `benchmarks/baseline.json` is currently all zeros; without it, every comparison would fail. The latency defensive path tests ensure malformed/missing data doesn't crash the tool. The MOTP-specific tests caught a copy-paste bug where MOTP silently shared MOTA's threshold.

**Key files under test:** `tests/benchmark/baseline_comparator.h`, `tests/benchmark/baseline_comparator.cpp`. Also tests the CLI tool `compare_to_baseline_main.cpp` indirectly (same comparison logic). Depends on `baseline_capture.h/cpp` (#573) for `BaselineCapture` and `ScenarioBaseline` types.

---

## IPC — Cross-Process Correlation

### test_correlation.cpp — 33 tests

**What it tests:** Cross-process correlation ID support for end-to-end
request tracing across the 7-process stack.  Tests cover the full
vertical: ID generation → thread-local context → SHM message types →
wire format → JSON log output.

| Suite | Tests | What is validated |
|-------|-------|-------------------|
| `CorrelationContext` | 7 | Initial value is 0, set/get/clear, `generate()` returns non-zero, lower 32 bits monotonically increase, upper 32 bits contain PID, 1000 generated IDs are all unique |
| `ScopedCorrelation` | 3 | RAII guard sets ID on construction and restores previous on destruction, nested guards restore correctly, restores zero when outer had none |
| `CorrelationContext` (threads) | 2 | Thread isolation: each thread has independent correlation ID, multi-threaded `generate()` produces globally unique IDs |
| `IpcCorrelation` | 6 | `correlation_id` field exists and defaults to 0 in all command/status IPC types: `GCSCommand`, `FCCommand`, `TrajectoryCmd`, `PayloadCommand`, `MissionStatus` |
| `WireHeaderV2` | 5 | Header is 32 bytes, version = 3, `correlation_id` defaults to 0, correlation round-trips through set/get, full serialize → deserialize with correlation preserved |
| `WireHeaderBackcompat` | 5 | V1 (24-byte) headers still validate, V1 correlation ID = 0, V0 rejected, future version rejected, truncated V1/V2 rejected |
| `JsonCorrelation` | 4 | Correlation ID omitted from JSON log when 0, present as hex string when non-zero, `ScopedCorrelation` affects live log output, hex format is correct |

**Why these tests matter:** Correlation IDs are the primary mechanism for
tracing a single GCS command through all 7 processes.  Bugs here are
insidious: a broken ID generator produces duplicate IDs (cross-contaminated
traces), a missing field silently drops tracing for an entire message type,
and a wire format incompatibility between V1 and V2 would crash older
processes during rolling upgrades.  The backward-compatibility tests
explicitly guard against this.

**Key files under test:** `util/correlation.h`, `ipc/ipc_types.h`, `ipc/wire_format.h`, `util/json_log_sink.h`

---

## Cross-Cutting Interfaces

### test_process_interfaces.cpp — 7 tests

**What it tests:** Internal strategy interfaces used across multiple
processes — tested via their simulated backends.
Path planner and obstacle avoider tests removed in Issue #207 (covered by
`test_dstar_lite_planner.cpp` and `test_obstacle_avoider_3d.cpp`).

| Suite | Tests | What is validated |
|-------|-------|-------------------|
| `ProcessMonitorTest` | 7 | `IProcessMonitor` — Linux process monitoring interface, CPU/memory query, ISysInfo integration |

**Key files under test:** `monitor/iprocess_monitor.h`, `util/isys_info.h`

---

## P3 — SLAM / VIO

### test_feature_extractor.cpp — 11 tests

**What it tests:** `IFeatureExtractor` interface and `SimulatedFeatureExtractor` implementation.

| Suite | Tests | What is validated |
|-------|-------|-------------------|
| `FeatureExtractorTest` | 11 | Feature count, image bounds, unique IDs, deterministic replay, different-frame variation, zero-dim error path, not-triangulated initial state, diagnostics recording, factory create/throw, frame_id propagation |

**Key files under test:** `slam/ifeature_extractor.h`

### test_stereo_matcher.cpp — 14 tests

**What it tests:** `IStereoMatcher` interface, `SimulatedStereoMatcher`, and `StereoCalibration` depth model.

| Suite | Tests | What is validated |
|-------|-------|-------------------|
| `StereoMatcherTest` | 11 | Match production, match rate, depth range, empty features error, positive disparity, mean depth + stddev, diagnostics, calibration effect on depth, factory, feature ID references |
| `StereoCalibrationTest` | 3 | `depth_from_disparity()` happy path, zero-disparity → negative-depth sentinel, negative-disparity → negative-depth sentinel |

**Key files under test:** `slam/istereo_matcher.h`, `slam/vio_types.h`

### test_imu_preintegrator.cpp — 12 tests

**What it tests:** `ImuPreintegrator` — Forster et al. on-manifold pre-integration.

| Suite | Tests | What is validated |
|-------|-------|-------------------|
| `ImuPreintegratorTest` | 12 | No/single sample errors, stationary IMU → zero velocity, constant accel → correct velocity, constant rotation → correct angle, PSD covariance, finite bias Jacobian, reset clears state, gap detection, gyro saturation warning, integration interval, sample count tracking |

**Key files under test:** `slam/imu_preintegrator.h`, `imu_preintegrator.cpp`

### test_vio_backend.cpp — 17 tests

**What it tests:** `IVIOBackend` and `SimulatedVIOBackend` — full VIO pipeline and health state machine.

| Suite | Tests | What is validated |
|-------|-------|-------------------|
| `VIOBackendTest` | 13 | Frame processing, INITIALIZING→NOMINAL health transition, valid pose, IMU consumption, zero-IMU fallback, frame_id propagation, feature/match counts, advancing trajectory, timing recorded, factory create/throw, invalid frame dimensions |
| `VIOHealthTest` | 1 | Health enum name strings |
| `VIOErrorTest` | 1 | `VIOError::to_string()` format |
| `PoseHandoffTest` | 2 | First valid pose, repeated publication with the source timestamp, independent health snapshots, and consistent fields during concurrent writes |

**Key files under test:** `slam/ivio_backend.h`, `slam/vio_types.h`

---

## Utility — Triple Buffer

### test_triple_buffer.cpp — 11 tests

**What it tests:** `TripleBuffer<T>` lock-free latest-value handoff between producer and consumer threads.

| Suite | Tests | What is validated |
|-------|-------|-------------------|
| `TripleBufferTest` | 11 | Default construction, single write/read, multiple writes (reader gets latest), no-new-data returns false, concurrent producer-consumer stress, move-only types, large payloads, write-never-blocks guarantee, atomic CAS correctness, and writes during a deliberately blocked consumer copy |

**Key files under test:** `util/triple_buffer.h`

---

## Utility — Diagnostics

### test_diagnostic.cpp — 12 tests

**What it tests:** `FrameDiagnostics` pipeline-level error/metric collector and `ScopedDiagTimer`.

| Suite | Tests | What is validated |
|-------|-------|-------------------|
| `DiagnosticTest` | 12 | Empty state, add_error/warning/fatal counts, add_metric value, add_timing entry, worst_severity ordering, merge combines entries, reset clears state, ScopedDiagTimer RAII elapsed, log_summary no-throw, severity strings |

**Key files under test:** `util/diagnostic.h`

---

## Utility — sd_notify

### test_sd_notify.cpp — 9 tests

**What it tests:** `drone::systemd::*` sd_notify wrapper functions — verifies they don't crash regardless of build mode (with or without `-DENABLE_SYSTEMD=ON`), and validates watchdog environment variable parsing.

| Suite | Tests | What is validated |
|-------|-------|-------------------|
| `SdNotifyWrapper` | 9 | `notify_ready()` no-crash, `notify_stopping()` no-crash, `notify_watchdog()` no-crash, `notify_status()` no-crash, `watchdog_enabled()` returns false outside systemd, `watchdog_usec()` returns 0 outside systemd, `WATCHDOG_USEC` env var parsing, `WATCHDOG_PID` mismatch handling, status string with special characters |

**Key files under test:** `util/sd_notify.h`

---

## Integration Tests

### test_zenoh_e2e.sh — 42 checks

**What it tests:** Full-stack end-to-end smoke test with all 7 processes
running the Zenoh IPC backend (simulated hardware).

| Phase | Description | Checks |
|-------|-------------|--------|
| 1 | Launch all 7 processes (staggered 0.5s) | — |
| 2 | Configurable verification window (default 15s) | — |
| 3 | Process liveness — all 7 still running | 7 |
| 4 | Zenoh backend selection (log markers) | 7 |
| 5 | Liveliness tokens declared + monitor active | 8 |
| 6 | Data flow verification (log markers per process) | 7 |
| 7 | Death detection — kill payload_manager → P7 detects, others survive | 7 |
| 8 | Graceful shutdown via SIGINT (exit code 0 or 130) | 6 |

**Run:** `bash tests/test_zenoh_e2e.sh`

---

### test_systemd_recovery.sh

Runs in a disposable systemd container. Starts notify-enabled stand-ins for
the seven companion processes, kills each in turn, and verifies recovery
and cascade membership. Also covers clean system-monitor exit and operator
controls. See the [deployment checklist](../docs/how-to/INSTALL.md#systemd-recovery-checklist).

### test_gazebo_integration.sh

**What it tests:** Full-stack smoke test with PX4 SITL + Gazebo Harmonic.
Launches all 7 processes and verifies liveness and IPC data flow over SHM,
gz-transport, and MAVLink.

**Requires:** PX4 SITL + Gazebo Harmonic running.  
**Run:** `bash tests/test_gazebo_integration.sh`

---

### run_scenario.sh — Scenario-Driven Integration Runner

**What it tests:** Parameterized scenario execution with automated fault injection
and verification. Launches the full stack, merges scenario-specific config overrides,
injects timed faults via the `fault_injector` CLI tool, and verifies pass criteria
(log patterns, process liveness, SHM segment existence).

| Scenario | Tier | Gazebo | Checks | Description |
|----------|------|--------|--------|-------------|
| 01 — Nominal Mission | 1 | No | 22 | 4-waypoint rectangular flight, no faults; verifies all 7 processes alive + 5 SHM segments |
| 02 — Obstacle Avoidance | 2 | Yes | 15 | HD-map two-layer D* Lite planner navigates 7-WP obstacle field with ByteTrack tracker + proximity collision detection |
| 03 — Battery Degradation | 1 | No | 5 | 3-tier battery escalation (WARN→RTL→CRIT) |
| 04 — FC Link Loss | 1 | No | 5 | FC disconnect → LOITER → RTL contingency |
| 05 — Geofence Breach | 1 | No | 5 | Tight geofence polygon → RTL on violation (WP4 exits eastern boundary) |
| 06 — Mission Upload | 1 | No | 6 | Mid-flight 3-waypoint upload via GCS command |
| 07 — Thermal Throttle | 1 | No | 8 | Thermal zone escalation with 4 critical processes alive check |
| 08 — Full Stack Stress | 1 | No | 15 | Concurrent faults, high-rate stress; 4 procs alive + 7 SHM segments |
| 09 — Perception Tracking | 1 | No | 16 | ByteTrack backend-switching smoke test; 4 log checks + 5 forbidden + 7 procs alive |
| 10 — GCS Pause/Resume | 1 | No | — | GCS pause + resume command during NAVIGATE |
| 11 — GCS Abort | 1 | No | — | GCS abort triggers immediate LAND |
| 12 — GCS RTL | 1 | No | — | GCS RTL command mid-mission |
| 13 — GCS Land | 1 | No | — | GCS LAND command mid-mission |
| 14 — Altitude Ceiling Breach | 1 | No | — | Waypoint above geofence ceiling → RTL |
| 15 — FC Quick Recovery | 1 | No | — | FC link lost + quick reconnect → LOITER then resume |
| 16 — VIO Failure | 2 | Yes | 6 | VIO degradation fault → LOITER/RTL escalation (geofence disabled — VIO drift crosses boundary in SITL) |
| 17 — Radar Gazebo | 2 | Yes | 8 | GazeboRadarBackend subscribes to gpu_lidar scan topic, converts to RadarDetectionList, UKF fusion consumes detections |
| 18 — Perception Avoidance | 2 | Yes | 8 | Camera + radar obstacle avoidance with UKF fusion — no HD-map, D* Lite dynamic layer replans from color_contour detections and radar tracks |
| 25 — Flight Recorder Replay | 1 | No | — | Complete a mission, verify successful recorder shutdown, and read a nonempty flight log from the run directory |
| 29 — Cosys Perception (mixed) | 3 | No (UE5) | 6 | Tier 3 Cosys-AirSim + PX4 HIL. Plumbing-fix only in Phase A; populated world lands via epic #480 Phase B (issue #482). |
| 30 — Cosys Static | 3 | No (UE5) | 7 | Tier 3 Cosys-AirSim + PX4 HIL. 9 RPC-spawned static obstacles (pillars, walls, chair, couch, bush, 2 mannequins). Exercises radar→grid→D* Lite→avoider + YOLOv8 + DA V2. Run via `tests/run_scenario_cosys.sh`. |

**Run (Tier 1 — simulated, no Gazebo):**
```bash
./tests/run_scenario.sh --list                          # list all scenarios
./tests/run_scenario.sh config/scenarios/01_nominal_mission.json  # run one
./tests/run_scenario.sh --all                           # run all scenarios
./tests/run_scenario.sh --all --tier 1                  # Tier 1 only (no Gazebo)
./tests/run_scenario.sh --dry-run config/scenarios/03_battery_degradation.json
```

**Manual controls:** Each scenario JSON defines adjustable parameters (battery levels,
timeouts, thermal zones, waypoints) in a `manual_controls` section. Edit these values
before running to explore edge cases.

**Requires:** `fault_injector` built (`cmake --build build --target fault_injector`);
Tier 2 scenarios additionally require Gazebo Harmonic + PX4 SITL.

See [docs/SIMULATION_ARCHITECTURE.md](../docs/architecture/SIMULATION_ARCHITECTURE.md) for architecture
diagrams and detailed setup instructions.

---

### run_scenario_gazebo.sh — Gazebo SITL Scenario Runner

**What it tests:** All 18 scenarios (15 Tier 1 + 3 Tier 2) running on PX4 SITL + Gazebo
Harmonic with real MAVLink telemetry, Gazebo camera/IMU sensors, and Zenoh IPC.
Launches PX4 + Gazebo + the full companion stack per scenario, injects timed faults
via `fault_injector`, and verifies pass criteria against actual process logs.

**Pass criteria per scenario (250+ total checks across 25 scenarios):**
- `log_contains` — required log patterns (FSM states, fault flags)
- `log_must_not_contain` — forbidden patterns (collision, unexpected faults)
- `processes_alive` — processes that must survive to end of scenario
- `shm_segments_exist` — SHM segments that must be present at verification time (legacy; skipped when `EFFECTIVE_IPC == zenoh`, which is the sole backend)
- **`flight_quality_gates.contact_sensor_enabled`** (Issue #740 Layer 3 Gate 1, PR #744) — when `true` (default), the runner subscribes to Gazebo's `/world/<name>/contacts` topic during the scenario and asserts no drone-vs-obstacle physical contact occurred.  `flight_quality_gates.contact_allowlist` (array, default `[]`) adds extra acceptable colliders alongside the built-in `ground_plane`; `flight_quality_gates.contact_drone_pattern` (string, default `"x500_companion"`) sets the drone-model substring matcher.  Closes the observability gap surfaced by #727 (scenarios 25 / 26 reported PASS while the drone visibly collided with cylinders in the Gazebo GUI).  Parser implementation in `tests/lib_check_contacts.py`.

All 18 scenarios also include an `OBSTACLE COLLISION` guard in `log_must_not_contain`
to catch unexpected collisions (Fix #40).

**Run (Tier 2 — Gazebo SITL):**
```bash
./tests/run_scenario_gazebo.sh --list                                    # list
./tests/run_scenario_gazebo.sh config/scenarios/01_nominal_mission.json   # one
./tests/run_scenario_gazebo.sh --all                                     # all 18 scenarios
./tests/run_scenario_gazebo.sh --all --gui                               # with 3D window
./tests/run_scenario_gazebo.sh --dry-run config/scenarios/02_obstacle_avoidance.json
```

**Options:**
- `--ipc <shm|zenoh>` — override IPC backend (default: from `config/gazebo_sitl.json`)
- `--gui` — launch Gazebo GUI (3D visualisation)
- `--base-config <path>` — override base config
- `--timeout <seconds>` — override scenario timeout (default: 120s minimum)
- `--verbose` — extra verbose output

**Requires:** PX4 SITL (`$PX4_DIR`, default `~/PX4-Autopilot`), Gazebo Harmonic,
`fault_injector` built. Logs output to `drone_logs/scenarios_gazebo/<scenario_name>/`.

**Status (March 2026):** 18/18 scenarios passing in Tier 1; 18/18 passing in Tier 2 Gazebo SITL. Scenario 17 (radar_gazebo) added for Issue #212. Scenario 18 (perception_avoidance) added for Issue #222. See ADR-009 for Tier 1 vs Tier 2 test strategy.

---

## Conditional Compilation Guards

Some tests require optional dependencies.  The build system uses compile-time
guards so tests always compile but skip live-session checks when the dependency
is not available.

| Guard | Tests affected | Dependency |
|-------|---------------|------------|
| `HAVE_ZENOH` | `test_zenoh_ipc`, `test_zenoh_liveliness`, `test_zenoh_network` | Zenoh C++ 1.7.2 |
| `HAVE_GAZEBO` | `test_gazebo_camera`, `test_gazebo_imu`, `test_gazebo_radar` | Gazebo Harmonic + gz-transport |
| `HAVE_MAVSDK` | `test_mavlink_fc_link` | MAVSDK 2.12.12 |
| `HAVE_OPENCV` | `test_opencv_yolo_detector` (inference tests) | OpenCV 4.10.0 + YOLOv8 ONNX model ✓ (available at `models/yolov8n.onnx`) |

---

## Adding New Tests

1. Create `tests/test_<component>.cpp`
2. Include `<gtest/gtest.h>` and the header(s) under test
3. Register in `tests/CMakeLists.txt` using `add_drone_test(<name> <source> <link_libs>)`
4. Run: `ctest --test-dir build --output-on-failure -j$(nproc)`
5. **Update this file** — add an entry in the appropriate section above

---

## Cosys Collision Gate

`test_lib_check_cosys_collisions.py` exercises the checker with Cosys poller
JSONL fixtures. It covers clean flights, exact contact allowances, strikes,
and missing or interrupted collision evidence. The shared Python CI job runs
these tests on hosts without UE5. The GPU test procedure is in the
[Cosys setup guide](../docs/how-to/COSYS_SETUP.md#verify-the-collision-gate-on-the-gpu-host).

## Python Orchestrator Tests (pytest)

The multi-agent pipeline orchestrator (`scripts/orchestrator/`) has its own
pytest test suite, separate from the C++ GTest suite tracked by ctest.

**Run:** `PYTHONPATH=scripts python -m pytest tests/test_orchestrator/ -v`

| File | Tests | Description |
|------|-------|-------------|
| `tests/test_orchestrator/test_notifications.py` | 37 | ntfy.sh notification module — config, validation, send, auth token, graceful degradation |
| `tests/test_orchestrator/test_tmux.py` | 29 | tmux session management — launch, attach, exec_attach, list, status, TOCTOU handling |
| `tests/test_orchestrator/test_checkpoint_notifications.py` | 11 | Checkpoint ↔ notification integration — CP1–CP5 with/without notifier, sanitized CP4 |
| **Total** | **77** | |

---

## IPC — TopicResolver

### test_topic_resolver.cpp — 17 tests

| Suite | Tests | What it covers |
|-------|-------|----------------|
| `TopicResolverTest` | 13 | Empty/non-empty vehicle_id, prefix behavior, leading slash, move construction, **vehicle_id validation** (rejects slashes, spaces, dots; accepts dash/underscore) |
| `TopicResolverBusTest` | 4 | Default resolver, set_topic_resolver persistence, namespaced Zenoh pub/sub round-trip, multi-namespace isolation |

**RESOURCE_LOCK:** `zenoh_session` (bus tests open Zenoh sessions)

---

## IPC — Contracts Manifest

### test_contracts_manifest.cpp — 6 tests

**What it tests:** the wire-contract drift gate ([Issue #806](https://github.com/nmohamaya/companion_software_stack/issues/806) / [ADR-017](../docs/adr/ADR-017-staged-wire-contract-governance.md)) — holds [`contracts/topics.json`](../contracts/topics.json), the compiled wire structs (`ipc_types.h`), and the in-test topic↔struct witness table mutually consistent. A struct size change, topic rename, or `kWireVersion` bump that doesn't consciously update `contracts/` fails CI. Change rules: [`contracts/VERSIONING.md`](../contracts/VERSIONING.md).

| Test | What is validated |
|------|-------------------|
| `ManifestFileParses` | `contracts/topics.json` exists (via `PROJECT_CONTRACTS_DIR`), parses, has `kWireVersion` + non-empty `topics` |
| `WireVersionMatchesCode` | Manifest `kWireVersion` == `drone::ipc::kWireVersion` — a code bump without a manifest update is red |
| `EveryCodeTopicPresentInManifest` | All 23 `topics::` constants (16 data + 7 thread-health) have a manifest row |
| `NoUnknownTopicsInManifest` | Every manifest row maps to a known topic — catches renames/removals leaving orphan rows |
| `StructNamesMatchBinding` | Per topic, the manifest's `struct` matches the witness table |
| `StructSizesMatchCompiledStructs` | Per topic, `sizeof_bytes` == compiled `sizeof(struct)` — the ABI drift gate (sizeof is public IPC ABI until #806 Phase 3) |

No Zenoh session (pure file + `sizeof` checks) — no `RESOURCE_LOCK` needed.

---

*Last updated: April 2026 — 1487 C++ unit tests across 67 files + 77 Python orchestrator tests across 3 files + 42 E2E checks (5 shell scripts) + 250+ scenario checks across 25 scenarios (20 Tier 1 + 5 Tier 2). All Tier 1 scenarios passing. Epic #419 Wave 1: covariance-weighted depth fusion (4 tests), multi-class height priors (3 tests), radar-learned object heights (4 tests), depth confidence (4 tests), depth edge cases (2 tests), world transform quaternion rotation (5 tests). Issue #490: CosysFCLink SimpleFlight-via-AirSim-RPC (+8 tests). All 1487 C++ tests passing.*
