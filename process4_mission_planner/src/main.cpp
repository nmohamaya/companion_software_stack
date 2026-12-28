// process4_mission_planner/src/main.cpp
// Process 4 — Mission Planner: FSM + path planning + obstacle avoidance.
// Reads SLAM pose and detected objects, outputs trajectory + payload commands.
// Sends FC commands (arm, takeoff, mode) to comms via FCCommand.

#include "ipc/ipc_types.h"
#include "planner/dstar_lite_planner.h"  // #821 — DStarLitePlanner* for the diag counters
#include "planner/fault_manager.h"
#include "planner/fault_response_executor.h"
#include "planner/gcs_command_handler.h"
#include "planner/geofence.h"
#ifdef HAVE_GAZEBO
#include "planner/gazebo_progress_clock.h"
#endif
#include "planner/grid_planner_base.h"
#include "planner/iobstacle_avoider.h"
#include "planner/ipath_planner.h"
#include "planner/mission_fsm.h"
#include "planner/mission_state_tick.h"
#include "planner/obstacle_avoider_3d.h"
#include "planner/planner_factory.h"
#include "planner/planner_stall_handler.h"
#include "planner/static_obstacle_layer.h"
#include "util/config_keys.h"
#include "util/correlation.h"
#include "util/diagnostic.h"
#include "util/iclock.h"
#include "util/latency_profiler.h"
#include "util/process_context.h"
#include "util/scoped_timer.h"
#include "util/sd_notify.h"
#include "util/stack_trace_capture.h"
#include "util/thread_health_publisher.h"
#include "util/thread_heartbeat.h"
#include "util/thread_watchdog.h"

#include <algorithm>  // std::clamp, std::max
#include <atomic>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <optional>
#include <thread>
#include <type_traits>  // std::is_floating_point_v (validate_and_clamp helper)

using namespace drone::planner;

namespace {

/// Issue #740 / PR #763 review (api-contract + code-quality P2): single
/// validate-and-clamp helper for tunable config values.  Replaces the
/// near-identical 4-stanza pattern that grew from 1 (PR #743 added
/// `preflight_armable_stable_s`) to 4 (PR #763 added the three
/// `takeoff_settle_*` keys), and would have grown to N for every future
/// tunable.
///
/// Reads `key` via `cfg.get<T>` with `default_val` fallback, then defends
/// against (a) non-finite floats and (b) out-of-range values by emitting a
/// WARN naming the human-readable key + observed value + allowed range,
/// and returning a clamp into `[min_val, max_val]`.  Non-finite inputs
/// fall back to `default_val` *before* the clamp so a NaN config doesn't
/// silently fold to the lower bound.
template<typename T>
T validate_and_clamp(const drone::Config& cfg, const char* key, T default_val, T min_val, T max_val,
                     const char* human_name) {
    T    raw       = cfg.get<T>(key, default_val);
    bool finite_ok = true;
    if constexpr (std::is_floating_point_v<T>) {
        finite_ok = std::isfinite(raw);
    }
    if (!finite_ok || raw < min_val || raw > max_val) {
        if constexpr (std::is_floating_point_v<T>) {
            DRONE_LOG_WARN("[Planner] {} {:.3g} outside [{:.3g}, {:.3g}] (or non-finite) — "
                           "clamping (default {:.3g} substituted on non-finite input).",
                           human_name, raw, min_val, max_val, default_val);
        } else {
            DRONE_LOG_WARN("[Planner] {} {} outside [{}, {}] — clamping.", human_name, raw, min_val,
                           max_val);
        }
        raw = std::clamp(finite_ok ? raw : default_val, min_val, max_val);
    }
    return raw;
}

}  // namespace

static std::atomic<bool> g_running{true};

/// Monotonic sequence counter for FC commands (dedup in comms)
static uint64_t fc_cmd_seq = 0;

/// Publish an FC command to the FC command channel.
/// Carries the current thread-local correlation ID.
static drone::ipc::FCCommand send_fc_command(drone::ipc::IPublisher<drone::ipc::FCCommand>& pub,
                                             drone::ipc::FCCommandType cmd, float param1) {
    drone::ipc::FCCommand fc_cmd{};
    fc_cmd.timestamp_ns   = drone::util::get_clock().now_ns();
    fc_cmd.correlation_id = drone::util::CorrelationContext::get();
    fc_cmd.command        = cmd;
    fc_cmd.param1         = param1;
    fc_cmd.sequence_id    = ++fc_cmd_seq;
    fc_cmd.valid          = true;
    pub.publish(fc_cmd);
    return fc_cmd;
}

// ═══════════════════════════════════════════════════════════
// main()
// ═══════════════════════════════════════════════════════════
int main(int argc, char* argv[]) {
    // ── Common boilerplate (args, signals, logging, config, bus) ──
    auto ctx_result = drone::util::init_process(argc, argv, "mission_planner", g_running,
                                                drone::util::mission_planner_schema());
    if (!ctx_result.is_ok()) return ctx_result.error();
    auto& ctx = ctx_result.value();

    // Issue #720 / #722 — stale-message filter is now applied at the
    // ZenohSubscriber wrapper level (default-on, applies to every
    // timestamped IPC topic, not just pose).  The per-site filter that
    // used to live here (Issue #721) is subsumed by the wrapper.  See
    // `common/ipc/include/ipc/zenoh_subscriber.h::on_sample` and the
    // adjacent constructor docstring for the design rationale (100 ms
    // slack, validate()-gated coverage, opt-out for replay tests).
    //
    // Effect: this planner subscribes to `drone/slam/pose` with the
    // default `filter_pre_birth_messages = true` — any pose stamped
    // before this process's `get_clock().now_ns()` birth (minus 100 ms
    // slack) is dropped at the wrapper, never reaches `pose_sub->receive()`.

    // ── Subscribe to inputs ─────────────────────────────────
    auto pose_sub = ctx.bus.subscribe<drone::ipc::Pose>(drone::ipc::topics::SLAM_POSE);
    if (!pose_sub->is_connected()) {
        DRONE_LOG_ERROR("Cannot connect to SLAM pose");
        return 1;
    }

    auto obj_sub =
        ctx.bus.subscribe<drone::ipc::DetectedObjectList>(drone::ipc::topics::DETECTED_OBJECTS);
    if (!obj_sub->is_connected()) {
        DRONE_LOG_ERROR("Cannot connect to detected objects");
        return 1;
    }

    auto fc_state_sub = ctx.bus.subscribe<drone::ipc::FCState>(drone::ipc::topics::FC_STATE);
    if (!fc_state_sub->is_connected()) {
        DRONE_LOG_ERROR("Cannot connect to FC state — comms may not be running");
        return 1;
    }

    auto gcs_sub =
        ctx.bus.subscribe_optional<drone::ipc::GCSCommand>(drone::ipc::topics::GCS_COMMANDS);
    auto mission_upload_sub =
        ctx.bus.subscribe_optional<drone::ipc::MissionUpload>(drone::ipc::topics::MISSION_UPLOAD);
    auto health_sub =
        ctx.bus.subscribe_optional<drone::ipc::SystemHealth>(drone::ipc::topics::SYSTEM_HEALTH);

    auto hold_status_sub = ctx.bus.subscribe_optional<drone::ipc::TrajectoryHoldStatus>(
        drone::ipc::topics::TRAJECTORY_HOLD_STATUS);
    auto takeoff_result_sub =
        ctx.bus.subscribe_optional<drone::ipc::TakeoffResult>(drone::ipc::topics::TAKEOFF_RESULT);

    // ── Create publishers ───────────────────────────────────
    auto status_pub =
        ctx.bus.advertise<drone::ipc::MissionStatus>(drone::ipc::topics::MISSION_STATUS);
    auto traj_pub =
        ctx.bus.advertise<drone::ipc::TrajectoryCmd>(drone::ipc::topics::TRAJECTORY_CMD);
    auto payload_pub =
        ctx.bus.advertise<drone::ipc::PayloadCommand>(drone::ipc::topics::PAYLOAD_COMMANDS);
    auto fc_cmd_pub = ctx.bus.advertise<drone::ipc::FCCommand>(drone::ipc::topics::FC_COMMANDS);

    if (!status_pub->is_ready() || !traj_pub->is_ready() || !payload_pub->is_ready() ||
        !fc_cmd_pub->is_ready()) {
        DRONE_LOG_ERROR("Failed to create mission planner publishers");
        return 1;
    }

    // ── Load mission from config or use defaults ────────────
    const float overshoot_proximity =
        ctx.cfg.get<float>(drone::cfg_key::mission_planner::OVERSHOOT_PROXIMITY_FACTOR, 3.0f);
    MissionFSM fsm(overshoot_proximity);
    auto       wp_json = ctx.cfg.section(drone::cfg_key::mission_planner::WAYPOINTS);
    if (wp_json.is_array() && !wp_json.empty()) {
        std::vector<Waypoint> waypoints;
        const float           default_radius =
            ctx.cfg.get<float>(drone::cfg_key::mission_planner::ACCEPTANCE_RADIUS_M, 2.0f);
        const float default_speed =
            ctx.cfg.get<float>(drone::cfg_key::mission_planner::CRUISE_SPEED_MPS, 2.0f);
        for (const auto& w : wp_json) {
            waypoints.push_back({w.value("x", 0.0f), w.value("y", 0.0f), w.value("z", 5.0f),
                                 w.value("yaw", 0.0f), default_radius,
                                 w.value("speed", default_speed),
                                 w.value("payload_trigger", false)});
        }
        fsm.load_mission(waypoints);
    } else {
        fsm.load_mission({
            {10.0f, 0.0f, 5.0f, 0.0f, 2.0f, 3.0f, true},
            {10.0f, 10.0f, 5.0f, 1.57f, 2.0f, 3.0f, false},
            {0.0f, 10.0f, 5.0f, 3.14f, 2.0f, 3.0f, true},
            {0.0f, 0.0f, 5.0f, -1.57f, 2.0f, 3.0f, false},
        });
    }
    // ── Create path planner and obstacle avoider strategies ──
    const float takeoff_alt =
        ctx.cfg.get<float>(drone::cfg_key::mission_planner::TAKEOFF_ALTITUDE_M, 10.0f);
    const float influence_radius = ctx.cfg.get<float>(
        drone::cfg_key::mission_planner::obstacle_avoidance::INFLUENCE_RADIUS_M, 5.0f);
    const float repulsive_gain = ctx.cfg.get<float>(
        drone::cfg_key::mission_planner::obstacle_avoidance::REPULSIVE_GAIN, 2.0f);
    const int update_rate_hz = ctx.cfg.get<int>(drone::cfg_key::mission_planner::UPDATE_RATE_HZ,
                                                10);
    const int loop_sleep_ms  = std::max(1, update_rate_hz > 0 ? 1000 / update_rate_hz : 100);

    auto planner_backend = ctx.cfg.get<std::string>(
        drone::cfg_key::mission_planner::path_planner::BACKEND, "potential_field");
    drone::planner::GridPlannerConfig planner_cfg;
    // Issue #792 — resolution/extent feed half_extent_cells_ and every
    // resolution-derived cell count in OccupancyGrid3D; a non-finite or
    // pathological config (0, negative, NaN, Inf, or a tiny resolution that
    // explodes half_extent) would cause UB / unbounded loops. These two keys
    // had missed the validate_and_clamp the sibling grid keys use — guard them
    // so the grid is always constructed with sane geometry and the radar/HD-map
    // inflation clamps have a trustworthy half_extent bound.
    planner_cfg.resolution_m = validate_and_clamp<float>(
        ctx.cfg, drone::cfg_key::mission_planner::path_planner::RESOLUTION_M,
        planner_cfg.resolution_m, 0.05f, 5.0f, "path_planner.resolution_m");
    planner_cfg.grid_extent_m = validate_and_clamp<float>(
        ctx.cfg, drone::cfg_key::mission_planner::path_planner::GRID_EXTENT_M,
        planner_cfg.grid_extent_m, 1.0f, 500.0f, "path_planner.grid_extent_m");
    planner_cfg.inflation_radius_m =
        ctx.cfg.get<float>(drone::cfg_key::mission_planner::path_planner::INFLATION_RADIUS_M,
                           planner_cfg.inflation_radius_m);
    planner_cfg.replan_interval_s =
        ctx.cfg.get<float>(drone::cfg_key::mission_planner::path_planner::REPLAN_INTERVAL_S,
                           planner_cfg.replan_interval_s);
    planner_cfg.path_speed_mps = ctx.cfg.get<float>(
        drone::cfg_key::mission_planner::path_planner::PATH_SPEED_MPS, planner_cfg.path_speed_mps);
    planner_cfg.smoothing_alpha =
        ctx.cfg.get<float>(drone::cfg_key::mission_planner::path_planner::SMOOTHING_ALPHA,
                           planner_cfg.smoothing_alpha);
    planner_cfg.max_iterations = ctx.cfg.get<int>(
        drone::cfg_key::mission_planner::path_planner::MAX_ITERATIONS, planner_cfg.max_iterations);
    planner_cfg.max_search_time_ms =
        ctx.cfg.get<float>(drone::cfg_key::mission_planner::path_planner::MAX_SEARCH_TIME_MS,
                           planner_cfg.max_search_time_ms);
    planner_cfg.ramp_dist_m = ctx.cfg.get<float>(
        drone::cfg_key::mission_planner::path_planner::RAMP_DIST_M, planner_cfg.ramp_dist_m);
    planner_cfg.min_speed_mps = ctx.cfg.get<float>(
        drone::cfg_key::mission_planner::path_planner::MIN_SPEED_MPS, planner_cfg.min_speed_mps);
    planner_cfg.snap_search_radius =
        ctx.cfg.get<int>(drone::cfg_key::mission_planner::path_planner::SNAP_SEARCH_RADIUS,
                         planner_cfg.snap_search_radius);

    // Occupancy-grid-specific settings: scenario configs use occupancy_grid.* keys
    // to configure these fields instead of the path_planner.* defaults.
    planner_cfg.resolution_m = validate_and_clamp<float>(
        ctx.cfg, drone::cfg_key::mission_planner::occupancy_grid::RESOLUTION_M,
        planner_cfg.resolution_m, 0.05f, 5.0f, "occupancy_grid.resolution_m");
    planner_cfg.inflation_radius_m =
        ctx.cfg.get<float>(drone::cfg_key::mission_planner::occupancy_grid::INFLATION_RADIUS_M,
                           planner_cfg.inflation_radius_m);
    planner_cfg.cell_ttl_s =
        ctx.cfg.get<float>(drone::cfg_key::mission_planner::occupancy_grid::DYNAMIC_OBSTACLE_TTL_S,
                           planner_cfg.cell_ttl_s);
    planner_cfg.min_confidence =
        ctx.cfg.get<float>(drone::cfg_key::mission_planner::occupancy_grid::MIN_CONFIDENCE,
                           planner_cfg.min_confidence);
    planner_cfg.promotion_hits =
        ctx.cfg.get<int>(drone::cfg_key::mission_planner::occupancy_grid::PROMOTION_HITS,
                         planner_cfg.promotion_hits);
    planner_cfg.radar_promotion_hits = static_cast<uint32_t>(
        ctx.cfg.get<int>(drone::cfg_key::mission_planner::occupancy_grid::RADAR_PROMOTION_HITS,
                         static_cast<int>(planner_cfg.radar_promotion_hits)));
    planner_cfg.min_promotion_depth_confidence = ctx.cfg.get<float>(
        drone::cfg_key::mission_planner::occupancy_grid::MIN_PROMOTION_DEPTH_CONFIDENCE,
        planner_cfg.min_promotion_depth_confidence);
    planner_cfg.max_static_cells =
        ctx.cfg.get<int>(drone::cfg_key::mission_planner::occupancy_grid::MAX_STATIC_CELLS,
                         planner_cfg.max_static_cells);
    planner_cfg.require_radar_for_promotion = ctx.cfg.get<bool>(
        drone::cfg_key::mission_planner::occupancy_grid::REQUIRE_RADAR_FOR_PROMOTION,
        planner_cfg.require_radar_for_promotion);
    // Issue #635 — how many observations a PATH A voxel needs before it
    // cements as a permanent static cell.  Pre-fix voxels cemented after
    // ONE observation, creating a permanent wake that walled off return
    // paths.  New default 3 mirrors the detector-observation promotion
    // magnitude.
    planner_cfg.voxel_promotion_hits =
        ctx.cfg.get<int>(drone::cfg_key::mission_planner::occupancy_grid::VOXEL_PROMOTION_HITS,
                         planner_cfg.voxel_promotion_hits);
    // Issue #635 — static-cell TTL (0 = legacy permanent promotion).
    planner_cfg.static_cell_ttl_s =
        ctx.cfg.get<float>(drone::cfg_key::mission_planner::occupancy_grid::STATIC_CELL_TTL_S,
                           planner_cfg.static_cell_ttl_s);
    if (planner_cfg.static_cell_ttl_s > 0.0f) {
        DRONE_LOG_INFO("[OccGrid] Promoted-cell decay enabled: TTL={:.1f}s "
                       "(HD-map cells exempt)",
                       planner_cfg.static_cell_ttl_s);
    }
    // Issue #638 Phase 3 — instance-aware voxel promotion gate.  0 = legacy
    // (every voxel writes to grid), >0 = require N frames of observation per
    // tracked instance before its voxels reach the grid.
    {
        // P2-E from PR #641 review: clamp + WARN.  A negative value
        // silently disables (gated by `> 0` downstream); a massive value
        // (e.g. 999) would block all obstacles forever and the drone
        // would collide.  Cap at a reasonable upper bound (60 frames =
        // 6 s @ 10 Hz) and warn beyond that.
        constexpr int kMaxObservationsCap = 60;
        const int     raw_obs             = ctx.cfg.get<int>(
            drone::cfg_key::mission_planner::occupancy_grid::VOXEL_INSTANCE_PROMOTION_OBSERVATIONS,
            planner_cfg.voxel_instance_promotion_observations);
        int obs = raw_obs;
        if (obs < 0) {
            DRONE_LOG_WARN("[OccGrid] instance_promotion_observations {} negative — "
                           "disabling gate (was attempting silent disable)",
                           raw_obs);
            obs = 0;
        } else if (obs > kMaxObservationsCap) {
            DRONE_LOG_WARN("[OccGrid] instance_promotion_observations {} above cap {} — "
                           "tracked instances would never promote and obstacles would "
                           "never reach the grid; clamping to {}",
                           raw_obs, kMaxObservationsCap, kMaxObservationsCap);
            obs = kMaxObservationsCap;
        }
        planner_cfg.voxel_instance_promotion_observations = obs;
        if (planner_cfg.voxel_instance_promotion_observations > 0) {
            DRONE_LOG_INFO("[OccGrid] Instance-promotion gate enabled: {} frames required per "
                           "tracked instance before voxels reach the grid (#638 Phase 3)",
                           planner_cfg.voxel_instance_promotion_observations);
        }
    }
    // Issue #764 — camera dynamic-add gates (default = prior behaviour).
    // min_obstacle_altitude_m rejects ground-texture detections; 0.0 = disabled
    // (the default — no floor, matching the codebase "0 = disabled" idiom), a
    // positive value (scenario opt-in) is the floor. Upper clamp kept low: a
    // value near cruise altitude would start rejecting real obstacle centres
    // (asymmetric cost — dropping a real obstacle is a collision).
    planner_cfg.min_obstacle_altitude_m = validate_and_clamp<float>(
        ctx.cfg, drone::cfg_key::mission_planner::occupancy_grid::MIN_OBSTACLE_ALTITUDE_M,
        planner_cfg.min_obstacle_altitude_m, 0.0f, 3.0f, "occupancy_grid.min_obstacle_altitude_m");
    // Issue #789 — min_promotion_altitude_m suppresses STATIC promotion while the
    // drone is below this altitude (takeoff window), so the ground/landing-pad it
    // sees while climbing don't flood the static layer. 0.0 = disabled (default).
    // Upper clamp [0,5]: a value above cruise would suppress promotion for the
    // whole flight; the clamp bounds the fail-safe gate so a typo can't disable
    // strategic promotion indefinitely (reactive avoider still backstops).
    planner_cfg.min_promotion_altitude_m = validate_and_clamp<float>(
        ctx.cfg, drone::cfg_key::mission_planner::occupancy_grid::MIN_PROMOTION_ALTITUDE_M,
        planner_cfg.min_promotion_altitude_m, 0.0f, 5.0f,
        "occupancy_grid.min_promotion_altitude_m");
    // Issue #824 — flood-guard cap on per-object inflation radius. Clamp [0,50]:
    // 0 disables (legacy half-extent cap); 50 m is a sane physical ceiling (a real
    // obstacle can't be larger, and the grid half-extent bounds it further at the
    // clamp site). Biased toward false-accept — 8 m still covers any single real
    // obstacle, so a typo can't shrink real geometry to nothing, while any value
    // < the degenerate ~46 m stops the grid-seal flood.
    planner_cfg.max_obstacle_inflation_radius_m = validate_and_clamp<float>(
        ctx.cfg, drone::cfg_key::mission_planner::occupancy_grid::MAX_OBSTACLE_INFLATION_RADIUS_M,
        planner_cfg.max_obstacle_inflation_radius_m, 0.0f, 50.0f,
        "occupancy_grid.max_obstacle_inflation_radius_m");
    // dynamic_confirmation_hits: observations before a camera cell becomes a
    // planning obstacle (1 = off). Safety clamp (same hazard as the instance-
    // promotion gate above): a huge value means camera obstacles NEVER reach the
    // grid and the drone could collide. Cap at 20 (~1 s @ 20 Hz); < 1 disables
    // the gate (no suppression). The reactive ObstacleAvoider3D still provides
    // real-time avoidance during the confirmation window.
    {
        constexpr int kMaxDynamicConfirmHits = 20;
        int           raw_hits               = ctx.cfg.get<int>(
            drone::cfg_key::mission_planner::occupancy_grid::DYNAMIC_CONFIRMATION_HITS,
            planner_cfg.dynamic_confirmation_hits);
        if (raw_hits < 1) {
            raw_hits = 1;  // off — immediate occupancy (no suppression)
        } else if (raw_hits > kMaxDynamicConfirmHits) {
            DRONE_LOG_WARN("[OccGrid] dynamic_confirmation_hits {} above cap {} — camera "
                           "obstacles would take too long to reach the grid; clamping to {}",
                           raw_hits, kMaxDynamicConfirmHits, kMaxDynamicConfirmHits);
            raw_hits = kMaxDynamicConfirmHits;
        }
        planner_cfg.dynamic_confirmation_hits = raw_hits;
        if (planner_cfg.dynamic_confirmation_hits > 1) {
            DRONE_LOG_INFO("[OccGrid] Dynamic-confirmation gate enabled: {} observations before a "
                           "camera detection occupies a planning cell (#764)",
                           planner_cfg.dynamic_confirmation_hits);
        }
    }
    // Prediction config — under occupancy_grid.* for consistency with other grid params
    planner_cfg.prediction_enabled =
        ctx.cfg.get<bool>(drone::cfg_key::mission_planner::occupancy_grid::PREDICTION_ENABLED,
                          planner_cfg.prediction_enabled);
    planner_cfg.prediction_dt_s =
        ctx.cfg.get<float>(drone::cfg_key::mission_planner::occupancy_grid::PREDICTION_DT_S,
                           planner_cfg.prediction_dt_s);
    planner_cfg.z_band_cells = ctx.cfg.get<int>(
        drone::cfg_key::mission_planner::path_planner::Z_BAND_CELLS, planner_cfg.z_band_cells);
    planner_cfg.look_ahead_m = ctx.cfg.get<float>(
        drone::cfg_key::mission_planner::path_planner::LOOK_AHEAD_M, planner_cfg.look_ahead_m);
    // Issue #821 — enable the planner responsiveness diagnostics (no-path
    // shadow-A* probe + re-init/timing counters). Default true so every
    // scenario run records the data that will pick the Phase 2 fix.
    planner_cfg.diagnostics_enabled =
        ctx.cfg.get<bool>(drone::cfg_key::mission_planner::path_planner::DIAGNOSTICS_ENABLED,
                          planner_cfg.diagnostics_enabled);
    planner_cfg.yaw_towards_travel =
        ctx.cfg.get<bool>(drone::cfg_key::mission_planner::path_planner::YAW_TOWARDS_TRAVEL,
                          planner_cfg.yaw_towards_travel);
    planner_cfg.yaw_smoothing_rate =
        ctx.cfg.get<float>(drone::cfg_key::mission_planner::path_planner::YAW_SMOOTHING_RATE,
                           planner_cfg.yaw_smoothing_rate);
    planner_cfg.yaw_towards_velocity =
        ctx.cfg.get<bool>(drone::cfg_key::mission_planner::path_planner::YAW_TOWARDS_VELOCITY,
                          planner_cfg.yaw_towards_velocity);
    planner_cfg.yaw_velocity_threshold_mps = ctx.cfg.get<float>(
        drone::cfg_key::mission_planner::path_planner::YAW_VELOCITY_THRESHOLD_MPS,
        planner_cfg.yaw_velocity_threshold_mps);
    planner_cfg.snap_approach_bias =
        ctx.cfg.get<float>(drone::cfg_key::mission_planner::path_planner::SNAP_APPROACH_BIAS,
                           planner_cfg.snap_approach_bias);

    auto planner_result = drone::planner::create_path_planner(planner_backend, planner_cfg);
    if (planner_result.is_err()) {
        DRONE_LOG_ERROR("[P4] {}", planner_result.error().message());
        return EXIT_FAILURE;
    }
    auto path_planner = std::move(planner_result).value();
    DRONE_LOG_INFO("Path planner: {}", path_planner->name());
    auto* grid_planner = dynamic_cast<drone::planner::IGridPlanner*>(path_planner.get());
    // Issue #821 — the concrete D*Lite planner exposes the responsiveness
    // diagnostic counters (no-path shadow-A* hit-rate, re-init causes, peak
    // search time). Null for a non-D*Lite backend (e.g. A*/RRT), in which case
    // the periodic [PlannerDiag] emit below is simply skipped.
    auto* dstar = dynamic_cast<drone::planner::DStarLitePlanner*>(path_planner.get());

    // ── HD-map static obstacles ─────────────────────────────
    StaticObstacleLayer obstacle_layer;
    obstacle_layer.load(ctx.cfg, grid_planner);

    auto avoider_backend = ctx.cfg.get<std::string>(
        drone::cfg_key::mission_planner::obstacle_avoider::BACKEND, "potential_field");
    auto avoider_result = drone::planner::create_obstacle_avoider(avoider_backend, influence_radius,
                                                                  repulsive_gain, &ctx.cfg);
    if (avoider_result.is_err()) {
        DRONE_LOG_ERROR("[P4] {}", avoider_result.error().message());
        return EXIT_FAILURE;
    }
    auto avoider = std::move(avoider_result).value();
    DRONE_LOG_INFO("Obstacle avoider: {}", avoider->name());

    // ── Geofence setup ─────────────────────────────────────
    Geofence   geofence;
    const bool geofence_cfg_enabled =
        ctx.cfg.get<bool>(drone::cfg_key::mission_planner::geofence::ENABLED, true);
    auto fence_json = ctx.cfg.section(drone::cfg_key::mission_planner::geofence::POLYGON);
    if (geofence_cfg_enabled && fence_json.is_array() && fence_json.size() >= 3) {
        std::vector<GeoVertex> vertices;
        for (const auto& v : fence_json) {
            vertices.push_back({v.value("x", 0.0f), v.value("y", 0.0f)});
        }
        geofence.set_polygon(vertices);
        float alt_floor =
            ctx.cfg.get<float>(drone::cfg_key::mission_planner::geofence::ALTITUDE_FLOOR_M, 0.0f);
        float alt_ceiling = ctx.cfg.get<float>(
            drone::cfg_key::mission_planner::geofence::ALTITUDE_CEILING_M, 120.0f);
        geofence.set_altitude_limits(alt_floor, alt_ceiling);
        geofence.set_warning_margin(
            ctx.cfg.get<float>(drone::cfg_key::mission_planner::geofence::WARNING_MARGIN_M, 5.0f));
        geofence.set_altitude_tolerance(ctx.cfg.get<float>(
            drone::cfg_key::mission_planner::geofence::ALTITUDE_TOLERANCE_M, 0.5f));
        geofence.enable(true);
        DRONE_LOG_INFO(
            "Geofence: {} vertices, alt [{:.0f}, {:.0f}]m, margin {:.0f}m", vertices.size(),
            alt_floor, alt_ceiling,
            ctx.cfg.get<float>(drone::cfg_key::mission_planner::geofence::WARNING_MARGIN_M, 5.0f));
    } else {
        DRONE_LOG_INFO("Geofence: disabled ({})",
                       geofence_cfg_enabled ? "no polygon configured" : "disabled by config");
    }

    // ── Create extracted subsystems ─────────────────────────
    const float rtl_acceptance_m =
        ctx.cfg.get<float>(drone::cfg_key::mission_planner::RTL_ACCEPTANCE_RADIUS_M, 1.5f);
    const float landed_alt_m =
        ctx.cfg.get<float>(drone::cfg_key::mission_planner::LANDED_ALTITUDE_M, 0.5f);
    const int rtl_min_dwell_s =
        ctx.cfg.get<int>(drone::cfg_key::mission_planner::RTL_MIN_DWELL_SECONDS, 5);
    const float survey_duration =
        ctx.cfg.get<float>(drone::cfg_key::mission_planner::SURVEY_DURATION_S, 0.0f);
    const float survey_yaw_rate =
        ctx.cfg.get<float>(drone::cfg_key::mission_planner::SURVEY_YAW_RATE, 0.3f);

    // Collision recovery config (Issue #226)
    const bool collision_recovery_enabled =
        ctx.cfg.get<bool>(drone::cfg_key::mission_planner::collision_recovery::ENABLED, true);
    const float collision_climb_delta = ctx.cfg.get<float>(
        drone::cfg_key::mission_planner::collision_recovery::CLIMB_DELTA_M, 3.0f);
    const float collision_hover_duration = ctx.cfg.get<float>(
        drone::cfg_key::mission_planner::collision_recovery::HOVER_DURATION_S, 2.0f);

    // Stuck detector config (Issue #503)
    drone::planner::StuckDetector::Config stuck_cfg{};
    stuck_cfg.enabled = ctx.cfg.get<bool>(drone::cfg_key::mission_planner::stuck_detector::ENABLED,
                                          true);
    stuck_cfg.window_s =
        ctx.cfg.get<float>(drone::cfg_key::mission_planner::stuck_detector::WINDOW_S, 3.0f);
    stuck_cfg.min_movement_m =
        ctx.cfg.get<float>(drone::cfg_key::mission_planner::stuck_detector::MIN_MOVEMENT_M, 0.5f);
    stuck_cfg.backoff_duration_s = ctx.cfg.get<float>(
        drone::cfg_key::mission_planner::stuck_detector::BACKOFF_DURATION_S, 2.0f);
    stuck_cfg.backoff_speed_mps = ctx.cfg.get<float>(
        drone::cfg_key::mission_planner::stuck_detector::BACKOFF_SPEED_MPS, 1.0f);
    stuck_cfg.max_stuck_count = static_cast<uint32_t>(
        ctx.cfg.get<int>(drone::cfg_key::mission_planner::stuck_detector::MAX_STUCK_COUNT, 3));

    // Sanity-warn if min_movement_m is loose vs the slowest waypoint speed
    // (Issue #503 review).  The detector fires when displacement over the
    // window falls below min_movement_m; at a legitimately slow cruise the
    // drone might cover less than min_movement_m per window_s and
    // erroneously trigger STUCK.  Warn if any waypoint's expected
    // displacement (speed × window_s) is less than min_movement_m.
    if (stuck_cfg.enabled && !wp_json.is_null() && wp_json.is_array()) {
        const float cruise_default =
            ctx.cfg.get<float>(drone::cfg_key::mission_planner::CRUISE_SPEED_MPS, 2.0f);
        for (const auto& w : wp_json) {
            const float speed         = w.value("speed", cruise_default);
            const float expected_disp = speed * stuck_cfg.window_s;
            if (expected_disp < stuck_cfg.min_movement_m) {
                DRONE_LOG_WARN("[StuckDetector] waypoint speed {:.2f} m/s × window {:.2f} s "
                               "= {:.2f} m < min_movement_m {:.2f} m — may false-positive",
                               speed, stuck_cfg.window_s, expected_disp, stuck_cfg.min_movement_m);
            }
        }
    }

    // Cache avoider's influence_radius so mission_state_tick's DIAG counter
    // uses the same value the avoider actually uses (was a magic 10.0f).
    const float avoider_influence_radius = ctx.cfg.get<float>(
        drone::cfg_key::mission_planner::obstacle_avoidance::INFLUENCE_RADIUS_M, 5.0f);

    drone::planner::StateTickConfig tick_cfg{};
    tick_cfg.takeoff_alt_m = takeoff_alt;
    tick_cfg.takeoff_timeout_s =
        validate_and_clamp<int>(ctx.cfg, drone::cfg_key::mission_planner::TAKEOFF_TIMEOUT_S, 60, 10,
                                300, "takeoff_timeout_s");
    tick_cfg.rtl_acceptance_m           = rtl_acceptance_m;
    tick_cfg.landed_alt_m               = landed_alt_m;
    tick_cfg.rtl_min_dwell_s            = rtl_min_dwell_s;
    tick_cfg.survey_duration_s          = survey_duration;
    tick_cfg.survey_yaw_rate            = survey_yaw_rate;
    tick_cfg.collision_recovery_enabled = collision_recovery_enabled;
    tick_cfg.collision_climb_delta_m    = collision_climb_delta;
    tick_cfg.collision_hover_duration_s = collision_hover_duration;
    tick_cfg.stuck_detector             = stuck_cfg;
    tick_cfg.avoider_influence_radius_m = avoider_influence_radius;
    // Issue #740 (epic #727) — ARM-gate debounce window + Layer 4 post-ARM
    // settle gate.  Defensive-clamp-on-load policy via the
    // `validate_and_clamp` helper (anonymous namespace at top of this file)
    // — see PR #741 / PR #743 review for the rationale on why every tunable
    // gets validated at load: NaN/inf would silently disable safety gates;
    // values > the documented max suggest sensor mis-config (warranting
    // investigation, not a wider tuning range).  The helper collapses what
    // grew from 1 stanza (PR #743) to 4 stanzas (this PR) into one place.
    //
    // **`takeoff_settle_observations` — special-case clamp** (security P3
    // from the PR #763 review): the gate's `=0` value is the documented
    // *disable* sentinel.  Generic clamp-to-min-0 would silently fold a
    // typo'd negative ("-3" via copy-paste) into the disable sentinel.
    // Below: clamp negatives to 1 instead of 0; emit a separate WARN if
    // the resolved value is exactly 0 so an operator can never silently
    // ship a Layer-4-disabled production config.
    tick_cfg.preflight_armable_stable_s = validate_and_clamp<float>(
        ctx.cfg, drone::cfg_key::mission_planner::PREFLIGHT_ARMABLE_STABLE_S, 3.0f, 0.0f, 30.0f,
        "preflight_armable_stable_s");

    constexpr int kMaxSettleObs = 1000;
    int           settle_obs_raw =
        ctx.cfg.get<int>(drone::cfg_key::mission_planner::TAKEOFF_SETTLE_OBSERVATIONS, 30);
    if (settle_obs_raw < 0) {
        DRONE_LOG_WARN("[Planner] takeoff_settle_observations {} is negative — clamping to 1. "
                       "(0 is the disable sentinel; a negative typo MUST NOT silently disable "
                       "the Layer 4 settle gate.)",
                       settle_obs_raw);
        settle_obs_raw = 1;
    } else if (settle_obs_raw > kMaxSettleObs) {
        DRONE_LOG_WARN("[Planner] takeoff_settle_observations {} > {} — clamping. "
                       "Values that high suggest sensor mis-config rather than a tuning need.",
                       settle_obs_raw, kMaxSettleObs);
        settle_obs_raw = kMaxSettleObs;
    }
    if (settle_obs_raw == 0) {
        DRONE_LOG_WARN("[Planner] takeoff_settle_observations = 0 — Layer 4 settle gate "
                       "DISABLED (legacy immediate-takeoff-on-armed).  Intended ONLY for "
                       "headless dev configs and unit-test fixtures; production should set "
                       ">= 1 (default 30).  See `mission_state_tick.h::tick_preflight` for the "
                       "asymmetric-rotor-spin-up failure mode this gate prevents (Issue #740 / "
                       "#746 evidence).");
    }
    tick_cfg.takeoff_settle_observations = settle_obs_raw;
    tick_cfg.takeoff_max_tilt_deg =
        validate_and_clamp<float>(ctx.cfg, drone::cfg_key::mission_planner::TAKEOFF_MAX_TILT_DEG,
                                  5.0f, 0.0f, 45.0f, "takeoff_max_tilt_deg");
    tick_cfg.takeoff_max_velocity_mps = validate_and_clamp<float>(
        ctx.cfg, drone::cfg_key::mission_planner::TAKEOFF_MAX_VELOCITY_MPS, 0.3f, 0.0f, 5.0f,
        "takeoff_max_velocity_mps");

    // Issue #718 — PREFLIGHT timeout escalation tunables.  Both
    // default to "0 disables the escalation" so headless dev configs
    // and the existing unit-test fixture keep the legacy hold-forever
    // behaviour.  Production defaults (set in config/default.json):
    // warn=30s, timeout=60s — gives 2.5x margin over the worst-case
    // ~22s preflight wait observed in the PR #763 smoke sweep.
    tick_cfg.preflight_warn_s = validate_and_clamp<int>(
        ctx.cfg, drone::cfg_key::mission_planner::PREFLIGHT_WARN_S, 30, 0, 600, "preflight_warn_s");
    tick_cfg.preflight_timeout_s =
        validate_and_clamp<int>(ctx.cfg, drone::cfg_key::mission_planner::PREFLIGHT_TIMEOUT_S, 60,
                                0, 1800, "preflight_timeout_s");
    if (tick_cfg.preflight_timeout_s > 0 &&
        tick_cfg.preflight_warn_s >= tick_cfg.preflight_timeout_s) {
        // PR #775 review fix (security P3): WARN-only used to leave the
        // invariant unenforced — a tampered or misconfigured
        // `preflight_warn_s: 1800, preflight_timeout_s: 30` would let
        // both values through unchanged and the operator-visible
        // escalation runway would be silently meaningless.  Now we
        // clamp `preflight_warn_s` to `preflight_timeout_s - 1` so the
        // WARN log is guaranteed to fire at least one tick before the
        // DISARM escalation.
        const int clamped_warn = std::max(0, tick_cfg.preflight_timeout_s - 1);
        DRONE_LOG_WARN("[Planner] preflight_warn_s ({}) >= preflight_timeout_s ({}) — "
                       "clamping preflight_warn_s to {} (preflight_timeout_s - 1) so the WARN "
                       "log fires before the timeout escalation.  Update config to "
                       "preflight_warn_s < preflight_timeout_s to silence this warning.",
                       tick_cfg.preflight_warn_s, tick_cfg.preflight_timeout_s, clamped_warn);
        tick_cfg.preflight_warn_s = clamped_warn;
    }

    const auto gazebo_stats_topic = ctx.cfg.get<std::string>(
        drone::cfg_key::mission_planner::stuck_detector::GAZEBO_STATS_TOPIC, "");
#ifdef HAVE_GAZEBO
    std::optional<GazeboProgressClock> gazebo_progress_clock;
#endif
    if (!gazebo_stats_topic.empty()) {
#ifdef HAVE_GAZEBO
        gazebo_progress_clock.emplace();
        if (!gazebo_progress_clock->subscribe(gazebo_stats_topic)) {
            DRONE_LOG_ERROR("[StuckDetector] Cannot subscribe to Gazebo stats '{}'",
                            gazebo_stats_topic);
            return 1;
        }
        constexpr auto kGazeboClockStartupTimeout = std::chrono::seconds(5);
        if (!gazebo_progress_clock->wait_for_first_sample(kGazeboClockStartupTimeout)) {
            DRONE_LOG_ERROR("[StuckDetector] No valid Gazebo time from '{}' within {}s",
                            gazebo_stats_topic, kGazeboClockStartupTimeout.count());
            return 1;
        }
        tick_cfg.stuck_uses_gazebo_time = true;
        DRONE_LOG_INFO("[StuckDetector] Navigation progress uses Gazebo stats '{}'",
                       gazebo_stats_topic);
#else
        DRONE_LOG_ERROR("[StuckDetector] Gazebo stats configured without Gazebo transport support");
        return 1;
#endif
    }

    MissionStateTick      state_tick(tick_cfg);
    FaultResponseExecutor fault_exec;
    GCSCommandHandler     gcs_handler;
    auto                  send_fc = [&](drone::ipc::FCCommandType cmd, float p) {
        return send_fc_command(*fc_cmd_pub, cmd, p);
    };

    // ── Create fault manager (config-driven thresholds) ────
    FaultManager fault_mgr(ctx.cfg);

    // ── PATH A voxel subscriber (Epic #520 / Issue #608) ──
    // Gated on mission_planner.occupancy_grid.voxel_input.enabled; polled
    // each planning tick alongside the detected-objects stream.  Stays on
    // the main thread so P4's "single-threaded planner" invariant holds.
    const bool voxel_input_enabled = ctx.cfg.get<bool>(
        drone::cfg_key::mission_planner::occupancy_grid::VOXEL_INPUT_ENABLED, false);
    const float voxel_input_clamp_m = ctx.cfg.get<float>(
        drone::cfg_key::mission_planner::occupancy_grid::VOXEL_INPUT_POSITION_CLAMP_M, 1000.0f);
    float voxel_input_min_confidence = ctx.cfg.get<float>(
        drone::cfg_key::mission_planner::occupancy_grid::VOXEL_INPUT_MIN_CONFIDENCE, 0.3f);
    // PR #660 P2 review: clamp voxel_input.min_confidence to [0, 1].
    // Out-of-range values silently DoS the grid: a value > 1.0 fails the
    // `confidence < min_confidence` gate at occupancy_grid_3d.h for every
    // voxel, leaving the static grid permanently empty so the drone flies
    // through obstacles with no repulsive field.  A negative value
    // disables filtering entirely.  SemanticVoxel::validate() already
    // clamps wire-format confidence to [0, 1], so the only path for an
    // out-of-range filter threshold is config tampering / typos.
    if (!std::isfinite(voxel_input_min_confidence) || voxel_input_min_confidence < 0.0f ||
        voxel_input_min_confidence > 1.0f) {
        const float raw            = voxel_input_min_confidence;
        voxel_input_min_confidence = std::clamp(std::isfinite(raw) ? raw : 0.0f, 0.0f, 1.0f);
        DRONE_LOG_WARN("[VoxelSub] voxel_input.min_confidence {:.2f} outside [0, 1] — "
                       "clamping to {:.2f}.  >1.0 would drop all voxels (silent DoS); "
                       "<0.0 disables filter; NaN treated as 0.",
                       raw, voxel_input_min_confidence);
    }
    // P2-F from PR #641 review: warn on the silent-misconfig trap where
    // an operator enables the instance gate but forgets to subscribe to
    // /semantic_voxels.  The gate is configured but no batches arrive,
    // so it never trips — looks like the gate is "off" when it isn't.
    if (planner_cfg.voxel_instance_promotion_observations > 0 && !voxel_input_enabled) {
        DRONE_LOG_WARN("[VoxelSub] instance_promotion_observations={} configured but "
                       "voxel_input.enabled=false — gate is inert (no /semantic_voxels "
                       "subscriber).  Either set voxel_input.enabled=true or set "
                       "instance_promotion_observations=0",
                       planner_cfg.voxel_instance_promotion_observations);
    }
    std::unique_ptr<drone::ipc::ISubscriber<drone::ipc::SemanticVoxelBatch>> voxel_sub;
    if (voxel_input_enabled) {
        if (grid_planner == nullptr) {
            DRONE_LOG_ERROR(
                "[VoxelSub] voxel_input.enabled=true but path planner is not grid-based "
                "— voxel input disabled");
        } else {
            voxel_sub = ctx.bus.subscribe<drone::ipc::SemanticVoxelBatch>(
                drone::ipc::topics::SEMANTIC_VOXELS);
            // Suppress detector-path static promotion while voxel input is active.
            // Otherwise `update_from_objects()` + `color_contour + depth` flood
            // the static layer with ghost cells faster than the mask-aware PATH A
            // voxels can make an impact on the repulsive field (uncovered during
            // scenario-33 end-to-end testing — 1286 promoted cells, mostly false
            // positives, dominated the avoider over 5 real wall cells).  The
            // dynamic TTL layer keeps populating, so reactive avoidance of
            // moving objects still works.
            grid_planner->set_promotion_paused(true);
            // Issue #645 — radar-confirmed bypass.  When enabled, radar-
            // confirmed tracks promote into the static layer even with the
            // pause active.  Lets the strategic path planner see radar-
            // detected obstacles (otherwise only ObstacleAvoider3D's reactive
            // path knows about them via DetectedObjectList).
            const bool allow_radar_promotion = ctx.cfg.get<bool>(
                "mission_planner.occupancy_grid.voxel_input.allow_radar_promotion", false);
            grid_planner->set_allow_radar_promotion_when_paused(allow_radar_promotion);
            DRONE_LOG_INFO("[VoxelSub] Subscribed to {} (clamp={:.0f} m, min_conf={:.2f}); "
                           "detector-path static promotion PAUSED — PATH A is sole static-cell "
                           "source while voxel_input is enabled (radar bypass: {})",
                           drone::ipc::topics::SEMANTIC_VOXELS, voxel_input_clamp_m,
                           voxel_input_min_confidence, allow_radar_promotion ? "ON" : "OFF");
        }
    }

    // ── Issue #698 Fix #1 — cross-modal veto wiring (ADR-013 §2 item 4) ─
    // Gate is constructed unconditionally so it can be tested by ops via
    // config flips, but the gate pointer passed into insert_voxels is null
    // unless `cross_veto.enabled = true`.  Without that flag everything
    // continues to work exactly as before.
    const bool cross_veto_enabled = ctx.cfg.get<bool>(
        drone::cfg_key::mission_planner::occupancy_grid::cross_veto::ENABLED, false);

    drone::planner::RadarFovConfig fov_cfg;
    fov_cfg.fov_azimuth_rad =
        ctx.cfg.get<float>(std::string(drone::cfg_key::perception::radar::SECTION) +
                               drone::cfg_key::hal::FOV_AZIMUTH_RAD,
                           fov_cfg.fov_azimuth_rad);
    fov_cfg.fov_elevation_rad =
        ctx.cfg.get<float>(std::string(drone::cfg_key::perception::radar::SECTION) +
                               drone::cfg_key::hal::FOV_ELEVATION_RAD,
                           fov_cfg.fov_elevation_rad);
    fov_cfg.min_range_m = ctx.cfg.get<float>(
        std::string(drone::cfg_key::perception::radar::SECTION) + drone::cfg_key::hal::MIN_RANGE_M,
        fov_cfg.min_range_m);
    fov_cfg.max_range_m = ctx.cfg.get<float>(
        std::string(drone::cfg_key::perception::radar::SECTION) + drone::cfg_key::hal::MAX_RANGE_M,
        fov_cfg.max_range_m);

    drone::planner::CrossVetoPolicy veto_policy;
    veto_policy.short_range_m = ctx.cfg.get<float>(
        drone::cfg_key::mission_planner::occupancy_grid::cross_veto::SHORT_RANGE_M,
        veto_policy.short_range_m);
    {
        const auto staleness_ms = ctx.cfg.get<int>(
            drone::cfg_key::mission_planner::occupancy_grid::cross_veto::RADAR_MAX_STALENESS_MS,
            100);
        veto_policy.radar_max_staleness_ns = static_cast<uint64_t>(std::max(0, staleness_ms)) *
                                             1'000'000ULL;
    }
    veto_policy.min_gate_radius_m = ctx.cfg.get<float>(
        drone::cfg_key::mission_planner::occupancy_grid::cross_veto::GATE_MIN_RADIUS_M,
        veto_policy.min_gate_radius_m);
    {
        const auto residency_s = ctx.cfg.get<float>(
            drone::cfg_key::mission_planner::occupancy_grid::cross_veto::FOV_RESIDENCY_PROMOTE_S,
            2.0f);
        veto_policy.fov_residency_promote_ns =
            static_cast<uint64_t>(std::max(0.0f, residency_s) * 1.0e9f);
    }
    {
        const auto cap_s = ctx.cfg.get<float>(
            drone::cfg_key::mission_planner::occupancy_grid::cross_veto::DYNAMIC_AGE_CAP_S, 30.0f);
        veto_policy.dynamic_age_cap_ns = static_cast<uint64_t>(std::max(0.0f, cap_s) * 1.0e9f);
    }

    drone::planner::RadarFovGate radar_fov_gate(fov_cfg, veto_policy);

    // Subscribe to /radar_detections so the gate can answer
    // "is there a radar return near this cell" inside insert_voxels().
    // Only subscribe when cross_veto.enabled — disabled scenarios should
    // not pay the per-tick drain cost of a feature that is inactive.
    // (Copilot review flagged the unconditional subscription on PR #704.)
    std::unique_ptr<drone::ipc::ISubscriber<drone::ipc::RadarDetectionList>> radar_dets_sub;
    bool radar_sub_failed = false;
    if (cross_veto_enabled) {
        radar_dets_sub =
            ctx.bus.subscribe<drone::ipc::RadarDetectionList>(drone::ipc::topics::RADAR_DETECTIONS);
        if (!radar_dets_sub) {
            // Without a radar subscription the gate's `radar_initialized_`
            // stays false forever, every distant voxel promotion defers,
            // and the cross-veto gate is silently disabled.  Promote to
            // ERROR (instead of WARN) so the operator log surfaces the
            // failure during startup-review, and OR the radar-loss fault
            // bit into `status.active_faults` each planner tick below
            // so P7 / GCS see the cross-veto gate is operating blind.
            radar_sub_failed = true;
            DRONE_LOG_ERROR(
                "[CrossVeto] /radar_detections subscription FAILED — gate disabled, all "
                "distant PATH A promotions will defer.  Setting FAULT_PERCEPTION_DEAD on "
                "every planner tick so operator + GCS see the degraded state.  Check IPC "
                "bus and radar publisher health.");
        }
    }

    if (cross_veto_enabled) {
        DRONE_LOG_INFO("[CrossVeto] ENABLED — short_range={:.1f}m, gate_min_r={:.2f}m, "
                       "radar_staleness_ms={}, fov_residency_s={:.2f}, dynamic_age_cap_s={:.1f}; "
                       "radar FOV ±{:.1f}°×±{:.1f}° range=[{:.1f},{:.1f}]m",
                       veto_policy.short_range_m, veto_policy.min_gate_radius_m,
                       veto_policy.radar_max_staleness_ns / 1'000'000ULL,
                       veto_policy.fov_residency_promote_ns / 1.0e9,
                       veto_policy.dynamic_age_cap_ns / 1.0e9,
                       fov_cfg.fov_azimuth_rad * 180.0f / static_cast<float>(M_PI),
                       fov_cfg.fov_elevation_rad * 180.0f / static_cast<float>(M_PI),
                       fov_cfg.min_range_m, fov_cfg.max_range_m);
    } else {
        DRONE_LOG_INFO("[CrossVeto] disabled (cross_veto.enabled=false) — PATH A promotes "
                       "unconditionally (legacy behaviour)");
    }

    DRONE_LOG_INFO("Mission Planner READY — {} waypoints loaded", fsm.total_waypoints());
    drone::systemd::notify_ready();

    // ── Thread heartbeat + watchdog + health publisher ──────
    //
    // PR #775 review fix (P1, memory-safety + concurrency + api-contract
    // converged): `PlannerStallHandler` MUST be declared BEFORE
    // `ThreadWatchdog` so that destruction order (LIFO) is:
    //   1. `~ThreadWatchdog()` runs first — sets running_=false and
    //      joins the scan thread.  After this point, no further
    //      stuck-callback invocations are possible.
    //   2. `~PlannerStallHandler()` runs second — the destroyed
    //      `stalled_` atomic + `watched_thread_name_` string can no
    //      longer be touched by a dangling callback.
    //
    // The previous order (watchdog first, handler second) caused the
    // scan thread to fire the lambda with a dangling `this` during the
    // ~1 s window between handler destruction and watchdog join.  The
    // handler's own docstring (planner_stall_handler.h §"Capture-by-this")
    // already states the contract; this comment exists to lock the
    // declaration order against a future-reorder regression.
    auto                planning_hb = drone::util::ScopedHeartbeat("planning_loop", true);
    PlannerStallHandler stall_handler("planning_loop");

    // ── Optional benchmark profiler (Epic #523, Issue #571) ──
    // Opt-in via `benchmark.profiler.enabled`. When active, captures per-tick
    // latency for PlannerLoop / GeofenceCheck / FaultEval and dumps to JSON
    // on shutdown. See DR-022 for the priority-inversion analysis permitting
    // the mutex-protected record path on this flight-critical thread.
    //
    // Declared BEFORE `ThreadWatchdog` (Issue #765 PR 2 review, P2): the
    // stuck-callback installed below captures `profiler_ptr`, so the
    // profiler MUST outlive `~ThreadWatchdog`'s scan-thread join — same
    // LIFO must-outlive-the-watchdog rule as `stall_handler` above.  The
    // previous order (profiler after the watchdog) left `profiler_ptr`
    // dangling for any stuck-callback firing during the shutdown join
    // window → use-after-free.  Order is load-bearing; do not reorder.
    const bool benchmark_profiler_enabled =
        ctx.cfg.get<bool>(drone::cfg_key::benchmark::PROFILER_ENABLED, false);
    std::optional<drone::util::LatencyProfiler> benchmark_profiler;
    if (benchmark_profiler_enabled) {
        benchmark_profiler.emplace();
        DRONE_LOG_INFO("[Benchmark] LatencyProfiler enabled — stages: PlannerLoop, GeofenceCheck, "
                       "FaultEval");
    }
    drone::util::LatencyProfiler* profiler_ptr = benchmark_profiler ? &*benchmark_profiler
                                                                    : nullptr;

    // ── Issue #765 PR 2 — stuck-thread stack-trace capture ──
    // Install the SIGUSR1 handler BEFORE the ThreadWatchdog constructor
    // (which starts the scan thread): one-shot install() publishes config_
    // via its installed_ release-store before any capture could run, and no
    // scan thread exists yet to race it.  Gated on `watchdog.stack_trace.
    // enabled` (default true — the capture path is passive until a stall).
    // Durations go through validate_and_clamp (clamp ≥ floor) before the
    // unsigned-ns cast inside TraceCaptureConfig, per the signed→unsigned
    // cast safety rule.  min_interval_s floor is 1 (NOT 0): 0 makes the
    // rate-limiter's `(now - last) < interval` always false → no limiting
    // → the stuck callback re-fires a tgkill + backtrace + ERROR log every
    // ~1 s scan while a thread stays stuck (a log/trace storm — the exact
    // thing the floor exists to prevent).  Disable capture entirely via
    // `enabled=false`, not via a zero interval (#765 PR 2 Copilot review).
    const bool stack_trace_enabled =
        ctx.cfg.get<bool>(drone::cfg_key::watchdog::stack_trace::ENABLED, true);
    if (stack_trace_enabled) {
        const int wait_ms = validate_and_clamp<int>(ctx.cfg,
                                                    drone::cfg_key::watchdog::stack_trace::WAIT_MS,
                                                    250, 10, 5000, "watchdog.stack_trace.wait_ms");
        const int min_interval_s =
            validate_and_clamp<int>(ctx.cfg, drone::cfg_key::watchdog::stack_trace::MIN_INTERVAL_S,
                                    30, 1, 3600, "watchdog.stack_trace.min_interval_s");
        drone::util::TraceCaptureConfig tc_cfg;
        tc_cfg.wait_timeout = std::chrono::milliseconds(wait_ms);
        tc_cfg.min_interval = std::chrono::seconds(min_interval_s);
        if (drone::util::StackTraceCapture::instance().install(tc_cfg)) {
            DRONE_LOG_INFO("[StackTrace] enabled — wait={}ms min_interval={}s", wait_ms,
                           min_interval_s);
        } else {
            DRONE_LOG_WARN("[StackTrace] install failed — stuck-thread traces unavailable");
        }
        // Wire the capturer NOW — before the ThreadWatchdog ctor starts the
        // scan thread (Issue #765 PR 2 review, P3).  `trace_capturer_` is a
        // non-atomic std::function read by on_stuck() on the scan thread; by
        // setting it before any scan thread exists, the write is sequenced
        // ahead of every read with no synchronisation needed.  (Setting it
        // after set_stuck_callback would race the scan thread.)  The lambda
        // captures only the StackTraceCapture singleton — no profiler_ptr /
        // handler lifetime dependency.
        stall_handler.set_trace_capturer([](pid_t tid, const char* name) {
            return drone::util::StackTraceCapture::instance().capture_and_log(tid, name);
        });
    }

    drone::util::ThreadWatchdog watchdog(drone::systemd::thread_watchdog_config());
    auto                        thread_health_pub = ctx.bus.advertise<drone::ipc::ThreadHealth>(
        drone::ipc::topics::THREAD_HEALTH_MISSION_PLANNER);
    drone::util::ThreadHealthPublisher health_publisher(*thread_health_pub, "mission_planner",
                                                        watchdog);
    uint32_t                           health_tick = 0;

    // Install the watchdog stuck-callback now that the watchdog exists and
    // `profiler_ptr` + the trace capturer are already wired.  Callback fires
    // on the watchdog scan thread when any registered thread is detected
    // stuck; the handler logs the diagnostic dump, captures the stuck
    // thread's stack trace (if enabled), and sets the FAULT_PLANNER_STALL
    // event flag only for the watched thread (planning_loop).
    watchdog.set_stuck_callback(stall_handler.make_callback(profiler_ptr));

    // ── Main planning loop (10 Hz) ──────────────────────────
    // Execution order contract:
    //   1. Read inputs → 2. Pose staleness → 3. Obstacle cross-check →
    //   4. Geofence → 5. Fault evaluate → 6. GCS commands →
    //   7. Fault execute → 8. State tick → 9. Publish status
    uint64_t pose_stale_count = 0;
    uint64_t loop_tick        = 0;

    while (g_running.load(std::memory_order_acquire)) {
        drone::util::ThreadHeartbeatRegistry::instance().touch(planning_hb.handle());
        drone::systemd::notify_watchdog(watchdog);
        drone::util::FrameDiagnostics             diag(loop_tick);
        drone::util::ScopedDiagTimer              loop_timer(diag, "PlannerLoop");
        std::optional<drone::util::ScopedLatency> bench_loop;
        // DR-022: profiler mutex is safe here — single-threaded planner loop
        // at 10 Hz, mutex hold-time <100ns vs multi-ms tick work, opt-in only.
        if (profiler_ptr) bench_loop.emplace(*profiler_ptr, "PlannerLoop");

        // ── 1. Read inputs ──────────────────────────────────
        drone::ipc::Pose pose{};
        // Issue #720 / #722 — the stale-message filter is now applied at the
        // ZenohSubscriber wrapper level (default-on).  The pose subscriber
        // above uses default `filter_pre_birth_messages = true`, so pre-birth
        // poses from a previous P3 session never reach this `receive()` call.
        bool got_pose = pose_sub->receive(pose);
        if (got_pose) {
            // Issue #698 Fix #1 — keep the cross-veto gate's pose cache fresh.
            // Cheap (vector + quaternion conjugate); safe to call every tick
            // even if the gate is disabled (the gate just stores the pose).
            radar_fov_gate.set_pose(pose);
        }

        drone::ipc::DetectedObjectList objects{};
        obj_sub->receive(objects);

        // ── 1a. Drain /radar_detections so the cross-veto gate's cache is
        // current before insert_voxels() queries it.  Issue #698 Fix #1.
        // We keep only the latest message — the gate doesn't need history.
        if (radar_dets_sub) {
            drone::ipc::RadarDetectionList latest_radar{};
            bool                           got_any_radar = false;
            for (int i = 0; i < 16; ++i) {  // bounded drain — single tick budget
                drone::ipc::RadarDetectionList next{};
                if (!radar_dets_sub->receive(next)) break;
                latest_radar  = next;
                got_any_radar = true;
            }
            if (got_any_radar) {
                const auto now_ns =
                    static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(
                                              std::chrono::steady_clock::now().time_since_epoch())
                                              .count());
                radar_fov_gate.set_radar_detections(latest_radar, now_ns);
            }
        }

        // ── 1b. Drain PATH A voxel batches (Epic #520 / Issue #608) ──
        // Polled on the planner thread to preserve P4's single-threaded
        // invariant.  Each batch is validated, clamped, and inserted into
        // the occupancy grid's static layer.  Non-empty inserts invalidate
        // the cached path via the GridPlannerBase::insert_voxels hook.
        if (voxel_sub && grid_planner) {
            uint32_t batches_drained        = 0;
            uint32_t inserted_total         = 0;
            uint32_t dropped_total          = 0;
            uint32_t instance_skipped_total = 0;  // Phase 3 gate rejections
            uint32_t voxels_with_instance   = 0;  // count of voxels carrying instance_id != 0
            uint32_t voxels_total           = 0;
            for (;;) {
                drone::ipc::SemanticVoxelBatch batch{};
                if (!voxel_sub->receive(batch)) break;
                if (!batch.validate()) {
                    DRONE_LOG_WARN("[VoxelSub] rejected malformed batch (num_voxels={})",
                                   batch.num_voxels);
                    continue;
                }
                // Issue #638 Phase 4 P3 from PR #642 review: detect the
                // binary-version-mismatch trap.  If the gate is enabled
                // (Phase 3 binary loaded) but all incoming voxels carry
                // `instance_id == 0` (producer is Phase-pre-#639 binary,
                // didn't run the clusterer/tracker), every voxel is
                // rejected as noise and the grid stays empty silently.
                voxels_total += batch.num_voxels;
                for (uint32_t i = 0; i < batch.num_voxels; ++i) {
                    if (batch.voxels[i].instance_id != 0) ++voxels_with_instance;
                }
                // Issue #698 Fix #1 — when cross_veto is enabled, pass the
                // gate so insert_voxels can apply the ADR-013 §2 item 4
                // promotion rule.  The gate carries its own cached pose
                // from the most recent set_pose() call (line 624 above), so
                // we do NOT gate on `got_pose` — that bug intermittently
                // disabled the veto whenever a tick happened to miss a
                // pose message (Copilot review on PR #704).
                drone::planner::RadarFovGate* gate_for_veto = cross_veto_enabled ? &radar_fov_gate
                                                                                 : nullptr;
                auto stats = grid_planner->insert_voxels(batch.voxels, batch.num_voxels,
                                                         voxel_input_clamp_m,
                                                         voxel_input_min_confidence, gate_for_veto);
                inserted_total += static_cast<uint32_t>(stats.inserted);
                dropped_total += static_cast<uint32_t>(
                    stats.clamped_dropped + stats.low_confidence_dropped + stats.out_of_bounds);
                instance_skipped_total += static_cast<uint32_t>(stats.instance_skipped);
                ++batches_drained;
                // Hard cap on drain iterations per tick — a runaway publisher
                // must not starve the planning loop.
                if (batches_drained >= 10) break;
            }
            // Phase 4 P3: one-shot binary-version-mismatch self-check.
            // First time the gate is active and we've seen ≥ 100 voxels
            // total but ZERO carry an instance_id, log a one-time fatal
            // configuration warning — operators don't have to wait for
            // the throttled rejection log to figure out why the drone
            // isn't seeing obstacles.
            static bool version_mismatch_warned = false;
            if (planner_cfg.voxel_instance_promotion_observations > 0 && !version_mismatch_warned &&
                voxels_total >= 100 && voxels_with_instance == 0) {
                DRONE_LOG_ERROR(
                    "[VoxelSub] Binary version mismatch: instance gate is enabled "
                    "(instance_promotion_observations={}) but all {} received voxels carry "
                    "instance_id=0.  P2 likely runs a pre-#639 binary that doesn't run the "
                    "clusterer/tracker — every voxel is being rejected as noise and the grid "
                    "will stay empty.  Either rebuild + redeploy P2, or set "
                    "instance_promotion_observations=0 to fall back to per-cell promotion.",
                    planner_cfg.voxel_instance_promotion_observations, voxels_total);
                version_mismatch_warned = true;
            }
            if (batches_drained > 0) {
                DRONE_LOG_INFO("[VoxelSub] tick={} batches={} inserted={} dropped={} "
                               "instance_skipped={}",
                               loop_tick, batches_drained, inserted_total, dropped_total,
                               instance_skipped_total);
                // Issue #638 P1-A from PR #641 review: when the instance
                // gate is rejecting all voxels (publisher alive, gate
                // suppressing every batch), the failure mode looks
                // identical to a dead publisher (`inserted=0 dropped=0`).
                // Surface it explicitly so an operator can distinguish
                // gate-misconfig from sensor silence.  Throttled to
                // every 10 ticks (~1 s at 10 Hz) to avoid log floods.
                if (instance_skipped_total > 0 && inserted_total == 0 && (loop_tick % 10) == 0) {
                    DRONE_LOG_WARN("[VoxelSub] instance gate rejecting all voxels "
                                   "({} skipped this tick) — check perception.path_a.cluster + "
                                   "tracker config and "
                                   "mission_planner.occupancy_grid.voxel_input.instance_promotion_"
                                   "observations",
                                   instance_skipped_total);
                }
            }
        }

        drone::ipc::FCState fc_state{};
        if (fc_state_sub->is_connected()) {
            fc_state_sub->receive(fc_state);
        }

        drone::ipc::SystemHealth sys_health{};
        if (health_sub->is_connected()) {
            health_sub->receive(sys_health);
        }

        // Issue #767: source via drone::util::get_clock() so the pose-staleness
        // gate (inline below + FaultManager.evaluate at line ~943) shares a
        // clock domain with the P3 producer (process3_slam_vio_nav/src/main.cpp,
        // also migrated in this PR).  Without this, MockClock-driven tests of
        // the staleness gate compute age = (real_wall - mocked_stamp), which is
        // meaningless.  Other steady_clock::now() callsites in this file are
        // tracked by the bulk-migration sweep (clock-modernisation epic #766).
        auto now_ns = drone::util::get_clock().now_ns();
        state_tick.start_if_disarmed(fsm, fc_state, now_ns);

        // ── 2. Pose staleness check (SAFETY CRITICAL, inline) ──
        const auto pose_age = fault_mgr.classify_pose_age(pose.timestamp_ns, now_ns);
        using PoseFreshness = drone::planner::FaultManager::PoseFreshness;
        if (pose_age.freshness == PoseFreshness::STALE) {
            ++pose_stale_count;
            const auto age_ms       = pose_age.age_ns / 1'000'000;
            const auto threshold_ms = fault_mgr.config().pose_stale_timeout_ns / 1'000'000;
            diag.add_warning("PoseInput", "Stale pose: " + std::to_string(age_ms) +
                                              "ms old (threshold: " + std::to_string(threshold_ms) +
                                              "ms)");
            if (pose_stale_count == 1 || pose_stale_count % 50 == 0) {
                DRONE_LOG_WARN("[Planner] STALE POSE detected "
                               "(#{}, age={}ms) — position may be unreliable!",
                               pose_stale_count, age_ms);
            }
        } else if (pose_age.freshness == PoseFreshness::FRESH && pose_stale_count > 0) {
            DRONE_LOG_INFO("[Planner] Pose freshness restored after {} stale readings",
                           pose_stale_count);
            pose_stale_count = 0;
        }

        // ── 3. Obstacle cross-check ─────────────────────────
        obstacle_layer.cross_check(objects, pose.quality, now_ns);

        // ── 4. Geofence check (airborne only, skip TAKEOFF) ─
        {
            drone::util::ScopedDiagTimer              fence_timer(diag, "GeofenceCheck");
            std::optional<drone::util::ScopedLatency> bench_fence;
            if (profiler_ptr) bench_fence.emplace(*profiler_ptr, "GeofenceCheck");
            if (geofence.is_enabled() && fsm.state() != MissionState::IDLE &&
                fsm.state() != MissionState::PREFLIGHT && fsm.state() != MissionState::TAKEOFF) {
                auto fence_result = geofence.check(static_cast<float>(pose.translation[0]),
                                                   static_cast<float>(pose.translation[1]),
                                                   fc_state.rel_alt);
                fault_mgr.set_geofence_violation(fence_result.violated);
                if (fence_result.violated) {
                    DRONE_LOG_WARN("Geofence: VIOLATED — {}", fence_result.message);
                    diag.add_warning("Geofence", fence_result.message);
                } else if (fence_result.margin_m < 0.0f &&
                           std::abs(fence_result.margin_m) < geofence.warning_margin()) {
                    diag.add_warning("Geofence", "Approaching boundary — margin " +
                                                     std::to_string(static_cast<int>(
                                                         std::abs(fence_result.margin_m))) +
                                                     "m");
                }
            } else {
                fault_mgr.set_geofence_violation(false);
            }
        }

        // ── 5. Fault evaluate ───────────────────────────────
        // Issue #718 — consume the PREFLIGHT-timeout event from the
        // state-tick (set when `tick_preflight` fires the stuck-timer
        // escalation) and the planner-stall event from the watchdog
        // callback handler.  Latched-once: each event flag is cleared
        // by consume, and FaultManager's escalation-only policy keeps
        // the fault bit raised until `reset()` runs (next mission).
        fault_mgr.set_preflight_timeout(state_tick.consume_preflight_timeout_event());
        drone::ipc::TrajectoryHoldStatus hold_status{};
        auto&                            flight_state = state_tick.flight_state();
        if (hold_status_sub->receive(hold_status)) {
            flight_state.observe_trajectory_hold(hold_status, now_ns, fc_state.armed);
        }
        const bool watchdog_stall = stall_handler.consume_event();
        fault_mgr.set_planner_stall(watchdog_stall || flight_state.trajectory_hold_active);

        auto fault = [&]() {
            drone::util::ScopedDiagTimer              t(diag, "FaultEval");
            std::optional<drone::util::ScopedLatency> bench_fault;
            if (profiler_ptr) bench_fault.emplace(*profiler_ptr, "FaultEval");
            const auto mission_state    = fsm.state();
            const bool monitor_required = mission_state != drone::ipc::MissionState::IDLE &&
                                          mission_state != drone::ipc::MissionState::PREFLIGHT;
            const bool pre_takeoff = mission_state == MissionState::PREFLIGHT ||
                                     (mission_state == MissionState::IDLE && !fc_state.armed);
            return fault_mgr.evaluate(sys_health, fc_state, pose.timestamp_ns, now_ns, pose.quality,
                                      monitor_required, pre_takeoff);
        }();

        // ── 6. GCS commands ─────────────────────────────────
        // Give operator LAND precedence over a Hold timeout on the same tick.
        gcs_handler.process(*gcs_sub, *mission_upload_sub, fsm, send_fc, *traj_pub, flight_state,
                            pose, diag);

        // ── 7. Fault execute ────────────────────────────────
        fault_exec.execute(fault, fsm, send_fc, *traj_pub, flight_state, now_ns, pose);
        fault_exec.log_new_faults(fault.active_faults);

        // ── 8. State tick ───────────────────────────────────
        drone::ipc::TakeoffResult takeoff_result{};
        if (fsm.state() == MissionState::TAKEOFF && takeoff_result_sub->receive(takeoff_result)) {
            state_tick.observe_takeoff_result(takeoff_result);
        }
        const auto preflight =
            fsm.state() == MissionState::PREFLIGHT
                ? drone::planner::PreflightReadiness{fault.recommended_action <
                                                             FaultAction::LOITER &&
                                                         fault_mgr.critical_workers_ready(now_ns),
                                                     state_tick.has_fresh_fc_state(fc_state,
                                                                                   now_ns)}
                : drone::planner::PreflightReadiness{};
        std::optional<StuckDetector::TimePoint> gazebo_time;
#ifdef HAVE_GAZEBO
        if (gazebo_progress_clock) gazebo_time = gazebo_progress_clock->latest();
#endif
        state_tick.tick(fsm, pose, fc_state, objects, *path_planner, grid_planner, *avoider,
                        obstacle_layer, *traj_pub, *payload_pub, send_fc,
                        gcs_handler.active_correlation_id(), diag, preflight, gazebo_time);

        // ── 8a. Issue #698 Fix #1 — advance per-cell FOV-residency ─
        // counters so cells outside the radar FOV with no return get a
        // chance to age into the single-modality-promote escape hatch.
        // Cheap (O(N) over dynamic cells, ~80 µs at scenario-33 worst case).
        // Only runs when cross_veto is enabled — disabled grid pays nothing.
        if (cross_veto_enabled && grid_planner) {
            const auto now_ns =
                static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(
                                          std::chrono::steady_clock::now().time_since_epoch())
                                          .count());
            radar_fov_gate.tick_residency(grid_planner->grid_dynamic_cell_keys(),
                                          grid_planner->grid_resolution_m(), now_ns);
        }

        // Handle fault reset on landing
        if (state_tick.consume_fault_reset()) {
            flight_state.trajectory_hold_active = false;
            fault_mgr.reset();
            fault_exec.reset();
        }

        // ── 9. Publish status + health + diagnostics ────────
        drone::ipc::MissionStatus status{};
        status.timestamp_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
                                  std::chrono::steady_clock::now().time_since_epoch())
                                  .count();
        status.correlation_id   = gcs_handler.active_correlation_id();
        status.state            = fsm.state();
        status.current_waypoint = static_cast<uint32_t>(fsm.current_wp_index());
        status.total_waypoints  = static_cast<uint32_t>(fsm.total_waypoints());
        status.progress_percent = fsm.total_waypoints() > 0
                                      ? 100.0f * fsm.current_wp_index() / fsm.total_waypoints()
                                      : 0.0f;
        status.mission_active   = (fsm.state() != MissionState::IDLE);
        // Synthesize FAULT_STUCK into the published bitmask when the stuck
        // detector has escalated to LOITER (Issue #503 review): without this,
        // GCS + P7 health monitor would see active_faults=0 while the drone
        // is in fault-triggered LOITER waiting for operator intervention.
        status.active_faults = fault.active_faults;
        if (state_tick.flight_state().stuck_fault_active) {
            status.active_faults |= drone::ipc::FaultType::FAULT_STUCK;
        }
        // Cross-veto gate operating blind because /radar_detections never
        // came up: surface as FAULT_PERCEPTION_DEAD so the system-health
        // monitor + GCS see the degraded state instead of treating the
        // run as nominal while every distant voxel defers.
        if (radar_sub_failed) {
            status.active_faults |= drone::ipc::FaultType::FAULT_PERCEPTION_DEAD;
        }
        if (flight_state.takeoff_unconfirmed) {
            status.active_faults |= drone::ipc::FaultType::FAULT_TAKEOFF_UNCONFIRMED;
        }
        status.fault_action = static_cast<uint8_t>(
            flight_state.takeoff_unconfirmed && fsm.state() == MissionState::LOITER
                ? std::max(fault.recommended_action, FaultAction::LOITER)
                : fault.recommended_action);
        status_pub->publish(status);

        ++health_tick;
        if (health_tick % static_cast<uint32_t>(std::max(1, 1000 / loop_sleep_ms)) == 0) {
            health_publisher.publish_snapshot();
        }

        // Issue #821 — emit the planner responsiveness diagnostics every ~5 s
        // (cumulative counters). WHY here, not in do_search(): the counters are
        // updated on the hot planning path but must be LOGGED off it — one line
        // per ~50 ticks, parsed by tests/lib_scenario_logging.sh `_report_
        // planner`, so every scenario run records: how many hovers were actually
        // rescuable by a complete A* (no_path_astar_recoverable / no_path), how
        // much re-init churn (goal-flip = snap-goal), and the peak search spike.
        if (dstar != nullptr &&
            health_tick % static_cast<uint32_t>(std::max(1, 5000 / loop_sleep_ms)) == 0) {
            DRONE_LOG_INFO("[PlannerDiag] no_path={} astar_recoverable={} reinit={} "
                           "(goal_flip={} km={} queue={} changes={}) max_search_ms={:.1f}",
                           dstar->no_path_count(), dstar->no_path_astar_recoverable(),
                           dstar->reinit_count(), dstar->reinit_goal_flip(), dstar->reinit_km(),
                           dstar->reinit_queue(), dstar->reinit_changes(),
                           static_cast<double>(dstar->max_search_us()) / 1000.0);
        }

        if (diag.has_errors() || diag.has_warnings()) {
            diag.log_summary("MissionPlanner");
        }

        // Log IPC latency summaries
        pose_sub->log_latency_if_due();
        obj_sub->log_latency_if_due();
        fc_state_sub->log_latency_if_due();
        if (gcs_sub) gcs_sub->log_latency_if_due();
        if (mission_upload_sub) mission_upload_sub->log_latency_if_due();
        if (health_sub) health_sub->log_latency_if_due();

        ++loop_tick;
        std::this_thread::sleep_for(std::chrono::milliseconds(loop_sleep_ms));
    }

    // ── Benchmark profiler JSON dump (Issue #571 wiring) ──────
    // Dump before notify_stopping() so the I/O is under the active-state
    // watchdog and any failure is logged at ERROR (not a shutdown-window
    // WARN). P4 is single-threaded so the loop exit above is enough to
    // guarantee the profiler's mutex is uncontended. DR-022 covers the
    // flight-critical analysis.
    if (benchmark_profiler) {
        const std::string output_dir = ctx.cfg.get<std::string>(
            drone::cfg_key::benchmark::PROFILER_OUTPUT_DIR, "drone_logs/benchmark");
        const std::filesystem::path path = std::filesystem::path(output_dir) /
                                           "latency_mission_planner.json";
        const auto status = benchmark_profiler->dump_to_file(path);
        if (status == drone::util::LatencyProfiler::DumpStatus::Ok) {
            DRONE_LOG_INFO("[Benchmark] Wrote profiler snapshot → {}", path.string());
        } else {
            DRONE_LOG_ERROR("[Benchmark] Profiler dump FAILED for {}: {}", path.string(),
                            drone::util::LatencyProfiler::describe(status));
        }
    }

    drone::systemd::notify_stopping();
    DRONE_LOG_INFO("=== Mission Planner stopped ===");
    return 0;
}
