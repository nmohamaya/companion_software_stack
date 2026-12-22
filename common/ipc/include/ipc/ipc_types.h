// common/ipc/include/ipc/ipc_types.h
// Shared data structures for inter-process communication.
// All types MUST be trivially copyable (no std::string, std::vector, etc.)
#pragma once
#include <array>
#include <atomic>
#include <cmath>
#include <cstddef>  // offsetof (wire-format ABI static_asserts)
#include <cstdint>
#include <cstdio>
#include <string>
#include <type_traits>

namespace drone::ipc {

// ═══════════════════════════════════════════════════════════
// Video Frame (Process 1 → Process 2, Process 3)
// ═══════════════════════════════════════════════════════════
struct VideoFrame {
    uint64_t timestamp_ns;
    uint64_t sequence_number;
    uint32_t width;
    uint32_t height;
    uint32_t channels;
    uint32_t stride;
    uint8_t  pixel_data[1920 * 1080 * 3];  // RGB24 max

    /// Validate frame dimensions fit within the fixed pixel_data buffer.
    [[nodiscard]] bool validate() const {
        if (width == 0 || height == 0 || channels == 0) return false;
        return static_cast<uint64_t>(width) * height * channels <= sizeof(pixel_data);
    }
};

struct StereoFrame {
    uint64_t timestamp_ns;
    uint64_t sequence_number;
    uint32_t width;
    uint32_t height;
    uint8_t  left_data[640 * 480];   // GRAY8
    uint8_t  right_data[640 * 480];  // GRAY8

    [[nodiscard]] bool validate() const {
        if (width == 0 || height == 0) return false;
        uint64_t size = static_cast<uint64_t>(width) * height;
        return size <= sizeof(left_data) && size <= sizeof(right_data);
    }
};

// ═══════════════════════════════════════════════════════════
// Detected Objects (Process 2 → Process 4)
// ═══════════════════════════════════════════════════════════
static constexpr int MAX_DETECTED_OBJECTS = 64;

enum class ObjectClass : uint8_t {
    UNKNOWN            = 0,
    PERSON             = 1,
    VEHICLE_CAR        = 2,
    VEHICLE_TRUCK      = 3,
    DRONE              = 4,
    ANIMAL             = 5,
    BUILDING           = 6,
    TREE               = 7,
    GEOMETRIC_OBSTACLE = 8,
};

enum class ObstacleVelocityQuality : uint16_t {
    UNSPECIFIED = 0,
    RELIABLE    = 1,
    UNCERTAIN   = 2,
};

struct DetectedObject {
    uint32_t    track_id;
    ObjectClass class_id;
    float       confidence;
    float       position_x, position_y, position_z;  // vehicle frame (m)
    float       velocity_x, velocity_y, velocity_z;  // m/s
    float       heading;                             // radians
    float       bbox_x, bbox_y, bbox_w, bbox_h;      // image-space
    bool        has_camera;
    bool        has_radar;
    // Uses the former padding before the radius. Unspecified retains legacy prediction.
    ObstacleVelocityQuality velocity_quality = ObstacleVelocityQuality::UNSPECIFIED;
    float                   estimated_radius_m;  // back-projected obstacle radius (0 = unknown)
    float                   estimated_height_m;  // back-projected obstacle height (0 = unknown)
    uint32_t                radar_update_count;  // number of radar updates received
    float                   depth_confidence;    // depth estimation quality [0.0=guess, 1.0=radar]

    [[nodiscard]] bool validate() const {
        return std::isfinite(confidence) && confidence >= 0.0f && confidence <= 1.0f &&
               std::isfinite(position_x) && std::isfinite(position_y) &&
               std::isfinite(position_z) && std::isfinite(velocity_x) &&
               std::isfinite(velocity_y) && std::isfinite(velocity_z) &&
               std::isfinite(estimated_radius_m) && estimated_radius_m >= 0.0f &&
               std::isfinite(estimated_height_m) && estimated_height_m >= 0.0f &&
               std::isfinite(depth_confidence) && depth_confidence >= 0.0f &&
               depth_confidence <= 1.0f;
    }
};

static_assert(sizeof(DetectedObject) == 76 && offsetof(DetectedObject, estimated_radius_m) == 60,
              "DetectedObject IPC layout must stay compatible");

struct DetectedObjectList {
    uint64_t       timestamp_ns;
    uint32_t       frame_sequence;
    uint32_t       num_objects;
    DetectedObject objects[MAX_DETECTED_OBJECTS];

    [[nodiscard]] bool validate() const {
        if (num_objects > MAX_DETECTED_OBJECTS) return false;
        for (uint32_t i = 0; i < num_objects; ++i) {
            if (!objects[i].validate()) return false;
        }
        return true;
    }
};

// ═══════════════════════════════════════════════════════════
// Semantic Voxels (Process 2 → Process 4) — PATH A pipeline
// Mask-aware back-projection output from the SAM + detector
// fusion pipeline. Each voxel is already world-frame and
// confidence-scored — no further promotion-hit filter needed.
// See Epic #520 / Issue #608.
//
// In-process vs. on-wire: `hal::VoxelUpdate` (Eigen-based) is the
// in-process type used by `ISemanticProjector` / `MaskDepthProjector`;
// `SemanticVoxel` is its POD wire-format twin, used only for Zenoh
// IPC. Producers convert `hal::VoxelUpdate → SemanticVoxel` at the
// publish boundary; subscribers convert the other way when feeding
// into the planner's in-process types.
// ═══════════════════════════════════════════════════════════

// Per-batch voxel cap. One batch == one video frame.
// If `MaskDepthProjector` produces more than this, the PR-2 publisher
// must either truncate by descending confidence or emit multiple batches
// per frame. 1024 × 40 B + 24 B header ≈ 40 KB → one Zenoh SHM packet.
// (Voxel size grew from 32 → 40 B in PR #639 / Issue #638 Phase 1 when
// `instance_id` + 4 B trailing pad were added; SHM pool sizing must
// match this updated number.)
// Sized for typical scenarios (5–15 SAM masks × sparse 4×4 depth
// sampling); revisit after the first live PR-2 measurement.
static constexpr uint32_t MAX_VOXELS_PER_BATCH = 1024;

struct SemanticVoxel {
    float       position_x{0.0f};  // world frame (m)
    float       position_y{0.0f};
    float       position_z{0.0f};
    float       occupancy{0.0f};                       // [0, 1]
    float       confidence{0.0f};                      // [0, 1]
    ObjectClass semantic_label{ObjectClass::UNKNOWN};  // class label from MaskClassAssigner
    uint8_t     _pad_label[3]{0, 0, 0};                // keep 8-byte alignment before timestamp_ns
    uint64_t    timestamp_ns{0};                       // source-frame capture time
    // Issue #638 Phase 1 — per-frame cluster ID assigned by P2's
    // voxel_clusterer before publishing.  0 = unclustered noise (a voxel
    // that didn't reach min_pts in its connected component); ≥1 = member
    // of a distinct 3D cluster.  Cluster IDs are *frame-local* — Phase 2
    // (cross-frame instance tracker) will replace these with stable
    // tracked-instance IDs.  Until Phase 3 wires the consumer side,
    // OccupancyGrid3D ignores this field and behaviour is unchanged.
    uint32_t instance_id{0};
    uint32_t _pad_instance{0};  // keep 8-byte struct alignment

    [[nodiscard]] bool validate() const {
        // Enum-range check — senders write a raw byte over Zenoh, so guard
        // against values outside the defined ObjectClass enumerators.
        if (static_cast<uint8_t>(semantic_label) >
            static_cast<uint8_t>(ObjectClass::GEOMETRIC_OBSTACLE)) {
            return false;
        }
        return std::isfinite(position_x) && std::isfinite(position_y) &&
               std::isfinite(position_z) && std::isfinite(occupancy) && occupancy >= 0.0f &&
               occupancy <= 1.0f && std::isfinite(confidence) && confidence >= 0.0f &&
               confidence <= 1.0f;
    }
};

// 64-byte alignment matches `Pose` / `FaultOverrides` precedent — puts the
// header fields (`timestamp_ns`, `frame_sequence`, `num_voxels`) on their
// own cache line so a subscriber reading the header doesn't pull in part
// of the voxel array's first cache line.
struct alignas(64) SemanticVoxelBatch {
    uint64_t      timestamp_ns{0};    // batch emission time
    uint64_t      frame_sequence{0};  // source video-frame sequence number
    uint32_t      num_voxels{0};      // count of valid entries in voxels[]
    uint32_t      _pad_hdr{0};        // tail-pad the 24-byte header to an 8-byte boundary
    SemanticVoxel voxels[MAX_VOXELS_PER_BATCH]{};

    [[nodiscard]] bool validate() const {
        if (num_voxels > MAX_VOXELS_PER_BATCH) return false;
        for (uint32_t i = 0; i < num_voxels; ++i) {
            if (!voxels[i].validate()) return false;
        }
        return true;
    }
};

static_assert(std::is_trivially_copyable_v<SemanticVoxel>,
              "SemanticVoxel must be trivially copyable for Zenoh wire serialisation");
static_assert(std::is_trivially_copyable_v<SemanticVoxelBatch>,
              "SemanticVoxelBatch must be trivially copyable for Zenoh wire serialisation");
static_assert(std::is_standard_layout_v<SemanticVoxel>, "SemanticVoxel must be standard layout");
static_assert(std::is_standard_layout_v<SemanticVoxelBatch>,
              "SemanticVoxelBatch must be standard layout");

// Wire-format ABI guards — catch silent field reorder / resize on future edits.
// Issue #638 Phase 1 grew the struct from 32 → 40 B by adding instance_id +
// 4-byte trailing pad.  Wire format is in lock-step between P2 and P4 (both
// rebuild from this header), so the size bump is safe within one deployment.
static_assert(sizeof(SemanticVoxel) == 40,
              "SemanticVoxel wire size must be 40 B; update wire consumers if this changes");
static_assert(offsetof(SemanticVoxel, position_x) == 0, "position_x must start at offset 0");
static_assert(offsetof(SemanticVoxel, occupancy) == 12, "occupancy must follow position_{x,y,z}");
static_assert(offsetof(SemanticVoxel, semantic_label) == 20,
              "semantic_label must follow occupancy+confidence");
static_assert(offsetof(SemanticVoxel, timestamp_ns) == 24,
              "timestamp_ns must be 8-byte aligned at offset 24");
static_assert(offsetof(SemanticVoxel, instance_id) == 32,
              "instance_id must be 4-byte aligned at offset 32 (Issue #638 Phase 1)");
static_assert(offsetof(SemanticVoxelBatch, num_voxels) == 16,
              "num_voxels must follow timestamp_ns + frame_sequence");
static_assert(offsetof(SemanticVoxelBatch, voxels) == 24,
              "voxels[] must follow the 24-byte header with no interior padding");
// Total sizeof depends on alignas(64): unpadded 24 + 1024*40 = 40984 rounds
// up to 41024 (~40 KB).  The static_assert below derives the value from
// sizeof(SemanticVoxel) so the formula is self-updating, but operators
// reading this comment for SHM pool sizing should plan for ~40 KB per
// batch (was ~32 KB pre-#639).
static_assert(sizeof(SemanticVoxelBatch) ==
                  ((24 + MAX_VOXELS_PER_BATCH * sizeof(SemanticVoxel) + 63u) & ~63u),
              "SemanticVoxelBatch size must equal alignas(64)-rounded(header + voxel array)");

// ═══════════════════════════════════════════════════════════
// SLAM Pose (Process 3 → Process 4, Process 5, Process 6)
// ═══════════════════════════════════════════════════════════
struct alignas(64) Pose {
    uint64_t timestamp_ns;
    double   translation[3];  // x, y, z in world frame
    double   quaternion[4];   // w, x, y, z
    double   velocity[3];     // vx, vy, vz
    double   covariance[36];  // 6x6 pose covariance
    uint32_t quality;         // 0=lost, 1=degraded, 2=good, 3=excellent (ground truth)

    [[nodiscard]] bool validate() const {
        for (int i = 0; i < 3; ++i) {
            if (!std::isfinite(translation[i]) || !std::isfinite(velocity[i])) return false;
        }
        for (int i = 0; i < 4; ++i) {
            if (!std::isfinite(quaternion[i])) return false;
        }
        return quality <= 3;  // 0=lost, 1=degraded, 2=good, 3=excellent (ground truth)
    }
};

// ═══════════════════════════════════════════════════════════
// Mission Status (Process 4 → Process 5, Process 7)
// ═══════════════════════════════════════════════════════════
enum class MissionState : uint8_t {
    IDLE               = 0,
    PREFLIGHT          = 1,
    TAKEOFF            = 2,
    NAVIGATE           = 3,
    LOITER             = 4,
    RTL                = 5,
    LAND               = 6,
    EMERGENCY          = 7,
    SURVEY             = 8,  // Post-takeoff obstacle survey before navigation
    COLLISION_RECOVERY = 9,  // Post-collision recovery: hover → climb → replan
    NAVIGATE_UNSTUCK   = 10  // Drone stationary with avoider active — back off, then resume
};

// ═══════════════════════════════════════════════════════════
// Fault Classification — consumed by MissionStatus and FaultManager
// ═══════════════════════════════════════════════════════════

/// Graduated response severity (stored in MissionStatus::fault_action).
enum class FaultAction : uint8_t {
    NONE           = 0,  // nominal — no action
    WARN           = 1,  // alert GCS, continue mission
    LOITER         = 2,  // hold position, wait for recovery
    RTL            = 3,  // return to launch
    EMERGENCY_LAND = 4   // land immediately at current position
};

inline const char* fault_action_name(FaultAction a) {
    switch (a) {
        case FaultAction::NONE: return "NONE";
        case FaultAction::WARN: return "WARN";
        case FaultAction::LOITER: return "LOITER";
        case FaultAction::RTL: return "RTL";
        case FaultAction::EMERGENCY_LAND: return "EMERGENCY_LAND";
        default: return "UNKNOWN";
    }
}

/// Bitmask of active fault conditions (stored in MissionStatus::active_faults).
enum class FaultType : uint32_t {
    FAULT_NONE             = 0,
    FAULT_CRITICAL_PROCESS = 1 << 0,   // comms or SLAM died
    FAULT_POSE_STALE       = 1 << 1,   // no pose update within timeout
    FAULT_BATTERY_LOW      = 1 << 2,   // battery below warning threshold
    FAULT_BATTERY_CRITICAL = 1 << 3,   // battery below critical threshold
    FAULT_THERMAL_WARNING  = 1 << 4,   // thermal zone 2 (hot)
    FAULT_THERMAL_CRITICAL = 1 << 5,   // thermal zone 3 (critical)
    FAULT_PERCEPTION_DEAD  = 1 << 6,   // perception process died
    FAULT_FC_LINK_LOST     = 1 << 7,   // FC not connected for >timeout
    FAULT_GEOFENCE_BREACH  = 1 << 8,   // outside geofence boundary
    FAULT_BATTERY_RTL      = 1 << 9,   // battery below RTL threshold
    FAULT_VIO_DEGRADED     = 1 << 10,  // VIO quality degraded → LOITER
    FAULT_VIO_LOST         = 1 << 11,  // VIO tracking lost → RTL
    FAULT_STUCK            = 1 << 12,  // stuck-detector escalated to LOITER (Issue #503)
    /// Issue #718 — PREFLIGHT held past preflight_timeout_s without
    /// release.  Fires for both Layer 1 (`armable` never stably true)
    /// and Layer 4 (post-ARM attitude/velocity never settle).  The
    /// planner's tick_preflight already triggered DISARM + transitioned
    /// FSM → IDLE; this fault bit is propagated to GCS for operator
    /// visibility.
    FAULT_FC_PREFLIGHT_TIMEOUT = 1 << 13,
    /// Issues #718 / #765 — ThreadWatchdog detected a critical-path
    /// thread (planning_loop) stuck for longer than its configured
    /// `heartbeat_timeout_s` (default 5 s for critical threads).
    /// FaultManager escalates to LOITER (vehicle is in the air — never
    /// disarm).  Distinct from FAULT_STUCK which is the navigation
    /// stuck-detector (#503) firing on lack of progress, not on a
    /// blocked planner thread.
    FAULT_PLANNER_STALL       = 1 << 14,
    FAULT_SYSTEM_MONITOR_LOST = 1 << 15,
    FAULT_TAKEOFF_UNCONFIRMED = 1 << 16,
};

/// Bitwise operators for FaultType bitmask usage with uint32_t.
constexpr uint32_t operator|(FaultType a, FaultType b) {
    return static_cast<uint32_t>(a) | static_cast<uint32_t>(b);
}
constexpr uint32_t operator&(uint32_t a, FaultType b) {
    return a & static_cast<uint32_t>(b);
}
constexpr uint32_t& operator|=(uint32_t& a, FaultType b) {
    return a |= static_cast<uint32_t>(b);
}
constexpr bool operator==(uint32_t a, FaultType b) {
    return a == static_cast<uint32_t>(b);
}
constexpr bool operator!=(uint32_t a, FaultType b) {
    return !(a == b);
}
constexpr uint32_t to_uint(FaultType f) {
    return static_cast<uint32_t>(f);
}

/// Convert active fault bitmask to a human-readable pipe-separated string.
inline std::string fault_flags_string(uint32_t flags) {
    if (flags == 0) return "FAULT_NONE";
    std::string result;
    struct Flag {
        uint32_t    bit;
        const char* name;
    };
    static constexpr Flag kFlags[] = {
        {static_cast<uint32_t>(FaultType::FAULT_CRITICAL_PROCESS), "FAULT_CRITICAL_PROCESS"},
        {static_cast<uint32_t>(FaultType::FAULT_POSE_STALE), "FAULT_POSE_STALE"},
        {static_cast<uint32_t>(FaultType::FAULT_BATTERY_LOW), "FAULT_BATTERY_LOW"},
        {static_cast<uint32_t>(FaultType::FAULT_BATTERY_CRITICAL), "FAULT_BATTERY_CRITICAL"},
        {static_cast<uint32_t>(FaultType::FAULT_THERMAL_WARNING), "FAULT_THERMAL_WARNING"},
        {static_cast<uint32_t>(FaultType::FAULT_THERMAL_CRITICAL), "FAULT_THERMAL_CRITICAL"},
        {static_cast<uint32_t>(FaultType::FAULT_PERCEPTION_DEAD), "FAULT_PERCEPTION_DEAD"},
        {static_cast<uint32_t>(FaultType::FAULT_FC_LINK_LOST), "FAULT_FC_LINK_LOST"},
        {static_cast<uint32_t>(FaultType::FAULT_GEOFENCE_BREACH), "FAULT_GEOFENCE_BREACH"},
        {static_cast<uint32_t>(FaultType::FAULT_BATTERY_RTL), "FAULT_BATTERY_RTL"},
        {static_cast<uint32_t>(FaultType::FAULT_VIO_DEGRADED), "FAULT_VIO_DEGRADED"},
        {static_cast<uint32_t>(FaultType::FAULT_VIO_LOST), "FAULT_VIO_LOST"},
        {static_cast<uint32_t>(FaultType::FAULT_STUCK), "FAULT_STUCK"},
        // PR #775 review fix (security + data-plumbing P2): the two new
        // fault bits introduced by Issue #718 must be in kFlags[] or they
        // fall through to "FAULT_UNKNOWN(0x2000/0x4000)" in operator logs
        // and GCS dashboards — defeating the named-bit visibility purpose.
        {static_cast<uint32_t>(FaultType::FAULT_FC_PREFLIGHT_TIMEOUT),
         "FAULT_FC_PREFLIGHT_TIMEOUT"},
        {static_cast<uint32_t>(FaultType::FAULT_PLANNER_STALL), "FAULT_PLANNER_STALL"},
        {static_cast<uint32_t>(FaultType::FAULT_SYSTEM_MONITOR_LOST), "FAULT_SYSTEM_MONITOR_LOST"},
        {static_cast<uint32_t>(FaultType::FAULT_TAKEOFF_UNCONFIRMED), "FAULT_TAKEOFF_UNCONFIRMED"},
    };
    uint32_t known = 0;
    for (const auto& f : kFlags) {
        if (flags & f.bit) {
            if (!result.empty()) result += '|';
            result += f.name;
            known |= f.bit;
        }
    }
    uint32_t unknown = flags & ~known;
    if (unknown) {
        if (!result.empty()) result += '|';
        char buf[32];
        std::snprintf(buf, sizeof(buf), "FAULT_UNKNOWN(0x%X)", unknown);
        result += buf;
    }
    return result;
}

struct MissionStatus {
    uint64_t     timestamp_ns;
    uint64_t     correlation_id;  // cross-process trace ID (0 = none)
    MissionState state;
    uint32_t     current_waypoint;
    uint32_t     total_waypoints;
    float        progress_percent;
    float        target_x, target_y, target_z;
    float        battery_percent;
    bool         mission_active;
    uint32_t     active_faults;  // bitmask of FaultType (0 = nominal)
    uint8_t      fault_action;   // current FaultAction severity (0 = NONE)

    [[nodiscard]] bool validate() const {
        return std::isfinite(progress_percent) && std::isfinite(target_x) &&
               std::isfinite(target_y) && std::isfinite(target_z) && std::isfinite(battery_percent);
    }
};

// ═══════════════════════════════════════════════════════════
// Trajectory Command (Process 4 → Process 5)
// ═══════════════════════════════════════════════════════════
struct TrajectoryCmd {
    uint64_t timestamp_ns;
    uint64_t correlation_id;                // cross-process trace ID (0 = none)
    float    target_x, target_y, target_z;  // world frame (m)
    float    target_yaw;                    // radians
    float    velocity_x, velocity_y, velocity_z;
    float    yaw_rate;
    uint8_t  coordinate_frame;  // MAVLink frame enum
    bool     valid;

    [[nodiscard]] bool validate() const {
        if (!valid) return true;  // stop commands (valid=false) are always OK
        return std::isfinite(target_x) && std::isfinite(target_y) && std::isfinite(target_z) &&
               std::isfinite(target_yaw) && std::isfinite(velocity_x) &&
               std::isfinite(velocity_y) && std::isfinite(velocity_z) && std::isfinite(yaw_rate);
    }
};

// ═══════════════════════════════════════════════════════════
// Payload Commands (Process 4 → Process 6)
// ═══════════════════════════════════════════════════════════
enum class PayloadAction : uint8_t {
    NONE               = 0,
    GIMBAL_POINT       = 1,
    CAMERA_CAPTURE     = 2,
    CAMERA_START_VIDEO = 3,
    CAMERA_STOP_VIDEO  = 4
};

struct PayloadCommand {
    uint64_t      timestamp_ns;
    uint64_t      correlation_id;  // cross-process trace ID (0 = none)
    PayloadAction action;
    float         gimbal_pitch, gimbal_yaw;  // degrees
    uint64_t      sequence_id;
    bool          valid;

    [[nodiscard]] bool validate() const {
        return std::isfinite(gimbal_pitch) && std::isfinite(gimbal_yaw);
    }
};

// ═══════════════════════════════════════════════════════════
// FC Command (Process 4 → Process 5)
// ═══════════════════════════════════════════════════════════
enum class FCCommandType : uint8_t {
    NONE     = 0,
    ARM      = 1,
    DISARM   = 2,
    TAKEOFF  = 3,
    SET_MODE = 4,
    RTL      = 5,
    LAND     = 6,
    HOLD     = 7,
};

struct FCCommand {
    uint64_t      timestamp_ns;
    uint64_t      correlation_id;  // cross-process trace ID (0 = none)
    FCCommandType command;
    float         param1;       // TAKEOFF: altitude_m; SET_MODE: mode_id
    uint64_t      sequence_id;  // per-publisher tie breaker for equal timestamps
    bool          valid;

    [[nodiscard]] bool validate() const {
        return static_cast<uint8_t>(command) <= static_cast<uint8_t>(FCCommandType::HOLD) &&
               std::isfinite(param1);
    }
};

enum class TakeoffOutcome : uint8_t { UNKNOWN, ACCEPTED, SEND_FAILED, MOTION_BLOCKED };

/// Outcome from P5 for one TAKEOFF command. Acceptance is not evidence of liftoff.
struct TakeoffResult {
    uint64_t       command_timestamp_ns{0};
    uint64_t       command_sequence_id{0};
    TakeoffOutcome outcome{TakeoffOutcome::UNKNOWN};
    uint8_t        reserved[7]{};

    [[nodiscard]] bool validate() const {
        return command_timestamp_ns != 0 && command_sequence_id != 0 &&
               outcome >= TakeoffOutcome::ACCEPTED && outcome <= TakeoffOutcome::MOTION_BLOCKED;
    }
};
static_assert(sizeof(TakeoffResult) == 24 && std::is_trivially_copyable_v<TakeoffResult> &&
              std::is_standard_layout_v<TakeoffResult>);

// ═══════════════════════════════════════════════════════════
// FC State (Process 5 → Process 4)
// ═══════════════════════════════════════════════════════════
inline constexpr uint8_t kFCModeRtl         = 3;
inline constexpr size_t  kLegacyFCStateSize = 64;

struct FCState {
    uint64_t timestamp_ns{0};
    float    gps_lat{0.0f}, gps_lon{0.0f}, gps_alt{0.0f};
    float    rel_alt{0.0f};
    float    roll{0.0f}, pitch{0.0f}, yaw{0.0f};
    float    vx{0.0f}, vy{0.0f}, vz{0.0f};
    float    battery_voltage{0.0f};
    float    battery_remaining{0.0f};
    uint8_t  flight_mode{0};
    // Issue #716 review — default-initialise the boolean fields so flight-
    // recorder replay logs from before this field existed deserialise to a
    // safe default (`armable=false`, `armed=false`, `connected=false`)
    // rather than uninitialised memory.  The PREFLIGHT gate at
    // `tick_preflight` (mission_state_tick.h) treats `armable=false` as
    // "wait" (correct conservative behaviour); old logs will sit in
    // PREFLIGHT until a fresh FCState is published, which is preferable to
    // a garbage bool that could spuriously trip the gate.
    bool armed{false};
    bool connected{false};
    // Issue #716 — true once FC preflight checks pass (PX4 EKF2 converged,
    // sensors ready, GPS lock acquired).  P4 mission_planner gates the ARM
    // command on this flag.  Per-backend semantics:
    //   - MavlinkFCLink: MAVSDK `Telemetry::subscribe_health_all_ok`
    //   - CosysFCLink: true once the AirSim RPC poll loop is alive
    //     (SimpleFlight has no real preflight check)
    //   - SimulatedFCLink: mirrors `connected_` (no real preflight check)
    bool    armable{false};
    uint8_t gps_fix_type{0};
    uint8_t satellites_visible{0};
    uint8_t reserved[2]{};
    // Independent of timestamp_ns, which can advance on velocity updates.
    uint64_t altitude_timestamp_ns{0};

    [[nodiscard]] bool validate() const {
        return std::isfinite(battery_voltage) && battery_voltage >= 0.0f &&
               battery_voltage <= 60.0f && std::isfinite(battery_remaining) &&
               battery_remaining >= 0.0f && battery_remaining <= 100.0f && std::isfinite(roll) &&
               std::isfinite(pitch) && std::isfinite(yaw) && std::isfinite(vx) &&
               std::isfinite(vy) && std::isfinite(vz);
    }
};
// Issue #716 review — wire-format ABI guards, collocated with the struct
// definition (matches the pattern used by SemanticVoxel / SemanticVoxelBatch /
// IpcWaypoint / FaultOverrides etc).  A future field addition that changes
// `sizeof(FCState)` MUST bump kWireVersion (ipc/wire_format.h) and update
// contracts/topics.json — tests/test_contracts_manifest.cpp turns any drift
// into a CI failure (Issue #806 / ADR-017).
static_assert(offsetof(FCState, altitude_timestamp_ns) == kLegacyFCStateSize);
static_assert(std::is_trivially_copyable_v<FCState>,
              "FCState must be trivially copyable for Zenoh raw wire format");
static_assert(std::is_standard_layout_v<FCState>,
              "FCState must be standard-layout for cross-compiler offset stability");

/// Published independently of FC link calls. Zero hold_since_ns means inactive.
struct TrajectoryHoldStatus {
    uint64_t timestamp_ns{0};
    uint64_t hold_since_ns{0};

    [[nodiscard]] bool active_at(uint64_t now_ns) const {
        return hold_since_ns != 0 && hold_since_ns <= timestamp_ns && timestamp_ns <= now_ns &&
               now_ns - timestamp_ns <= 2'000'000'000;
    }
};
static_assert(sizeof(TrajectoryHoldStatus) == 16 &&
              std::is_trivially_copyable_v<TrajectoryHoldStatus>);

// ═══════════════════════════════════════════════════════════
// GCS Commands (Process 5 → Process 4)
// ═══════════════════════════════════════════════════════════
enum class GCSCommandType : uint8_t {
    NONE           = 0,
    ARM            = 1,
    DISARM         = 2,
    TAKEOFF        = 3,
    LAND           = 4,
    RTL            = 5,
    MISSION_START  = 6,
    MISSION_PAUSE  = 7,
    MISSION_ABORT  = 8,
    MISSION_UPLOAD = 9  // Upload new waypoints mid-flight
};

struct GCSCommand {
    uint64_t       timestamp_ns;
    uint64_t       correlation_id;  // cross-process trace ID (0 = none)
    GCSCommandType command;
    float          param1, param2, param3;
    uint64_t       sequence_id;
    bool           valid;

    [[nodiscard]] bool validate() const {
        return static_cast<uint8_t>(command) <=
               static_cast<uint8_t>(GCSCommandType::MISSION_UPLOAD);
    }
};

// ═══════════════════════════════════════════════════════════
// Mission Upload (Process 5 → Process 4)  — mid-flight
// waypoint upload.  The GCS sends MISSION_UPLOAD, then the
// planner reads waypoints from this segment.
// ═══════════════════════════════════════════════════════════
static constexpr uint8_t kMaxUploadWaypoints = 32;

struct IpcWaypoint {
    float x{}, y{}, z{};           // world-frame position
    float yaw{};                   // heading (rad)
    float radius{2.0f};            // acceptance radius (m)
    float speed{2.0f};             // cruise speed (m/s)
    bool  trigger_payload{false};  // capture at this waypoint

    [[nodiscard]] bool validate() const {
        return std::isfinite(x) && std::isfinite(y) && std::isfinite(z) && std::isfinite(yaw) &&
               std::isfinite(radius) && radius > 0.0f && std::isfinite(speed) && speed > 0.0f;
    }
};
static_assert(std::is_trivially_copyable_v<IpcWaypoint>,
              "IpcWaypoint must be trivially copyable for IPC");

struct MissionUpload {
    uint64_t    timestamp_ns{};
    uint64_t    correlation_id{};
    uint8_t     num_waypoints{};
    IpcWaypoint waypoints[kMaxUploadWaypoints]{};
    bool        valid{false};

    [[nodiscard]] bool validate() const {
        if (num_waypoints > kMaxUploadWaypoints) return false;
        for (uint8_t i = 0; i < num_waypoints; ++i) {
            if (!waypoints[i].validate()) return false;
        }
        return true;
    }
};
static_assert(std::is_trivially_copyable_v<MissionUpload>,
              "MissionUpload must be trivially copyable for IPC");

// ═══════════════════════════════════════════════════════════
// Payload Status (Process 6 → Process 4, Process 7)
// ═══════════════════════════════════════════════════════════
struct PayloadStatus {
    uint64_t timestamp_ns;
    float    gimbal_pitch, gimbal_yaw;
    uint32_t images_captured;
    bool     recording_video;
    bool     gimbal_stabilized;
    uint8_t  num_plugins_active;

    [[nodiscard]] bool validate() const {
        return std::isfinite(gimbal_pitch) && std::isfinite(gimbal_yaw);
    }
};

// ═══════════════════════════════════════════════════════════
// Process Health Entry — per-process liveness state
// ═══════════════════════════════════════════════════════════
static constexpr uint8_t                    kMaxTrackedProcesses = 8;  // 7 processes + 1 FC link
inline constexpr std::array<const char*, 2> kFlightCriticalProcesses = {"comms", "slam_vio_nav"};

struct ProcessHealthEntry {
    char     name[32]     = {};     // Process name (e.g. "video_capture")
    bool     alive        = false;  // Last known liveness state
    uint64_t last_seen_ns = 0;      // Timestamp of last liveliness event
};

enum class ThreadHealthState : uint8_t { HEALTHY, DEGRADED, CRITICAL, STALE, STARTING, UNKNOWN };

struct ProcessThreadFault {
    char              thread[32] = {};
    ThreadHealthState state      = ThreadHealthState::HEALTHY;
};

// ═══════════════════════════════════════════════════════════
// System Health (Process 7 → all)
// ═══════════════════════════════════════════════════════════
struct SystemHealth {
    uint64_t timestamp_ns;
    float    cpu_usage_percent;
    float    memory_usage_percent;
    float    disk_usage_percent;
    float    max_temp_c;
    float    gpu_temp_c;
    float    cpu_temp_c;
    uint32_t total_healthy;
    uint32_t total_degraded;
    uint32_t total_dead;
    float    power_watts;
    uint8_t  thermal_zone;  // 0=normal, 1=warm, 2=hot, 3=critical

    // ── Stack-level status (Phase 4) ────────────────────────
    uint8_t  stack_status   = 0;  // StackStatus enum (0=NOMINAL, 1=DEGRADED, 2=CRITICAL)
    uint32_t total_restarts = 0;  // Cumulative restart count across all processes

    // ── Process health (populated by LivelinessMonitor) ─────
    ProcessHealthEntry processes[kMaxTrackedProcesses] = {};
    uint8_t            num_processes                   = 0;      // Number of tracked processes
    bool               critical_failure                = false;  // Critical process unavailable

    // Same index as processes[]. Keep the v4 payload prefix intact.
    alignas(8) std::array<ProcessThreadFault, kMaxTrackedProcesses> thread_faults{};

    [[nodiscard]] bool validate() const {
        return std::isfinite(cpu_usage_percent) && std::isfinite(memory_usage_percent) &&
               std::isfinite(max_temp_c) && std::isfinite(power_watts) && thermal_zone <= 3 &&
               num_processes <= kMaxTrackedProcesses;
    }
};

inline constexpr size_t kLegacySystemHealthSize = 448;
static_assert(offsetof(SystemHealth, thread_faults) == kLegacySystemHealthSize);
static_assert(sizeof(SystemHealth) == 712);

// ═══════════════════════════════════════════════════════════
// Thread Health Entry — per-thread liveness state
// ═══════════════════════════════════════════════════════════
static constexpr uint8_t kMaxTrackedThreads = 16;

struct ThreadHealthEntry {
    char     name[32] = {};     // Thread name (e.g. "mission_cam")
    bool     healthy  = true;   // false when watchdog detects stuck
    bool     critical = false;  // true for mission-critical threads
    uint64_t last_ns  = 0;      // Last heartbeat timestamp (ns)
};

// ═══════════════════════════════════════════════════════════
// Thread Health (each process → Process 7)
// ═══════════════════════════════════════════════════════════
struct ThreadHealth {
    char              process_name[32]            = {};
    ThreadHealthEntry threads[kMaxTrackedThreads] = {};
    uint8_t           num_threads                 = 0;
    uint64_t          timestamp_ns                = 0;
};

static_assert(std::is_trivially_copyable_v<ThreadHealth>,
              "ThreadHealth must be trivially copyable for IPC");

// ═══════════════════════════════════════════════════════════
// Fault Injection Overrides — written by the fault_injector tool
// and read by the processes that own the overridden resources.
// Each field uses a sentinel value (<0) to indicate "no override".
// ═══════════════════════════════════════════════════════════
struct alignas(64) FaultOverrides {
    // FC state overrides (consumed by Process 5 comms)
    float   battery_percent = -1.0f;  // <0 = no override
    float   battery_voltage = -1.0f;  // <0 = no override
    int32_t fc_connected    = -1;     // <0 = no override, 0 = disconnected, 1 = connected
    // System health overrides (consumed by Process 7 system monitor)
    int32_t thermal_zone      = -1;     // <0 = no override, 0-3 = zone
    float   cpu_temp_override = -1.0f;  // <0 = no override
    // VIO quality override (consumed by Process 3 SLAM/VIO)
    int32_t vio_quality = -1;  // <0 = no override, 0-3 = quality level
    // Sequence counter – incremented by the injector so consumers can
    // detect new writes vs stale values.
    uint64_t sequence = 0;
};

static_assert(std::is_trivially_copyable_v<FaultOverrides>,
              "FaultOverrides must be trivially copyable for IPC");

// ═══════════════════════════════════════════════════════════
// Radar Detections (Process 2 → Process 4)
// ═══════════════════════════════════════════════════════════

/// Single radar return — range, bearing, Doppler velocity.
///
/// FRAME CONTRACT (Issue #816 PR2): azimuth_rad/elevation_rad are BODY-frame
/// FLU (+az = left, +el = up).  Mount compensation is the PRODUCER's
/// responsibility: GazeboRadarBackend rotates every ray through
/// perception.radar.mount_* before publishing; SimulatedRadar synthesises
/// detections directly in the body frame (no physical mount — identity);
/// the Cosys backends' conventions are NOT yet audited against this contract
/// — tracked in #817 (typed frames), which will make conformance
/// compiler-enforced.  Consumers apply only the vehicle's body→world
/// attitude.  Executable spec: tests/test_frame_contracts.cpp; helpers:
/// util/sensor_geometry.h.
struct RadarDetection {
    uint64_t timestamp_ns{0};
    float    range_m{0.0f};
    float    azimuth_rad{0.0f};
    float    elevation_rad{0.0f};
    float    radial_velocity_mps{0.0f};
    float    rcs_dbsm{0.0f};
    float    snr_db{0.0f};
    float    confidence{0.0f};
    uint32_t track_id{0};

    [[nodiscard]] bool validate() const {
        return std::isfinite(range_m) && std::isfinite(azimuth_rad) &&
               std::isfinite(elevation_rad) && std::isfinite(radial_velocity_mps) &&
               std::isfinite(rcs_dbsm) && std::isfinite(snr_db) && std::isfinite(confidence) &&
               range_m >= 0.0f && confidence >= 0.0f && confidence <= 1.0f;
    }
};

// Issue #698 Fix #1 — bumped 128 → 1024 because Cosys-AirSim's lidar-emulated
// radar produces ~1400 in-FOV points per scan that cluster into ~150-300
// distinct (range, az, el) bins.  At cap=128 the HAL silently truncated the
// excess clusters, dropping legitimate small-obstacle returns and producing
// the "radar invisible to scenario 33 cubes" failure mode (run
// 2026-05-03_124450_FAIL: 9% near-hits to spawned obstacles).  At cap=1024
// the truncation only triggers in genuinely-pathological scenes.  Wire-format
// cost: each RadarDetection is 56 bytes → list size grows from 7.2 KB to
// 57 KB; well within Zenoh SHM budget.  Kept as constexpr to make the
// compile-time array sizing visible.
static constexpr uint32_t MAX_RADAR_DETECTIONS = 1024;

struct RadarDetectionList {
    uint64_t       timestamp_ns{0};
    uint32_t       num_detections{0};
    RadarDetection detections[MAX_RADAR_DETECTIONS];

    [[nodiscard]] bool validate() const {
        if (num_detections > MAX_RADAR_DETECTIONS) return false;
        for (uint32_t i = 0; i < num_detections; ++i) {
            if (!detections[i].validate()) return false;
        }
        return true;
    }
};

static_assert(std::is_trivially_copyable_v<RadarDetection>,
              "RadarDetection must be trivially copyable for IPC");
static_assert(std::is_trivially_copyable_v<RadarDetectionList>,
              "RadarDetectionList must be trivially copyable for IPC");

// ═══════════════════════════════════════════════════════════
// IPC Topic Names — centralised to avoid typos
// ═══════════════════════════════════════════════════════════
namespace topics {
constexpr const char* VIDEO_MISSION_CAM = "/drone_mission_cam";
constexpr const char* VIDEO_STEREO_CAM  = "/drone_stereo_cam";
constexpr const char* DETECTED_OBJECTS  = "/detected_objects";
constexpr const char* SEMANTIC_VOXELS   = "/semantic_voxels";
constexpr const char* SLAM_POSE         = "/slam_pose";
constexpr const char* MISSION_STATUS    = "/mission_status";
constexpr const char* TRAJECTORY_CMD    = "/trajectory_cmd";
constexpr const char* PAYLOAD_COMMANDS  = "/payload_commands";
constexpr const char* FC_COMMANDS       = "/fc_commands";
constexpr const char* FC_STATE          = "/fc_state";
constexpr const char* GCS_COMMANDS      = "/gcs_commands";
constexpr const char* MISSION_UPLOAD    = "/mission_upload";
constexpr const char* PAYLOAD_STATUS    = "/payload_status";
constexpr const char* SYSTEM_HEALTH     = "/system_health";
constexpr const char* FAULT_OVERRIDES   = "/fault_overrides";
constexpr const char* RADAR_DETECTIONS  = "/radar_detections";

constexpr const char* TRAJECTORY_HOLD_STATUS = "/trajectory_hold_status";
constexpr const char* TAKEOFF_RESULT         = "/takeoff_result";

// ── Per-process thread health channels ──────────────────
constexpr const char* THREAD_HEALTH_VIDEO_CAPTURE   = "/drone_thread_health_video_capture";
constexpr const char* THREAD_HEALTH_PERCEPTION      = "/drone_thread_health_perception";
constexpr const char* THREAD_HEALTH_SLAM_VIO_NAV    = "/drone_thread_health_slam_vio_nav";
constexpr const char* THREAD_HEALTH_MISSION_PLANNER = "/drone_thread_health_mission_planner";
constexpr const char* THREAD_HEALTH_COMMS           = "/drone_thread_health_comms";
constexpr const char* THREAD_HEALTH_PAYLOAD_MANAGER = "/drone_thread_health_payload_manager";
constexpr const char* THREAD_HEALTH_SYSTEM_MONITOR  = "/drone_thread_health_system_monitor";
}  // namespace topics

}  // namespace drone::ipc
