// process4_mission_planner/include/planner/fault_manager.h
// Graceful degradation engine — evaluates system health and sensor state
// each loop tick and returns the highest-priority response action.
//
// Design:
//   - Stateful evaluator: evaluate() inspects current sensor/health snapshots
//     and updates internal escalation and timing state (e.g. high-water mark,
//     reason string, loiter timer) before returning a FaultState.
//   - Escalation-only: once an action is raised, it can only be superseded
//     by a higher-severity action (NONE < WARN < LOITER < RTL < EMERGENCY_LAND).
//   - Config-driven: all thresholds loaded from the "fault_manager" JSON section.
//
// Issue: #61
#pragma once

#include "ipc/ipc_types.h"
#include "util/config_keys.h"
#include "util/ilogger.h"

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <cstring>
#include <optional>
#include <string>

namespace drone::planner {

// Re-export fault types from ipc layer for planner convenience.
// Canonical definitions live in ipc/ipc_types.h so any process can
// decode MissionStatus::active_faults / fault_action.
using drone::ipc::FaultAction;
using drone::ipc::fault_action_name;
using drone::ipc::FaultType;
inline constexpr auto FAULT_NONE                 = FaultType::FAULT_NONE;
inline constexpr auto FAULT_CRITICAL_PROCESS     = FaultType::FAULT_CRITICAL_PROCESS;
inline constexpr auto FAULT_POSE_STALE           = FaultType::FAULT_POSE_STALE;
inline constexpr auto FAULT_BATTERY_LOW          = FaultType::FAULT_BATTERY_LOW;
inline constexpr auto FAULT_BATTERY_CRITICAL     = FaultType::FAULT_BATTERY_CRITICAL;
inline constexpr auto FAULT_BATTERY_RTL          = FaultType::FAULT_BATTERY_RTL;
inline constexpr auto FAULT_THERMAL_WARNING      = FaultType::FAULT_THERMAL_WARNING;
inline constexpr auto FAULT_THERMAL_CRITICAL     = FaultType::FAULT_THERMAL_CRITICAL;
inline constexpr auto FAULT_PERCEPTION_DEAD      = FaultType::FAULT_PERCEPTION_DEAD;
inline constexpr auto FAULT_FC_LINK_LOST         = FaultType::FAULT_FC_LINK_LOST;
inline constexpr auto FAULT_GEOFENCE_BREACH      = FaultType::FAULT_GEOFENCE_BREACH;
inline constexpr auto FAULT_VIO_DEGRADED         = FaultType::FAULT_VIO_DEGRADED;
inline constexpr auto FAULT_VIO_LOST             = FaultType::FAULT_VIO_LOST;
inline constexpr auto FAULT_FC_PREFLIGHT_TIMEOUT = FaultType::FAULT_FC_PREFLIGHT_TIMEOUT;
inline constexpr auto FAULT_PLANNER_STALL        = FaultType::FAULT_PLANNER_STALL;
inline constexpr auto FAULT_SYSTEM_MONITOR_LOST  = FaultType::FAULT_SYSTEM_MONITOR_LOST;
using drone::ipc::to_uint;

// ═══════════════════════════════════════════════════════════
// FaultState — output of evaluate()
// ═══════════════════════════════════════════════════════════
struct FaultState {
    FaultAction recommended_action = FaultAction::NONE;
    uint32_t    active_faults      = 0;          // bitmask of FaultType
    const char* reason             = "nominal";  // human-readable
};

// ═══════════════════════════════════════════════════════════
// FaultConfig — thresholds loaded from config JSON
// ═══════════════════════════════════════════════════════════
struct FaultConfig {
    // Pose staleness
    uint64_t pose_stale_timeout_ns    = 500'000'000ULL;    // 500 ms
    uint64_t system_health_timeout_ns = 3'000'000'000ULL;  // three monitor periods

    // Battery — three-tier progressive escalation
    float battery_warn_percent = 30.0f;  // → WARN (alert GCS, continue)
    float battery_rtl_percent  = 20.0f;  // → RTL (return to launch)
    float battery_crit_percent = 10.0f;  // → EMERGENCY_LAND (land now)

    // FC link
    uint64_t fc_link_lost_timeout_ns = 3'000'000'000ULL;  // 3 s → LOITER
    // FC link-loss contingency: LOITER for this long, then auto-RTL
    uint64_t fc_link_rtl_timeout_ns = 15'000'000'000ULL;  // 15 s → RTL

    // Loiter → RTL escalation delay (general, not FC-specific)
    uint64_t loiter_escalation_timeout_ns = 30'000'000'000ULL;  // 30 s

    // VIO quality thresholds (Pose.quality: 0=lost, 1=degraded, 2=good, 3=excellent)
    uint32_t vio_quality_loiter_threshold = 1;  // quality <= this → LOITER
    uint32_t vio_quality_rtl_threshold    = 0;  // quality <= this → RTL
};

// ═══════════════════════════════════════════════════════════
// FaultManager — graceful degradation engine
// ═══════════════════════════════════════════════════════════
class FaultManager {
public:
    enum class PoseFreshness { MISSING, CLOCK_AHEAD, FRESH, STALE };

    struct PoseAge {
        PoseFreshness freshness;
        uint64_t      age_ns = 0;
    };

    /// Compare only timestamps from the same clock epoch. Future or missing data
    /// cannot establish staleness or confirm that fresh poses have resumed.
    [[nodiscard]] PoseAge classify_pose_age(uint64_t pose_ns, uint64_t now_ns) const {
        if (pose_ns == 0) return {PoseFreshness::MISSING};
        if (pose_ns > now_ns) return {PoseFreshness::CLOCK_AHEAD};
        const uint64_t age_ns = now_ns - pose_ns;
        return {age_ns > config_.pose_stale_timeout_ns ? PoseFreshness::STALE
                                                       : PoseFreshness::FRESH,
                age_ns};
    }

    /// Construct with config-driven thresholds.
    /// @param cfg  Drone config — reads "fault_manager.*" keys.
    template<typename Config>
    explicit FaultManager(const Config& cfg) {
        // PR #776 review fix (Copilot — codebase-convention P2): all cfg.get
        // callsites now use `drone::cfg_key::fault_manager::*` constants
        // instead of raw string literals.  Matches the policy enforced by
        // the review-data-plumbing rule (PR #773): a typo in a constant
        // becomes a compile error; a typo in a string literal silently
        // returns `default`.
        //
        // PR #775 review fix (security P2 — CLAUDE.md §"Unguarded
        // signed→unsigned casts on durations/sizes/counts"): every
        // cfg.get<int> result is clamped to non-negative BEFORE the
        // static_cast<uint64_t>, otherwise a tampered config with a
        // negative integer (e.g. `"fault_manager.fc_link_lost_timeout_ms":
        // -1`) wraps to ~584 years and silently disables the fault.
        namespace fk = drone::cfg_key::fault_manager;

        config_.pose_stale_timeout_ns =
            static_cast<uint64_t>(
                std::max(0, cfg.template get<int>(fk::POSE_STALE_TIMEOUT_MS, 500))) *
            1'000'000ULL;
        const int monitor_rate =
            std::max(1, cfg.template get<int>(drone::cfg_key::system_monitor::UPDATE_RATE_HZ, 1));
        config_.system_health_timeout_ns = 3'000'000ULL * std::max(1, 1000 / monitor_rate);

        config_.battery_warn_percent = cfg.template get<float>(fk::BATTERY_WARN_PERCENT, 30.0f);
        config_.battery_rtl_percent  = cfg.template get<float>(fk::BATTERY_RTL_PERCENT, 20.0f);
        config_.battery_crit_percent = cfg.template get<float>(fk::BATTERY_CRIT_PERCENT, 10.0f);

        config_.fc_link_lost_timeout_ns =
            static_cast<uint64_t>(
                std::max(0, cfg.template get<int>(fk::FC_LINK_LOST_TIMEOUT_MS, 3000))) *
            1'000'000ULL;

        config_.fc_link_rtl_timeout_ns =
            static_cast<uint64_t>(
                std::max(0, cfg.template get<int>(fk::FC_LINK_RTL_TIMEOUT_MS, 15000))) *
            1'000'000ULL;

        config_.loiter_escalation_timeout_ns =
            static_cast<uint64_t>(
                std::max(0, cfg.template get<int>(fk::LOITER_ESCALATION_TIMEOUT_S, 30))) *
            1'000'000'000ULL;

        {
            int loiter_q = cfg.template get<int>(fk::VIO_QUALITY_LOITER_THRESHOLD, 1);
            int rtl_q    = cfg.template get<int>(fk::VIO_QUALITY_RTL_THRESHOLD, 0);
            config_.vio_quality_loiter_threshold =
                static_cast<uint32_t>(std::clamp(loiter_q, 0, 3));
            config_.vio_quality_rtl_threshold = static_cast<uint32_t>(std::clamp(rtl_q, 0, 3));
        }

        DRONE_LOG_INFO("[FaultMgr] Thresholds: pose_stale={}ms, "
                       "batt_warn={}%, batt_rtl={}%, batt_crit={}%, "
                       "fc_lost={}ms, fc_rtl={}ms, loiter_esc={}s, "
                       "vio_loiter_q<={}, vio_rtl_q<={}",
                       config_.pose_stale_timeout_ns / 1'000'000, config_.battery_warn_percent,
                       config_.battery_rtl_percent, config_.battery_crit_percent,
                       config_.fc_link_lost_timeout_ns / 1'000'000,
                       config_.fc_link_rtl_timeout_ns / 1'000'000,
                       config_.loiter_escalation_timeout_ns / 1'000'000'000,
                       config_.vio_quality_loiter_threshold, config_.vio_quality_rtl_threshold);
    }

    /// Construct with explicit config (for unit tests).
    explicit FaultManager(const FaultConfig& cfg) : config_(cfg) {}

    /// Evaluate all fault conditions and return the highest-priority action.
    ///
    /// @param health           Latest SystemHealth from Process 7.
    /// @param fc_state         Latest FCState from Process 5.
    /// @param pose_timestamp_ns  Timestamp from the last received Pose.
    /// @param now_ns           Current monotonic time (steady_clock).
    /// @return FaultState with recommended action and active fault bitmask.
    [[nodiscard]] FaultState evaluate(const drone::ipc::SystemHealth& reported_health,
                                      const drone::ipc::FCState&      fc_state,
                                      uint64_t pose_timestamp_ns, uint64_t now_ns,
                                      uint32_t pose_quality = 2, bool require_system_health = false,
                                      bool pre_takeoff = false) {
        FaultState result;
        update_system_health(reported_health, now_ns);
        const bool monitor_lost = system_health_expired(now_ns, require_system_health);
        const drone::ipc::SystemHealth unavailable_health{};
        const auto*                    recent_health = fresh_system_health(now_ns);
        const auto& health = recent_health != nullptr ? *recent_health : unavailable_health;
        if (monitor_lost) {
            result.active_faults |= FAULT_SYSTEM_MONITOR_LOST;
            escalate(result, FaultAction::LOITER, "system monitor health reports lost");
        }

        // ── 1. Critical process death (comms / SLAM) ────────
        if (health.critical_failure) {
            result.active_faults |= FAULT_CRITICAL_PROCESS;
            escalate(result, FaultAction::LOITER, "critical process unavailable");
        }

        // ── 2. Pose staleness ───────────────────────────────
        if (classify_pose_age(pose_timestamp_ns, now_ns).freshness == PoseFreshness::STALE) {
            result.active_faults |= FAULT_POSE_STALE;
            escalate(result, FaultAction::LOITER, "pose data stale");
        }

        // ── 3. VIO health degradation ────────────────────────
        // Only evaluate VIO quality after we've received at least one valid pose.
        // Debounce: require kVioDebounceCount consecutive low-quality readings
        // before firing, to prevent a single transient glitch (e.g. a zero-init
        // FaultOverrides warmup) from triggering irreversible RTL.
        if (pose_timestamp_ns > 0) {
            if (pose_quality <= config_.vio_quality_rtl_threshold) {
                vio_low_quality_count_ = std::min(vio_low_quality_count_ + 1, kVioDebounceCount);
                if (vio_low_quality_count_ >= kVioDebounceCount) {
                    result.active_faults |= FAULT_VIO_LOST;
                    escalate(result, FaultAction::RTL, "VIO tracking lost");
                }
            } else if (pose_quality <= config_.vio_quality_loiter_threshold) {
                vio_low_quality_count_ = std::min(vio_low_quality_count_ + 1, kVioDebounceCount);
                if (vio_low_quality_count_ >= kVioDebounceCount) {
                    result.active_faults |= FAULT_VIO_DEGRADED;
                    escalate(result, FaultAction::LOITER, "VIO quality degraded");
                }
            } else {
                vio_low_quality_count_ = 0;  // reset on good reading
            }
        }

        // ── 4. Battery — three-tier progressive escalation ──
        if (fc_state.connected && fc_state.battery_remaining > 0.0f) {
            if (fc_state.battery_remaining < config_.battery_crit_percent) {
                result.active_faults |= FAULT_BATTERY_CRITICAL;
                escalate(result, FaultAction::EMERGENCY_LAND, "battery critical");
            } else if (fc_state.battery_remaining < config_.battery_rtl_percent) {
                result.active_faults |= FAULT_BATTERY_RTL;
                escalate(result, FaultAction::RTL, "battery low — RTL");
            } else if (fc_state.battery_remaining < config_.battery_warn_percent) {
                result.active_faults |= FAULT_BATTERY_LOW;
                escalate(result, FaultAction::WARN, "battery warning");
            }
        }

        // ── 5. Thermal ──────────────────────────────────────
        if (health.thermal_zone >= 3) {
            result.active_faults |= FAULT_THERMAL_CRITICAL;
            escalate(result, FaultAction::RTL, "thermal critical");
        } else if (health.thermal_zone == 2) {
            result.active_faults |= FAULT_THERMAL_WARNING;
            escalate(result, FaultAction::WARN, "thermal warning");
        }

        // ── 6. Perception process death ─────────────────────
        if (is_process_unavailable(health, "perception")) {
            result.active_faults |= FAULT_PERCEPTION_DEAD;
            escalate(result, FaultAction::WARN,
                     "perception unavailable — obstacle avoidance degraded");
        }

        // ── 7. FC link lost — LOITER then escalate to RTL ─
        if (!fc_state.connected && fc_state.timestamp_ns > 0 && now_ns > fc_state.timestamp_ns) {
            uint64_t fc_age = now_ns - fc_state.timestamp_ns;
            if (fc_age > config_.fc_link_rtl_timeout_ns) {
                // Contingency: been disconnected too long → RTL
                result.active_faults |= FAULT_FC_LINK_LOST;
                escalate(result, FaultAction::RTL, "FC link lost — contingency RTL");
            } else if (fc_age > config_.fc_link_lost_timeout_ns) {
                // Initial: loiter and wait for reconnect
                result.active_faults |= FAULT_FC_LINK_LOST;
                escalate(result, FaultAction::LOITER, "FC link lost — loitering");
            }
        }

        // ── 8. Geofence breach ──────────────────────────────
        if (geofence_violated_) {
            result.active_faults |= FAULT_GEOFENCE_BREACH;
            escalate(result, FaultAction::RTL, "geofence breach");
        }

        // ── 8a. PREFLIGHT timeout (Issue #718) ───────────────
        // MissionStateTick has already DISARMed + transitioned the
        // FSM → IDLE.  Surface as WARN so GCS sees the cause; no
        // further in-flight escalation since the vehicle isn't flying.
        if (preflight_timeout_) {
            result.active_faults |= FAULT_FC_PREFLIGHT_TIMEOUT;
            escalate(result, FaultAction::WARN, "preflight timeout — disarmed and aborted");
        }

        // ── 8b. Planner stall (Issues #718 / #765) ───────────
        // ThreadWatchdog detected the planning_loop thread stuck for
        // longer than its own `heartbeat_timeout_s` (default 5 s for
        // critical threads — there is no separate `planner_stall_*` key;
        // see config_keys.h comment for the rationale).  Vehicle is in
        // the air — never disarm; LOITER lets the existing loiter-
        // escalation timer take over if the stall persists.
        if (planner_stall_) {
            result.active_faults |= FAULT_PLANNER_STALL;
            escalate(result, FaultAction::LOITER, "planner thread stalled");
        }

        // Preflight uses the current fault to hold ARM and takeoff. The
        // escalation latch and timer start when the mission leaves preflight.
        if (pre_takeoff) return result;

        // ── 9. Enforce escalation-only policy ───────────────
        // Once we've escalated to a higher action, never downgrade.
        // Applied BEFORE the loiter timer so that a cleared LOITER
        // cause still counts toward the escalation timeout.
        if (result.recommended_action < high_water_mark_) {
            result.recommended_action = high_water_mark_;
            result.reason             = high_water_reason_;
        } else if (result.recommended_action > high_water_mark_) {
            high_water_mark_   = result.recommended_action;
            high_water_reason_ = result.reason;
        }

        // ── 10. Loiter escalation to RTL ────────────────────
        // If the effective action (post high-water mark) has been
        // LOITER for too long, escalate to RTL.
        if (result.recommended_action == FaultAction::LOITER) {
            if (loiter_start_ns_ == 0) {
                loiter_start_ns_ = now_ns;  // start the timer
            } else if (now_ns - loiter_start_ns_ > config_.loiter_escalation_timeout_ns) {
                result.recommended_action = FaultAction::RTL;
                result.reason             = "loiter timeout — escalating to RTL";
                high_water_mark_          = FaultAction::RTL;
                high_water_reason_        = result.reason;
            }
        } else if (result.recommended_action > FaultAction::LOITER) {
            loiter_start_ns_ = 0;  // reset — already above LOITER
        } else {
            loiter_start_ns_ = 0;  // reset — below LOITER (nominal/warn)
        }

        return result;
    }

    /// Require both flight-critical processes to have reported usable worker health.
    [[nodiscard]] bool critical_workers_ready(uint64_t now_ns) const {
        using drone::ipc::ThreadHealthState;
        const auto* health = fresh_system_health(now_ns);
        if (health == nullptr || health->critical_failure) return false;
        const auto* end = health->processes + health->num_processes;
        for (const auto* name : drone::ipc::kFlightCriticalProcesses) {
            const auto* entry = std::find_if(health->processes, end, [name](const auto& process) {
                return std::strncmp(process.name, name, sizeof(process.name)) == 0;
            });
            if (entry == end || !entry->alive) return false;
            const auto state = health->thread_faults[entry - health->processes].state;
            if (state != ThreadHealthState::HEALTHY && state != ThreadHealthState::DEGRADED) {
                return false;
            }
        }
        return true;
    }

    /// Reset the escalation state (e.g. after landing / new mission).
    ///
    /// PR #775 review fix (fault-recovery P2 — process-restart docs):
    /// Both `preflight_timeout_` and `planner_stall_` are IN-MEMORY
    /// state.  If P7 restarts P4 mid-stall, the latched fault bits are
    /// wiped along with the process — the loiter-escalation timer (30 s
    /// default at `loiter_escalation_timeout_ns`) also resets.  A
    /// persistent stall will re-raise within one watchdog scan period
    /// post-restart, so RTL escalation still happens — just delayed by
    /// up to one full loiter-escalation cycle per restart.  Acceptable
    /// for the cold-start hardening defense system; documented here so
    /// the trade-off is visible if a future change wants IPC-level
    /// fault persistence (e.g. P7-backed sticky fault store).
    void reset() {
        system_health_reference_ns_.reset();
        high_water_mark_       = FaultAction::NONE;
        high_water_reason_     = "nominal";
        loiter_start_ns_       = 0;
        geofence_violated_     = false;
        vio_low_quality_count_ = 0;
        preflight_timeout_     = false;
        planner_stall_         = false;
    }

    /// Current high-water mark (highest action ever returned).
    [[nodiscard]] FaultAction high_water_mark() const { return high_water_mark_; }

    /// Get the config (for inspection / logging).
    [[nodiscard]] const FaultConfig& config() const { return config_; }

    /// Set geofence violation state (called from the planning loop).
    void set_geofence_violation(bool violated) { geofence_violated_ = violated; }

    /// Issue #718 — raise the PREFLIGHT-timeout fault flag.  Called
    /// from the planning loop with the boolean returned by
    /// `MissionStateTick::consume_preflight_timeout_event()`.
    ///
    /// **Latch semantics (PR #775 review fix — fault-recovery + test-quality
    /// + api-contract P1):** the flag is OR-latched, NOT direct-assigned.
    /// Once raised, `FAULT_FC_PREFLIGHT_TIMEOUT` remains in `active_faults`
    /// across subsequent `evaluate()` calls (so GCS polling at 500 ms–1 s
    /// reliably sees the bit despite the planner ticking at 10 Hz) until
    /// `reset()` clears it on the next mission.  The previous direct-
    /// assign behaviour caused the bit to appear for exactly ONE
    /// MissionStatus publication then drop — operationally invisible to
    /// most GCS polling intervals.
    ///
    /// Passing `false` is a no-op (use `reset()` to clear).
    void set_preflight_timeout(bool timed_out) {
        if (timed_out) preflight_timeout_ = true;
    }

    /// Issues #718 / #765 — raise the planner-stall fault flag.  Called
    /// from the planning loop with the boolean returned by
    /// `PlannerStallHandler::consume_event()`.
    ///
    /// **Latch semantics (PR #775 review fix):** same as
    /// `set_preflight_timeout` above — OR-latched, never cleared except
    /// via `reset()`.  Without the latch, `FAULT_PLANNER_STALL` would
    /// drop from `active_faults` the tick after the stuck-event fires
    /// (one-shot consume_event() returns false on every non-event tick).
    /// The LOITER recommended_action persists via the existing high-water
    /// mark; this latch ensures the cause-bit identity also persists for
    /// GCS visibility.
    void set_planner_stall(bool stalled) {
        if (stalled) planner_stall_ = true;
    }

private:
    static constexpr int kVioDebounceCount = 3;

    FaultConfig                             config_;
    FaultAction                             high_water_mark_       = FaultAction::NONE;
    const char*                             high_water_reason_     = "nominal";
    uint64_t                                loiter_start_ns_       = 0;
    bool                                    geofence_violated_     = false;
    int                                     vio_low_quality_count_ = 0;
    bool                                    preflight_timeout_     = false;  // Issue #718
    bool                                    planner_stall_         = false;  // Issues #718 / #765
    std::optional<uint64_t>                 system_health_reference_ns_;
    std::optional<drone::ipc::SystemHealth> latest_system_health_;

    [[nodiscard]] const drone::ipc::SystemHealth* fresh_system_health(uint64_t now_ns) const {
        if (!latest_system_health_ || latest_system_health_->timestamp_ns > now_ns ||
            now_ns - latest_system_health_->timestamp_ns > config_.system_health_timeout_ns) {
            return nullptr;
        }
        return &*latest_system_health_;
    }

    void update_system_health(const drone::ipc::SystemHealth& report, uint64_t now_ns) {
        if (latest_system_health_ && latest_system_health_->timestamp_ns > now_ns) {
            latest_system_health_.reset();
        }
        const auto timestamp = report.timestamp_ns;
        if (timestamp == 0 || timestamp > now_ns ||
            now_ns - timestamp > config_.system_health_timeout_ns ||
            (latest_system_health_ && timestamp <= latest_system_health_->timestamp_ns) ||
            !report.validate()) {
            return;
        }
        latest_system_health_ = report;
    }

    bool system_health_expired(uint64_t now_ns, bool required) {
        if (!required) {
            system_health_reference_ns_.reset();
            return false;
        }
        const auto timestamp_ns = latest_system_health_ ? latest_system_health_->timestamp_ns
                                                        : now_ns;
        if (!system_health_reference_ns_ || now_ns < *system_health_reference_ns_) {
            system_health_reference_ns_ = timestamp_ns;
        } else if (latest_system_health_) {
            *system_health_reference_ns_ = std::max(*system_health_reference_ns_, timestamp_ns);
        }
        return now_ns - *system_health_reference_ns_ > config_.system_health_timeout_ns;
    }

    /// Escalate to a higher action (no-op if target is lower/equal).
    static void escalate(FaultState& state, FaultAction target, const char* reason) {
        if (target > state.recommended_action) {
            state.recommended_action = target;
            state.reason             = reason;
        }
    }

    /// Check both process presence and whether its critical workers can respond.
    static bool is_process_unavailable(const drone::ipc::SystemHealth& health, const char* name) {
        for (uint8_t i = 0; i < std::min(health.num_processes, drone::ipc::kMaxTrackedProcesses);
             ++i) {
            if (std::strncmp(health.processes[i].name, name, sizeof(health.processes[i].name)) ==
                0) {
                const auto state = health.thread_faults[i].state;
                return !health.processes[i].alive ||
                       state == drone::ipc::ThreadHealthState::CRITICAL ||
                       state == drone::ipc::ThreadHealthState::STALE;
            }
        }
        return false;  // not tracked → assume alive
    }
};

}  // namespace drone::planner
