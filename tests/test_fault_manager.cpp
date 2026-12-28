// tests/test_fault_manager.cpp
// Unit tests for FaultManager graceful-degradation engine.
#include "ipc/raw_serializer.h"
#include "monitor/systemd_failures.h"
#include "planner/fault_manager.h"

#include <cstring>
#include <filesystem>
#include <fstream>

#include <gtest/gtest.h>

using namespace drone::planner;
using drone::ipc::SystemHealth;
using drone::ipc::FCState;

// ═══════════════════════════════════════════════════════════
// Helpers — build fresh health / fc_state structs
// ═══════════════════════════════════════════════════════════
namespace {

constexpr uint64_t MS = 1'000'000ULL;
constexpr uint64_t S  = 1'000'000'000ULL;

/// Return a nominal SystemHealth (all OK).
SystemHealth make_healthy() {
    SystemHealth h{};
    h.timestamp_ns      = 1'000 * S;
    h.cpu_usage_percent = 30.0f;
    h.thermal_zone      = 0;
    h.critical_failure  = false;
    h.num_processes     = 0;
    return h;
}

/// Return a nominal FCState (connected, battery full).
FCState make_fc_ok() {
    FCState fc{};
    fc.timestamp_ns      = 1'000 * S;
    fc.connected         = true;
    fc.battery_remaining = 80.0f;
    fc.battery_voltage   = 16.0f;
    fc.armed             = true;
    return fc;
}

/// Add a process entry to health.
void add_process(SystemHealth& h, const char* name, bool alive) {
    ASSERT_LT(h.num_processes, drone::ipc::kMaxTrackedProcesses)
        << "add_process() would overflow processes[]";
    auto& p = h.processes[h.num_processes];
    std::strncpy(p.name, name, sizeof(p.name) - 1);
    p.alive        = alive;
    p.last_seen_ns = h.timestamp_ns;
    ++h.num_processes;
}

/// Default config for tests.
FaultConfig default_cfg() {
    FaultConfig c;
    c.pose_stale_timeout_ns        = 500 * MS;  // 500 ms
    c.battery_warn_percent         = 30.0f;
    c.battery_rtl_percent          = 20.0f;
    c.battery_crit_percent         = 10.0f;
    c.fc_link_lost_timeout_ns      = 3 * S;   // 3 s
    c.fc_link_rtl_timeout_ns       = 15 * S;  // 15 s
    c.loiter_escalation_timeout_ns = 30 * S;  // 30 s
    return c;
}

}  // namespace

// ═══════════════════════════════════════════════════════════
// Nominal — no faults
// ═══════════════════════════════════════════════════════════
TEST(FaultManagerTest, NominalReturnsNone) {
    FaultManager mgr(default_cfg());
    auto         health = make_healthy();
    auto         fc     = make_fc_ok();
    uint64_t     now    = 1'000 * S + 100 * MS;  // 100 ms after health ts

    auto result = mgr.evaluate(health, fc, now - 50 * MS, now);

    EXPECT_EQ(result.recommended_action, FaultAction::NONE);
    EXPECT_EQ(result.active_faults, FAULT_NONE);
    EXPECT_EQ(mgr.high_water_mark(), FaultAction::NONE);
}

TEST(FaultManagerTest, PoseFreshnessMatchesStaleFaultAcrossClockChanges) {
    using Freshness           = FaultManager::PoseFreshness;
    constexpr uint64_t now    = 1'000 * S;
    auto               cfg    = default_cfg();
    cfg.pose_stale_timeout_ns = 200 * MS;
    FaultManager mgr(cfg);
    const auto   health = make_healthy();
    const auto   fc     = make_fc_ok();

    const auto check = [&](uint64_t stamp, uint64_t sampled_now, Freshness expected,
                           uint64_t expected_age) {
        const auto age = mgr.classify_pose_age(stamp, sampled_now);
        EXPECT_EQ(age.freshness, expected);
        EXPECT_EQ(age.age_ns, expected_age);
        const auto result = mgr.evaluate(health, fc, stamp, sampled_now);
        EXPECT_EQ((result.active_faults & FAULT_POSE_STALE) != FAULT_NONE,
                  expected == Freshness::STALE);
    };

    check(0, now, Freshness::MISSING, 0);
    check(now + MS, now, Freshness::CLOCK_AHEAD, 0);
    check(now, now, Freshness::FRESH, 0);
    check(now - 200 * MS, now, Freshness::FRESH, 200 * MS);
    check(now - 200 * MS - 1, now, Freshness::STALE, 200 * MS + 1);
    check(now - 300 * MS, now, Freshness::STALE, 300 * MS);
    check(0, now, Freshness::MISSING, 0);
    check(now, now - MS, Freshness::CLOCK_AHEAD, 0);
    check(now - 2 * MS, now - MS, Freshness::FRESH, MS);
}

// ═══════════════════════════════════════════════════════════
// Critical process death → LOITER
// ═══════════════════════════════════════════════════════════
TEST(FaultManagerTest, CriticalProcessDeath) {
    FaultManager mgr(default_cfg());
    auto         health     = make_healthy();
    health.critical_failure = true;
    auto     fc             = make_fc_ok();
    uint64_t now            = 1'000 * S;

    auto result = mgr.evaluate(health, fc, now - 10 * MS, now);

    EXPECT_EQ(result.recommended_action, FaultAction::LOITER);
    EXPECT_TRUE(result.active_faults & FAULT_CRITICAL_PROCESS);
}

TEST(FaultManagerTest, StartupWorkerLossClearsBeforeFlightButLatchesInFlight) {
    using drone::ipc::ThreadHealthState;
    FaultManager mgr(default_cfg());
    auto         health = make_healthy();
    auto         fc     = make_fc_ok();
    auto         now    = health.timestamp_ns;
    fc.armed            = false;
    add_process(health, "slam_vio_nav", true);
    auto evaluate_preflight = [&] {
        return mgr.evaluate(health, fc, now, now, 2, false, true);
    };

    EXPECT_FALSE(mgr.critical_workers_ready(now));
    EXPECT_EQ(evaluate_preflight().active_faults, FAULT_NONE);
    EXPECT_FALSE(mgr.critical_workers_ready(now));  // Comms has not announced itself.

    add_process(health, "comms", true);
    health.thread_faults[1].state = ThreadHealthState::STARTING;
    health.timestamp_ns           = ++now;
    EXPECT_EQ(evaluate_preflight().recommended_action, FaultAction::NONE);
    EXPECT_FALSE(mgr.critical_workers_ready(now));

    health.thread_faults[1].state = ThreadHealthState::STALE;
    health.critical_failure       = true;
    health.timestamp_ns           = now += 4 * S;
    const auto delayed_start      = evaluate_preflight();
    EXPECT_TRUE(delayed_start.active_faults & FAULT_CRITICAL_PROCESS);
    EXPECT_EQ(delayed_start.recommended_action, FaultAction::LOITER);
    EXPECT_EQ(mgr.high_water_mark(), FaultAction::NONE);
    EXPECT_FALSE(mgr.critical_workers_ready(now));

    health.thread_faults[1].state = ThreadHealthState::HEALTHY;
    health.critical_failure       = false;
    health.timestamp_ns           = ++now;
    EXPECT_EQ(evaluate_preflight().recommended_action, FaultAction::NONE);
    EXPECT_TRUE(mgr.critical_workers_ready(now));
    EXPECT_FALSE(mgr.critical_workers_ready(now + 4 * S));  // Stale P7 report.

    health.thermal_zone = 3;
    health.timestamp_ns = ++now;
    EXPECT_EQ(evaluate_preflight().recommended_action, FaultAction::RTL);
    EXPECT_EQ(mgr.high_water_mark(), FaultAction::NONE);
    health.thermal_zone = 0;
    health.timestamp_ns = ++now;
    EXPECT_EQ(evaluate_preflight().recommended_action, FaultAction::NONE);

    fc.armed                      = true;
    health.thread_faults[1].state = ThreadHealthState::STALE;
    health.critical_failure       = true;
    health.timestamp_ns           = ++now;
    auto airborne                 = mgr.evaluate(health, fc, now, now, 2, true);
    EXPECT_TRUE(airborne.active_faults & FAULT_CRITICAL_PROCESS);
    EXPECT_EQ(airborne.recommended_action, FaultAction::LOITER);

    health.thread_faults[1].state = ThreadHealthState::HEALTHY;
    health.critical_failure       = false;
    health.timestamp_ns           = now += 31 * S;
    airborne                      = mgr.evaluate(health, fc, now, now, 2, true);
    EXPECT_EQ(airborne.active_faults, FAULT_NONE);
    EXPECT_EQ(airborne.recommended_action, FaultAction::RTL);
}

TEST(FaultManagerTest, LegacyProcessLivenessDoesNotEstablishWorkerReadiness) {
    using drone::ipc::RawSerializer;
    FaultManager mgr(default_cfg());
    auto         health = make_healthy();
    add_process(health, "comms", true);
    add_process(health, "slam_vio_nav", true);
    const auto   bytes = RawSerializer<SystemHealth>{}.serialize(health);
    SystemHealth legacy{};
    ASSERT_TRUE(RawSerializer<SystemHealth>{}.deserialize(
        bytes.data(), drone::ipc::kLegacySystemHealthSize, legacy));
    const auto now = health.timestamp_ns;
    const auto fc  = make_fc_ok();
    EXPECT_EQ(mgr.evaluate(legacy, fc, now, now).recommended_action, FaultAction::NONE);
    EXPECT_FALSE(mgr.critical_workers_ready(now));

    ++health.timestamp_ns;
    EXPECT_EQ(mgr.evaluate(health, fc, now + 1, now + 1).recommended_action, FaultAction::NONE);
    EXPECT_TRUE(mgr.critical_workers_ready(now + 1));
}

// ═══════════════════════════════════════════════════════════
// Pose staleness → LOITER
// ═══════════════════════════════════════════════════════════
TEST(FaultManagerTest, PoseStaleTriggersLoiter) {
    FaultManager mgr(default_cfg());
    auto         health = make_healthy();
    auto         fc     = make_fc_ok();
    uint64_t     now    = 1'000 * S;

    // Pose is 600 ms old — exceeds 500 ms threshold
    auto result = mgr.evaluate(health, fc, now - 600 * MS, now);

    EXPECT_EQ(result.recommended_action, FaultAction::LOITER);
    EXPECT_TRUE(result.active_faults & FAULT_POSE_STALE);
}

TEST(FaultManagerTest, PoseNotStaleBelowTimeout) {
    FaultManager mgr(default_cfg());
    auto         health = make_healthy();
    auto         fc     = make_fc_ok();
    uint64_t     now    = 1'000 * S;

    // Pose is 400 ms old — below 500 ms threshold
    auto result = mgr.evaluate(health, fc, now - 400 * MS, now);

    EXPECT_EQ(result.recommended_action, FaultAction::NONE);
    EXPECT_EQ(result.active_faults & FAULT_POSE_STALE, 0u);
}

// ═══════════════════════════════════════════════════════════
// Battery low → RTL
// ═══════════════════════════════════════════════════════════
TEST(FaultManagerTest, BatteryLowTriggersRTL) {
    FaultManager mgr(default_cfg());
    auto         health  = make_healthy();
    auto         fc      = make_fc_ok();
    fc.battery_remaining = 15.0f;  // below 20% RTL threshold
    uint64_t now         = 1'000 * S;

    auto result = mgr.evaluate(health, fc, now - 10 * MS, now);

    EXPECT_EQ(result.recommended_action, FaultAction::RTL);
    EXPECT_TRUE(result.active_faults & FAULT_BATTERY_RTL);
    EXPECT_FALSE(result.active_faults & FAULT_BATTERY_CRITICAL);
}

// ═══════════════════════════════════════════════════════════
// Battery critical → EMERGENCY_LAND
// ═══════════════════════════════════════════════════════════
TEST(FaultManagerTest, BatteryCriticalTriggersEmergencyLand) {
    FaultManager mgr(default_cfg());
    auto         health  = make_healthy();
    auto         fc      = make_fc_ok();
    fc.battery_remaining = 8.0f;  // below 10% crit
    uint64_t now         = 1'000 * S;

    auto result = mgr.evaluate(health, fc, now - 10 * MS, now);

    EXPECT_EQ(result.recommended_action, FaultAction::EMERGENCY_LAND);
    EXPECT_TRUE(result.active_faults & FAULT_BATTERY_CRITICAL);
    // battery_critical is checked first, so BATTERY_LOW should not be set
    EXPECT_FALSE(result.active_faults & FAULT_BATTERY_LOW);
}

// ═══════════════════════════════════════════════════════════
// Thermal warning → WARN
// ═══════════════════════════════════════════════════════════
TEST(FaultManagerTest, ThermalWarningTriggersWarn) {
    FaultManager mgr(default_cfg());
    auto         health = make_healthy();
    health.thermal_zone = 2;
    auto     fc         = make_fc_ok();
    uint64_t now        = 1'000 * S;

    auto result = mgr.evaluate(health, fc, now - 10 * MS, now);

    EXPECT_EQ(result.recommended_action, FaultAction::WARN);
    EXPECT_TRUE(result.active_faults & FAULT_THERMAL_WARNING);
}

// ═══════════════════════════════════════════════════════════
// Thermal critical → RTL
// ═══════════════════════════════════════════════════════════
TEST(FaultManagerTest, ThermalCriticalTriggersRTL) {
    FaultManager mgr(default_cfg());
    auto         health = make_healthy();
    health.thermal_zone = 3;
    auto     fc         = make_fc_ok();
    uint64_t now        = 1'000 * S;

    auto result = mgr.evaluate(health, fc, now - 10 * MS, now);

    EXPECT_EQ(result.recommended_action, FaultAction::RTL);
    EXPECT_TRUE(result.active_faults & FAULT_THERMAL_CRITICAL);
}

// ═══════════════════════════════════════════════════════════
// Perception dead → WARN
// ═══════════════════════════════════════════════════════════
TEST(FaultManagerTest, PerceptionDeadTriggersWarn) {
    FaultManager mgr(default_cfg());
    auto         health = make_healthy();
    add_process(health, "perception", false);  // dead
    auto     fc  = make_fc_ok();
    uint64_t now = 1'000 * S;

    auto result = mgr.evaluate(health, fc, now - 10 * MS, now);

    EXPECT_EQ(result.recommended_action, FaultAction::WARN);
    EXPECT_TRUE(result.active_faults & FAULT_PERCEPTION_DEAD);
}

TEST(FaultManagerTest, PerceptionAliveNoFault) {
    FaultManager mgr(default_cfg());
    auto         health = make_healthy();
    add_process(health, "perception", true);  // alive
    auto     fc  = make_fc_ok();
    uint64_t now = 1'000 * S;

    auto result = mgr.evaluate(health, fc, now - 10 * MS, now);

    EXPECT_EQ(result.recommended_action, FaultAction::NONE);
    EXPECT_FALSE(result.active_faults & FAULT_PERCEPTION_DEAD);
}

TEST(FaultManagerTest, CriticalPerceptionWorkerStallTriggersWarnWhileProcessIsAlive) {
    FaultManager mgr(default_cfg());
    auto         health = make_healthy();
    add_process(health, "perception", true);
    health.thread_faults[0].state = drone::ipc::ThreadHealthState::CRITICAL;
    const uint64_t now            = 1'000 * S;
    auto           result         = mgr.evaluate(health, make_fc_ok(), now - 10 * MS, now);

    EXPECT_EQ(result.recommended_action, FaultAction::WARN);
    EXPECT_TRUE(result.active_faults & FAULT_PERCEPTION_DEAD);
}

// ═══════════════════════════════════════════════════════════
// FC link lost → LOITER
// ═══════════════════════════════════════════════════════════
TEST(FaultManagerTest, FCLinkLostTriggersLoiter) {
    FaultManager mgr(default_cfg());
    auto         health = make_healthy();
    auto         fc     = make_fc_ok();
    fc.connected        = false;
    fc.timestamp_ns     = 1'000 * S;
    uint64_t now        = 1'000 * S + 4 * S;  // 4 s with no FC → exceeds 3 s

    auto result = mgr.evaluate(health, fc, now - 10 * MS, now);

    EXPECT_EQ(result.recommended_action, FaultAction::LOITER);
    EXPECT_TRUE(result.active_faults & FAULT_FC_LINK_LOST);
}

TEST(FaultManagerTest, FCLinkLostBriefNoFault) {
    FaultManager mgr(default_cfg());
    auto         health = make_healthy();
    auto         fc     = make_fc_ok();
    fc.connected        = false;
    fc.timestamp_ns     = 1'000 * S;
    uint64_t now        = 1'000 * S + 2 * S;  // only 2 s — below 3 s threshold

    auto result = mgr.evaluate(health, fc, now - 10 * MS, now);

    EXPECT_EQ(result.recommended_action, FaultAction::NONE);
    EXPECT_FALSE(result.active_faults & FAULT_FC_LINK_LOST);
}

// ═══════════════════════════════════════════════════════════
// Escalation-only policy — can never downgrade
// ═══════════════════════════════════════════════════════════
TEST(FaultManagerTest, EscalationOnlyNeverDowngrades) {
    FaultManager mgr(default_cfg());
    auto         health = make_healthy();
    auto         fc     = make_fc_ok();
    uint64_t     now    = 1'000 * S;

    // First: battery low → RTL
    fc.battery_remaining = 15.0f;
    auto r1              = mgr.evaluate(health, fc, now - 10 * MS, now);
    EXPECT_EQ(r1.recommended_action, FaultAction::RTL);
    EXPECT_EQ(mgr.high_water_mark(), FaultAction::RTL);

    // Second: battery recovers (hypothetical) — should stay RTL
    fc.battery_remaining = 80.0f;
    auto r2              = mgr.evaluate(health, fc, now - 10 * MS, now + 1 * S);
    EXPECT_EQ(r2.recommended_action, FaultAction::RTL);
    EXPECT_EQ(mgr.high_water_mark(), FaultAction::RTL);
}

// ═══════════════════════════════════════════════════════════
// Loiter timeout escalation → RTL after 30 s
// ═══════════════════════════════════════════════════════════
TEST(FaultManagerTest, LoiterEscalatesToRTLAfterTimeout) {
    FaultConfig cfg                  = default_cfg();
    cfg.loiter_escalation_timeout_ns = 5 * S;  // 5 s for test speed
    FaultManager mgr(cfg);

    auto health             = make_healthy();
    health.critical_failure = true;  // → LOITER
    auto fc                 = make_fc_ok();

    // t=0: LOITER starts
    uint64_t t0 = 1'000 * S;
    auto     r1 = mgr.evaluate(health, fc, t0 - 10 * MS, t0);
    EXPECT_EQ(r1.recommended_action, FaultAction::LOITER);

    // t=3s: still LOITER
    auto r2 = mgr.evaluate(health, fc, t0 + 3 * S - 10 * MS, t0 + 3 * S);
    EXPECT_EQ(r2.recommended_action, FaultAction::LOITER);

    // t=6s: exceeds 5 s → RTL
    auto r3 = mgr.evaluate(health, fc, t0 + 6 * S - 10 * MS, t0 + 6 * S);
    EXPECT_EQ(r3.recommended_action, FaultAction::RTL);
    EXPECT_EQ(mgr.high_water_mark(), FaultAction::RTL);
}

// ═══════════════════════════════════════════════════════════
// LOITER cause cleared but high-water mark keeps LOITER → RTL after timeout
// ═══════════════════════════════════════════════════════════
TEST(FaultManagerTest, LoiterCauseClearedStillEscalatesViaHighWaterMark) {
    FaultConfig cfg                  = default_cfg();
    cfg.loiter_escalation_timeout_ns = 5 * S;
    FaultManager mgr(cfg);

    auto health_fault             = make_healthy();
    health_fault.critical_failure = true;            // → LOITER
    auto health_ok                = make_healthy();  // nominal
    auto fc                       = make_fc_ok();

    // t=0: LOITER starts (cause active)
    uint64_t t0 = 1'000 * S;
    auto     r1 = mgr.evaluate(health_fault, fc, t0 - 10 * MS, t0);
    EXPECT_EQ(r1.recommended_action, FaultAction::LOITER);

    // t=2s: cause clears — high-water mark should keep LOITER
    auto r2 = mgr.evaluate(health_ok, fc, t0 + 2 * S - 10 * MS, t0 + 2 * S);
    EXPECT_EQ(r2.recommended_action, FaultAction::LOITER)
        << "high-water mark should maintain LOITER even after cause clears";

    // t=6s: exceeds 5 s total — should escalate to RTL
    auto r3 = mgr.evaluate(health_ok, fc, t0 + 6 * S - 10 * MS, t0 + 6 * S);
    EXPECT_EQ(r3.recommended_action, FaultAction::RTL)
        << "loiter timeout should escalate to RTL even when original cause cleared";
    EXPECT_EQ(mgr.high_water_mark(), FaultAction::RTL);
}

// ═══════════════════════════════════════════════════════════
// Reset clears high-water mark
// ═══════════════════════════════════════════════════════════
TEST(FaultManagerTest, ResetClearsHighWaterMark) {
    FaultManager mgr(default_cfg());
    auto         health  = make_healthy();
    auto         fc      = make_fc_ok();
    fc.battery_remaining = 15.0f;  // → RTL
    uint64_t now         = 1'000 * S;

    (void)mgr.evaluate(health, fc, now - 10 * MS, now);  // side-effect: sets high_water_mark
    EXPECT_EQ(mgr.high_water_mark(), FaultAction::RTL);

    mgr.reset();
    EXPECT_EQ(mgr.high_water_mark(), FaultAction::NONE);

    // After reset, nominal input → NONE
    fc.battery_remaining = 80.0f;
    auto result          = mgr.evaluate(health, fc, now + 1 * S - 10 * MS, now + 1 * S);
    EXPECT_EQ(result.recommended_action, FaultAction::NONE);
}

// ═══════════════════════════════════════════════════════════
// Multiple simultaneous faults — highest wins
// ═══════════════════════════════════════════════════════════
TEST(FaultManagerTest, MultipleFaultsHighestActionWins) {
    FaultManager mgr(default_cfg());
    auto         health     = make_healthy();
    health.critical_failure = true;  // → LOITER
    health.thermal_zone     = 3;     // → RTL
    auto fc                 = make_fc_ok();
    fc.battery_remaining    = 8.0f;  // → EMERGENCY_LAND
    uint64_t now            = 1'000 * S;

    auto result = mgr.evaluate(health, fc, now - 10 * MS, now);

    // EMERGENCY_LAND is highest
    EXPECT_EQ(result.recommended_action, FaultAction::EMERGENCY_LAND);

    // All faults should be flagged
    EXPECT_TRUE(result.active_faults & FAULT_CRITICAL_PROCESS);
    EXPECT_TRUE(result.active_faults & FAULT_THERMAL_CRITICAL);
    EXPECT_TRUE(result.active_faults & FAULT_BATTERY_CRITICAL);
}

// ═══════════════════════════════════════════════════════════
// Battery critical overrides battery low
// ═══════════════════════════════════════════════════════════
TEST(FaultManagerTest, BatteryCritOverridesBatteryLow) {
    FaultManager mgr(default_cfg());
    auto         health  = make_healthy();
    auto         fc      = make_fc_ok();
    fc.battery_remaining = 5.0f;  // well below both thresholds
    uint64_t now         = 1'000 * S;

    auto result = mgr.evaluate(health, fc, now - 10 * MS, now);

    // Only BATTERY_CRITICAL should be set, not BATTERY_LOW
    // (because they are in if/else in evaluate())
    EXPECT_TRUE(result.active_faults & FAULT_BATTERY_CRITICAL);
    EXPECT_FALSE(result.active_faults & FAULT_BATTERY_LOW);
    EXPECT_EQ(result.recommended_action, FaultAction::EMERGENCY_LAND);
}

// ═══════════════════════════════════════════════════════════
// Pose timestamp zero → not treated as stale
// ═══════════════════════════════════════════════════════════
TEST(FaultManagerTest, PoseTimestampZeroIsNotStale) {
    FaultManager mgr(default_cfg());
    auto         health = make_healthy();
    auto         fc     = make_fc_ok();
    uint64_t     now    = 1'000 * S;

    // pose_timestamp_ns = 0 → skip staleness check
    auto result = mgr.evaluate(health, fc, 0, now);

    EXPECT_EQ(result.recommended_action, FaultAction::NONE);
    EXPECT_FALSE(result.active_faults & FAULT_POSE_STALE);
}

// ═══════════════════════════════════════════════════════════
// FC connected but low battery_remaining = 0 → no false alarm
// ═══════════════════════════════════════════════════════════
TEST(FaultManagerTest, BatteryRemainingZeroNoFalseAlarm) {
    FaultManager mgr(default_cfg());
    auto         health  = make_healthy();
    auto         fc      = make_fc_ok();
    fc.battery_remaining = 0.0f;  // not yet read from FC
    uint64_t now         = 1'000 * S;

    auto result = mgr.evaluate(health, fc, now - 10 * MS, now);

    // battery_remaining == 0 should be ignored (guard: > 0.0f)
    EXPECT_FALSE(result.active_faults & FAULT_BATTERY_LOW);
    EXPECT_FALSE(result.active_faults & FAULT_BATTERY_CRITICAL);
}

// ═══════════════════════════════════════════════════════════
// fault_action_name coverage
// ═══════════════════════════════════════════════════════════
TEST(FaultManagerTest, FaultActionNames) {
    EXPECT_STREQ(fault_action_name(FaultAction::NONE), "NONE");
    EXPECT_STREQ(fault_action_name(FaultAction::WARN), "WARN");
    EXPECT_STREQ(fault_action_name(FaultAction::LOITER), "LOITER");
    EXPECT_STREQ(fault_action_name(FaultAction::RTL), "RTL");
    EXPECT_STREQ(fault_action_name(FaultAction::EMERGENCY_LAND), "EMERGENCY_LAND");
}

// ═══════════════════════════════════════════════════════════
// Untracked process name → assumed alive, no fault
// ═══════════════════════════════════════════════════════════
TEST(FaultManagerTest, UntrackedProcessAssumedAlive) {
    FaultManager mgr(default_cfg());
    auto         health = make_healthy();
    // No processes registered — perception not tracked
    auto     fc  = make_fc_ok();
    uint64_t now = 1'000 * S;

    auto result = mgr.evaluate(health, fc, now - 10 * MS, now);

    EXPECT_FALSE(result.active_faults & FAULT_PERCEPTION_DEAD);
}

// ═══════════════════════════════════════════════════════════
// FC disconnected but timestamp_ns == 0 → no FC-link-lost fault
// ═══════════════════════════════════════════════════════════
TEST(FaultManagerTest, FCDisconnectedNoTimestampNoFault) {
    FaultManager mgr(default_cfg());
    auto         health = make_healthy();
    auto         fc     = make_fc_ok();
    fc.connected        = false;
    fc.timestamp_ns     = 0;  // never received
    uint64_t now        = 1'000 * S;

    auto result = mgr.evaluate(health, fc, now - 10 * MS, now);

    EXPECT_FALSE(result.active_faults & FAULT_FC_LINK_LOST);
}

// ═══════════════════════════════════════════════════════════
// FaultConfig defaults
// ═══════════════════════════════════════════════════════════
TEST(FaultManagerTest, DefaultConfigValues) {
    FaultConfig cfg;
    EXPECT_EQ(cfg.pose_stale_timeout_ns, 500'000'000ULL);
    EXPECT_FLOAT_EQ(cfg.battery_warn_percent, 30.0f);
    EXPECT_FLOAT_EQ(cfg.battery_rtl_percent, 20.0f);
    EXPECT_FLOAT_EQ(cfg.battery_crit_percent, 10.0f);
    EXPECT_EQ(cfg.fc_link_lost_timeout_ns, 3'000'000'000ULL);
    EXPECT_EQ(cfg.fc_link_rtl_timeout_ns, 15'000'000'000ULL);
    EXPECT_EQ(cfg.loiter_escalation_timeout_ns, 30'000'000'000ULL);
}

// ═══════════════════════════════════════════════════════════
// Phase 3: Three-tier battery escalation
// ═══════════════════════════════════════════════════════════

TEST(FaultManagerTest, BatteryWarnTierTriggersWarnOnly) {
    // Battery between warn (30%) and rtl (20%) → WARN, not RTL
    FaultManager mgr(default_cfg());
    auto         health  = make_healthy();
    auto         fc      = make_fc_ok();
    fc.battery_remaining = 25.0f;  // between 30% warn and 20% rtl
    uint64_t now         = 1'000 * S;

    auto result = mgr.evaluate(health, fc, now - 10 * MS, now);

    EXPECT_EQ(result.recommended_action, FaultAction::WARN);
    EXPECT_TRUE(result.active_faults & FAULT_BATTERY_LOW);
    EXPECT_FALSE(result.active_faults & FAULT_BATTERY_CRITICAL);
}

TEST(FaultManagerTest, BatteryAboveWarnNoFault) {
    // Battery above warn (30%) → no battery fault
    FaultManager mgr(default_cfg());
    auto         health  = make_healthy();
    auto         fc      = make_fc_ok();
    fc.battery_remaining = 50.0f;
    uint64_t now         = 1'000 * S;

    auto result = mgr.evaluate(health, fc, now - 10 * MS, now);

    EXPECT_EQ(result.recommended_action, FaultAction::NONE);
    EXPECT_FALSE(result.active_faults & FAULT_BATTERY_LOW);
    EXPECT_FALSE(result.active_faults & FAULT_BATTERY_CRITICAL);
}

// ═══════════════════════════════════════════════════════════
// Phase 3: FC link-loss RTL contingency
// ═══════════════════════════════════════════════════════════

TEST(FaultManagerTest, FCLinkLostLoiterThenRTL) {
    // FC disconnected for 4s → LOITER (above 3s)
    // FC disconnected for 16s → RTL (above 15s contingency)
    FaultManager mgr(default_cfg());
    auto         health = make_healthy();
    auto         fc     = make_fc_ok();
    fc.connected        = false;
    fc.timestamp_ns     = 1'000 * S;                // last seen at t=1000s
    uint64_t now_loiter = fc.timestamp_ns + 4 * S;  // 4s after disconnect

    auto r1 = mgr.evaluate(health, fc, now_loiter - 10 * MS, now_loiter);
    EXPECT_EQ(r1.recommended_action, FaultAction::LOITER);
    EXPECT_TRUE(r1.active_faults & FAULT_FC_LINK_LOST);

    // Now 16s after disconnect → should escalate to RTL
    uint64_t now_rtl = fc.timestamp_ns + 16 * S;
    auto     r2      = mgr.evaluate(health, fc, now_rtl - 10 * MS, now_rtl);
    EXPECT_EQ(r2.recommended_action, FaultAction::RTL);
    EXPECT_TRUE(r2.active_faults & FAULT_FC_LINK_LOST);
}

TEST(FaultManagerTest, FCLinkLostBelowRTLTimeoutLoiters) {
    // FC disconnected for 10s → should still LOITER (below 15s contingency)
    FaultManager mgr(default_cfg());
    auto         health = make_healthy();
    auto         fc     = make_fc_ok();
    fc.connected        = false;
    fc.timestamp_ns     = 1'000 * S;
    uint64_t now        = fc.timestamp_ns + 10 * S;

    auto result = mgr.evaluate(health, fc, now - 10 * MS, now);
    EXPECT_EQ(result.recommended_action, FaultAction::LOITER);
}

// ═══════════════════════════════════════════════════════════
// Phase 3: Geofence breach
// ═══════════════════════════════════════════════════════════

TEST(FaultManagerTest, GeofenceBreachTriggersRTL) {
    FaultManager mgr(default_cfg());
    mgr.set_geofence_violation(true);

    auto     health = make_healthy();
    auto     fc     = make_fc_ok();
    uint64_t now    = 1'000 * S;

    auto result = mgr.evaluate(health, fc, now - 10 * MS, now);

    EXPECT_EQ(result.recommended_action, FaultAction::RTL);
    EXPECT_TRUE(result.active_faults & FAULT_GEOFENCE_BREACH);
}

TEST(FaultManagerTest, GeofenceNoViolationNoFault) {
    FaultManager mgr(default_cfg());
    mgr.set_geofence_violation(false);

    auto     health = make_healthy();
    auto     fc     = make_fc_ok();
    uint64_t now    = 1'000 * S;

    auto result = mgr.evaluate(health, fc, now - 10 * MS, now);

    EXPECT_EQ(result.recommended_action, FaultAction::NONE);
    EXPECT_FALSE(result.active_faults & FAULT_GEOFENCE_BREACH);
}

TEST(FaultManagerTest, GeofenceViolationClearedAfterReset) {
    FaultManager mgr(default_cfg());
    mgr.set_geofence_violation(true);

    auto     health = make_healthy();
    auto     fc     = make_fc_ok();
    uint64_t now    = 1'000 * S;

    auto r1 = mgr.evaluate(health, fc, now - 10 * MS, now);
    EXPECT_TRUE(r1.active_faults & FAULT_GEOFENCE_BREACH);

    // reset() alone should clear the geofence flag — no explicit
    // set_geofence_violation(false) needed.
    mgr.reset();

    auto r2 = mgr.evaluate(health, fc, now - 10 * MS, now + 1 * S);
    EXPECT_FALSE(r2.active_faults & FAULT_GEOFENCE_BREACH);
}

// ═══════════════════════════════════════════════════════════
// VIO health fault detection (Issue #169 Phase A)
// ═══════════════════════════════════════════════════════════

TEST(FaultManagerTest, VIODegradedTriggersLoiter) {
    FaultManager mgr(default_cfg());
    auto         health = make_healthy();
    auto         fc     = make_fc_ok();
    uint64_t     now    = 1'000 * S;

    // Debounce: need 3 consecutive degraded readings before fault fires
    FaultState result;
    for (int i = 0; i < 3; ++i) {
        result = mgr.evaluate(health, fc, now - 10 * MS, now + i * MS, /*pose_quality=*/1);
    }

    EXPECT_EQ(result.recommended_action, FaultAction::LOITER);
    EXPECT_TRUE(result.active_faults & FAULT_VIO_DEGRADED);
    EXPECT_FALSE(result.active_faults & FAULT_VIO_LOST);
}

TEST(FaultManagerTest, VIOLostTriggersRTL) {
    FaultManager mgr(default_cfg());
    auto         health = make_healthy();
    auto         fc     = make_fc_ok();
    uint64_t     now    = 1'000 * S;

    // Debounce: need 3 consecutive lost readings before fault fires
    FaultState result;
    for (int i = 0; i < 3; ++i) {
        result = mgr.evaluate(health, fc, now - 10 * MS, now + i * MS, /*pose_quality=*/0);
    }

    EXPECT_EQ(result.recommended_action, FaultAction::RTL);
    EXPECT_TRUE(result.active_faults & FAULT_VIO_LOST);
}

TEST(FaultManagerTest, VIONominalNoFault) {
    FaultManager mgr(default_cfg());
    auto         health = make_healthy();
    auto         fc     = make_fc_ok();
    uint64_t     now    = 1'000 * S;

    auto result = mgr.evaluate(health, fc, now - 10 * MS, now, /*pose_quality=*/2);

    EXPECT_EQ(result.recommended_action, FaultAction::NONE);
    EXPECT_FALSE(result.active_faults & FAULT_VIO_DEGRADED);
    EXPECT_FALSE(result.active_faults & FAULT_VIO_LOST);
}

TEST(FaultManagerTest, VIOExcellentNoFault) {
    FaultManager mgr(default_cfg());
    auto         health = make_healthy();
    auto         fc     = make_fc_ok();
    uint64_t     now    = 1'000 * S;

    auto result = mgr.evaluate(health, fc, now - 10 * MS, now, /*pose_quality=*/3);

    EXPECT_EQ(result.recommended_action, FaultAction::NONE);
    EXPECT_FALSE(result.active_faults & FAULT_VIO_DEGRADED);
    EXPECT_FALSE(result.active_faults & FAULT_VIO_LOST);
}

TEST(FaultManagerTest, VIODegradedRecoveryStaysEscalated) {
    FaultManager mgr(default_cfg());
    auto         health = make_healthy();
    auto         fc     = make_fc_ok();
    uint64_t     now    = 1'000 * S;

    // Debounce: 3 consecutive degraded readings → LOITER
    FaultState r1;
    for (int i = 0; i < 3; ++i) {
        r1 = mgr.evaluate(health, fc, now - 10 * MS, now + i * MS, /*pose_quality=*/1);
    }
    EXPECT_EQ(r1.recommended_action, FaultAction::LOITER);

    // VIO recovers to NOMINAL — escalation-only means LOITER persists
    auto r2 = mgr.evaluate(health, fc, now - 10 * MS, now + 1 * S, /*pose_quality=*/2);
    EXPECT_EQ(r2.recommended_action, FaultAction::LOITER);
    // VIO fault bit should be CLEARED (no active VIO fault)
    EXPECT_FALSE(r2.active_faults & FAULT_VIO_DEGRADED);
}

TEST(FaultManagerTest, VIOLostPlusBatteryCritHighestWins) {
    FaultManager mgr(default_cfg());
    auto         health  = make_healthy();
    auto         fc      = make_fc_ok();
    fc.battery_remaining = 5.0f;  // critical
    uint64_t now         = 1'000 * S;

    // Debounce: 3 consecutive lost readings before VIO fault fires
    FaultState result;
    for (int i = 0; i < 3; ++i) {
        result = mgr.evaluate(health, fc, now - 10 * MS, now + i * MS, /*pose_quality=*/0);
    }

    // EMERGENCY_LAND (battery critical) > RTL (VIO lost)
    EXPECT_EQ(result.recommended_action, FaultAction::EMERGENCY_LAND);
    EXPECT_TRUE(result.active_faults & FAULT_VIO_LOST);
    EXPECT_TRUE(result.active_faults & FAULT_BATTERY_CRITICAL);
}

TEST(FaultManagerTest, VIODefaultQualityNoFault) {
    FaultManager mgr(default_cfg());
    auto         health = make_healthy();
    auto         fc     = make_fc_ok();
    uint64_t     now    = 1'000 * S;

    // Call without pose_quality parameter — uses default=2 (good)
    auto result = mgr.evaluate(health, fc, now - 10 * MS, now);

    EXPECT_EQ(result.recommended_action, FaultAction::NONE);
    EXPECT_FALSE(result.active_faults & FAULT_VIO_DEGRADED);
    EXPECT_FALSE(result.active_faults & FAULT_VIO_LOST);
}

TEST(FaultManagerTest, VIODebouncePreventsSingleGlitch) {
    FaultManager mgr(default_cfg());
    auto         health = make_healthy();
    auto         fc     = make_fc_ok();
    uint64_t     now    = 1'000 * S;

    // Single bad reading should NOT trigger fault (debounce = 3)
    auto r1 = mgr.evaluate(health, fc, now - 10 * MS, now, /*pose_quality=*/0);
    EXPECT_EQ(r1.recommended_action, FaultAction::NONE);
    EXPECT_FALSE(r1.active_faults & FAULT_VIO_LOST);

    // Two bad readings — still below debounce threshold
    auto r2 = mgr.evaluate(health, fc, now - 10 * MS, now + 1 * MS, /*pose_quality=*/0);
    EXPECT_EQ(r2.recommended_action, FaultAction::NONE);
    EXPECT_FALSE(r2.active_faults & FAULT_VIO_LOST);

    // Third consecutive bad reading — now it fires
    auto r3 = mgr.evaluate(health, fc, now - 10 * MS, now + 2 * MS, /*pose_quality=*/0);
    EXPECT_EQ(r3.recommended_action, FaultAction::RTL);
    EXPECT_TRUE(r3.active_faults & FAULT_VIO_LOST);
}

TEST(FaultManagerTest, VIODebounceResetsOnGoodReading) {
    FaultManager mgr(default_cfg());
    auto         health = make_healthy();
    auto         fc     = make_fc_ok();
    uint64_t     now    = 1'000 * S;

    // Two bad readings (below threshold — no fault yet)
    auto r1 = mgr.evaluate(health, fc, now - 10 * MS, now, /*pose_quality=*/0);
    EXPECT_FALSE(r1.active_faults & FAULT_VIO_LOST);
    auto r2 = mgr.evaluate(health, fc, now - 10 * MS, now + 1 * MS, /*pose_quality=*/0);
    EXPECT_FALSE(r2.active_faults & FAULT_VIO_LOST);

    // Good reading resets counter — no fault
    auto r3 = mgr.evaluate(health, fc, now - 10 * MS, now + 2 * MS, /*pose_quality=*/2);
    EXPECT_EQ(r3.recommended_action, FaultAction::NONE);

    // Two more bad readings — counter restarted, still below threshold
    auto r4 = mgr.evaluate(health, fc, now - 10 * MS, now + 3 * MS, /*pose_quality=*/0);
    EXPECT_FALSE(r4.active_faults & FAULT_VIO_LOST);
    auto r5 = mgr.evaluate(health, fc, now - 10 * MS, now + 4 * MS, /*pose_quality=*/0);
    EXPECT_EQ(r5.recommended_action, FaultAction::NONE);
    EXPECT_FALSE(r5.active_faults & FAULT_VIO_LOST);
}

TEST(FaultManagerTest, VIOQualityIgnoredBeforeFirstPose) {
    FaultManager mgr(default_cfg());
    auto         health = make_healthy();
    auto         fc     = make_fc_ok();

    // pose_timestamp_ns == 0 means no pose received yet.
    // Even with pose_quality == 0 (lost), VIO faults should NOT fire.
    auto result = mgr.evaluate(health, fc, /*pose_timestamp_ns=*/0, /*now_ns=*/1'000 * S,
                               /*pose_quality=*/0);

    EXPECT_EQ(result.recommended_action, FaultAction::NONE);
    EXPECT_FALSE(result.active_faults & FAULT_VIO_LOST);
    EXPECT_FALSE(result.active_faults & FAULT_VIO_DEGRADED);
}

// ═══════════════════════════════════════════════════════════
// Issue #718 — set_preflight_timeout() + FAULT_FC_PREFLIGHT_TIMEOUT
// ═══════════════════════════════════════════════════════════

TEST(FaultManagerTest, PreflightTimeoutRaisesFaultBitAndWarnAction) {
    FaultManager mgr(default_cfg());
    auto         health = make_healthy();
    auto         fc     = make_fc_ok();
    uint64_t     now    = 1'000 * S + 100 * MS;

    // No event set — no fault.
    auto r1 = mgr.evaluate(health, fc, now - 50 * MS, now);
    EXPECT_FALSE(r1.active_faults & FAULT_FC_PREFLIGHT_TIMEOUT);

    // Set the event — fault bit raised, action escalates to WARN.
    // (WARN is cosmetic for GCS: planner has already DISARMed + FSM → IDLE.)
    mgr.set_preflight_timeout(true);
    auto r2 = mgr.evaluate(health, fc, now - 50 * MS, now + 1 * MS);
    EXPECT_TRUE(r2.active_faults & FAULT_FC_PREFLIGHT_TIMEOUT)
        << "set_preflight_timeout(true) did not propagate to FAULT_FC_PREFLIGHT_TIMEOUT";
    EXPECT_EQ(r2.recommended_action, FaultAction::WARN)
        << "Expected WARN action (cosmetic — drone is already on the ground)";
}

// PR #775 review fix (fault-recovery + test-quality + api-contract P1):
// set_preflight_timeout is now a one-way LATCH.  Once raised, the bit
// persists in active_faults across subsequent evaluate() calls until
// reset().  This ensures GCS polling at 500 ms–1 s reliably observes
// the FAULT_FC_PREFLIGHT_TIMEOUT bit despite the planner ticking at
// 10 Hz.  Pre-fix: bit visible for exactly ONE tick then cleared by
// the next `set_preflight_timeout(false)` call from main.cpp's
// `set_preflight_timeout(consume_event())` pattern.
TEST(FaultManagerTest, PreflightTimeoutLatchPersistsAcrossEvaluatesUntilReset) {
    FaultManager mgr(default_cfg());
    auto         health = make_healthy();
    auto         fc     = make_fc_ok();
    uint64_t     now    = 1'000 * S + 100 * MS;

    mgr.set_preflight_timeout(true);
    auto r1 = mgr.evaluate(health, fc, now - 50 * MS, now);
    EXPECT_TRUE(r1.active_faults & FAULT_FC_PREFLIGHT_TIMEOUT);
    EXPECT_EQ(r1.recommended_action, FaultAction::WARN);

    // Simulate the production calling pattern: main.cpp calls
    // `set_preflight_timeout(consume_event())` every tick.  After the
    // one-shot consume_event() returns true once, it returns false on
    // every subsequent tick.  The latch MUST ignore the false so the
    // flag stays raised — GCS keeps seeing the bit.
    mgr.set_preflight_timeout(false);
    auto r2 = mgr.evaluate(health, fc, now - 50 * MS, now + 1 * MS);
    EXPECT_TRUE(r2.active_faults & FAULT_FC_PREFLIGHT_TIMEOUT)
        << "FAULT_FC_PREFLIGHT_TIMEOUT dropped from active_faults after "
           "set_preflight_timeout(false) — the latch is not OR-style. GCS "
           "polling at 500 ms–1 s will miss the fault bit (one-tick-"
           "visibility bug from PR #775 review).";
    EXPECT_EQ(r2.recommended_action, FaultAction::WARN);

    // Reset clears the high-water mark (e.g. after landing / new mission).
    mgr.reset();
    auto r3 = mgr.evaluate(health, fc, now - 50 * MS, now + 2 * MS);
    EXPECT_EQ(r3.recommended_action, FaultAction::NONE);
}

// ═══════════════════════════════════════════════════════════
// Issues #718 / #765 — set_planner_stall() + FAULT_PLANNER_STALL
// ═══════════════════════════════════════════════════════════

TEST(FaultManagerTest, PlannerStallRaisesFaultBitAndEscalatesToLoiter) {
    FaultManager mgr(default_cfg());
    auto         health = make_healthy();
    auto         fc     = make_fc_ok();
    uint64_t     now    = 1'000 * S + 100 * MS;

    // No stall event — nominal.
    auto r1 = mgr.evaluate(health, fc, now - 50 * MS, now);
    EXPECT_FALSE(r1.active_faults & FAULT_PLANNER_STALL);

    // Set the stall event — fault bit + LOITER action (NEVER disarm in air).
    mgr.set_planner_stall(true);
    auto r2 = mgr.evaluate(health, fc, now - 50 * MS, now + 1 * MS);
    EXPECT_TRUE(r2.active_faults & FAULT_PLANNER_STALL)
        << "set_planner_stall(true) did not propagate to FAULT_PLANNER_STALL";
    EXPECT_EQ(r2.recommended_action, FaultAction::LOITER)
        << "Expected LOITER action — asymmetric pre-condition rule (vehicle "
           "is in the air; disarm would mean falling out of the sky)";
}

TEST(FaultManagerTest, PlannerStallAndPreflightTimeoutCoexist) {
    // Both events simultaneously — should raise BOTH fault bits, and the
    // recommended action should be the HIGHER of WARN (preflight) and
    // LOITER (planner stall) = LOITER per the escalation-only policy.
    FaultManager mgr(default_cfg());
    auto         health = make_healthy();
    auto         fc     = make_fc_ok();
    uint64_t     now    = 1'000 * S + 100 * MS;

    mgr.set_preflight_timeout(true);
    mgr.set_planner_stall(true);

    auto result = mgr.evaluate(health, fc, now - 50 * MS, now);
    EXPECT_TRUE(result.active_faults & FAULT_FC_PREFLIGHT_TIMEOUT);
    EXPECT_TRUE(result.active_faults & FAULT_PLANNER_STALL);
    EXPECT_EQ(result.recommended_action, FaultAction::LOITER)
        << "Both faults raised, expected LOITER (higher than WARN) to win the "
           "escalation rank.";

    // reset() clears both flags.
    mgr.reset();
    auto r2 = mgr.evaluate(health, fc, now - 50 * MS, now + 1 * MS);
    EXPECT_FALSE(r2.active_faults & FAULT_FC_PREFLIGHT_TIMEOUT);
    EXPECT_FALSE(r2.active_faults & FAULT_PLANNER_STALL);
}

// PR #775 review fix (test-quality P1 — production-pattern test gap):
// main.cpp calls `set_planner_stall(stall_handler.consume_event())` every
// tick.  consume_event() returns true ONCE per stuck-detection then false.
// Without the latch fix, the FAULT_PLANNER_STALL bit would drop from
// active_faults the next tick.  This test pins the latch contract for
// the planner-stall path (analog of PreflightTimeoutLatchPersistsAcrossEvaluatesUntilReset).
TEST(FaultManagerTest, PlannerStallLatchPersistsAcrossEvaluatesUntilReset) {
    FaultManager mgr(default_cfg());
    auto         health = make_healthy();
    auto         fc     = make_fc_ok();
    uint64_t     now    = 1'000 * S + 100 * MS;

    mgr.set_planner_stall(true);
    auto r1 = mgr.evaluate(health, fc, now - 50 * MS, now);
    EXPECT_TRUE(r1.active_faults & FAULT_PLANNER_STALL);
    EXPECT_EQ(r1.recommended_action, FaultAction::LOITER);

    // Production pattern: subsequent ticks call set_planner_stall(false)
    // because consume_event() is one-shot.  Latch MUST preserve the bit.
    for (int i = 0; i < 100; ++i) {
        mgr.set_planner_stall(false);
        auto rN = mgr.evaluate(health, fc, now - 50 * MS, now + (1 + i) * MS);
        ASSERT_TRUE(rN.active_faults & FAULT_PLANNER_STALL)
            << "FAULT_PLANNER_STALL lost after " << (1 + i)
            << " ticks — latch broken, GCS will miss the cause-bit identity.";
        ASSERT_EQ(rN.recommended_action, FaultAction::LOITER);
    }

    // reset() is the only path to clear the latch.
    mgr.reset();
    auto r_post = mgr.evaluate(health, fc, now - 50 * MS, now + 200 * MS);
    EXPECT_FALSE(r_post.active_faults & FAULT_PLANNER_STALL);
    EXPECT_EQ(r_post.recommended_action, FaultAction::NONE);
}

// PR #775 review fix (data-plumbing + security P2 — fault_flags_string
// registry was missing the 2 new fault bits).  Without this test, a
// future fault-bit addition can silently regress to FAULT_UNKNOWN(0xN)
// in operator logs / GCS dashboards.
TEST(FaultFlagsStringTest, NewFaultBitsHaveSymbolicNames) {
    const std::string preflight_s =
        drone::ipc::fault_flags_string(static_cast<uint32_t>(FAULT_FC_PREFLIGHT_TIMEOUT));
    EXPECT_NE(preflight_s.find("FAULT_FC_PREFLIGHT_TIMEOUT"), std::string::npos)
        << "fault_flags_string did not include FAULT_FC_PREFLIGHT_TIMEOUT — got: " << preflight_s;
    EXPECT_EQ(preflight_s.find("FAULT_UNKNOWN"), std::string::npos)
        << "fault_flags_string fell back to FAULT_UNKNOWN — kFlags[] is missing the entry.";

    const std::string stall_s =
        drone::ipc::fault_flags_string(static_cast<uint32_t>(FAULT_PLANNER_STALL));
    EXPECT_NE(stall_s.find("FAULT_PLANNER_STALL"), std::string::npos)
        << "fault_flags_string did not include FAULT_PLANNER_STALL — got: " << stall_s;
    EXPECT_EQ(stall_s.find("FAULT_UNKNOWN"), std::string::npos);

    // Both bits together — should produce a comma-separated list with
    // BOTH symbolic names (no FAULT_UNKNOWN fallback).
    const std::string both_s =
        drone::ipc::fault_flags_string(static_cast<uint32_t>(FAULT_FC_PREFLIGHT_TIMEOUT) |
                                       static_cast<uint32_t>(FAULT_PLANNER_STALL));
    EXPECT_NE(both_s.find("FAULT_FC_PREFLIGHT_TIMEOUT"), std::string::npos);
    EXPECT_NE(both_s.find("FAULT_PLANNER_STALL"), std::string::npos);
    EXPECT_EQ(both_s.find("FAULT_UNKNOWN"), std::string::npos);
}

TEST(FaultManagerTest, MissingMonitorHealthEscalatesOnlyAfterAirborneGrace) {
    FaultManager   mgr(default_cfg());
    const uint64_t start = 1'000 * S;
    const auto     fc    = make_fc_ok();

    EXPECT_EQ(mgr.evaluate({}, fc, start, start).recommended_action, FaultAction::NONE);
    auto airborne = mgr.evaluate({}, fc, start, start, 2, true);
    EXPECT_FALSE(airborne.active_faults & FAULT_SYSTEM_MONITOR_LOST);
    const auto late = start + 3 * S + 1;
    auto       lost = mgr.evaluate({}, fc, late, late, 2, true);
    EXPECT_TRUE(lost.active_faults & FAULT_SYSTEM_MONITOR_LOST);
    EXPECT_EQ(lost.recommended_action, FaultAction::LOITER);
}

TEST(FaultManagerTest, StaleMonitorHealthUsesItsLastTimestampAndIgnoresOldConditions) {
    FaultManager mgr(default_cfg());
    auto         health = make_healthy();
    const auto   fc     = make_fc_ok();
    const auto   start  = health.timestamp_ns;
    EXPECT_EQ(mgr.evaluate(health, fc, start, start, 2, true).recommended_action,
              FaultAction::NONE);

    const auto late     = start + 3 * S + 1;
    health.thermal_zone = 3;
    auto lost           = mgr.evaluate(health, fc, late, late, 2, true);
    EXPECT_TRUE(lost.active_faults & FAULT_SYSTEM_MONITOR_LOST);
    EXPECT_FALSE(lost.active_faults & FAULT_THERMAL_CRITICAL);
    EXPECT_EQ(lost.recommended_action, FaultAction::LOITER);

    health.thermal_zone = 0;
    health.timestamp_ns = late;
    auto recovered      = mgr.evaluate(health, fc, late, late, 2, true);
    EXPECT_FALSE(recovered.active_faults & FAULT_SYSTEM_MONITOR_LOST);
    EXPECT_EQ(recovered.recommended_action, FaultAction::LOITER);
}

TEST(FaultManagerTest, FreshHealthCannotBeReplacedByOutOfOrderOrFuturePayloads) {
    FaultManager mgr(default_cfg());
    auto         health = make_healthy();
    const auto   fc     = make_fc_ok();
    const auto   start  = health.timestamp_ns;
    EXPECT_EQ(mgr.evaluate(health, fc, start, start, 2, true).recommended_action,
              FaultAction::NONE);
    auto invalid         = health;
    invalid.thermal_zone = 3;
    const auto now       = start + S;
    for (const auto stamp : {start - 10 * S, start - 1, now + S}) {
        invalid.timestamp_ns = stamp;
        const auto result    = mgr.evaluate(invalid, fc, now, now, 2, true);
        EXPECT_FALSE(result.active_faults & FAULT_THERMAL_CRITICAL);
        EXPECT_FALSE(result.active_faults & FAULT_SYSTEM_MONITOR_LOST);
        EXPECT_EQ(result.recommended_action, FaultAction::NONE);
    }
}

TEST(FaultManagerTest, NeverStartedWorkerFailureBecomesPlannerVisibleUnlessOptedOut) {
    char        temporary[] = "/tmp/drone-failures-test-XXXXXX";
    const auto* path        = ::mkdtemp(temporary);
    ASSERT_NE(path, nullptr);
    struct Cleanup {
        std::filesystem::path path;
        ~Cleanup() {
            std::error_code error;
            std::filesystem::remove_all(path, error);
        }
    } scratch{path};
    const auto failed   = scratch.path / "failed";
    const auto disabled = scratch.path / "disabled";
    std::filesystem::create_directory(failed);
    std::filesystem::create_directory(disabled);
    std::ofstream(failed / "drone-perception.service").put('\n');

    FaultManager mgr(default_cfg());
    auto         health = make_healthy();
    ASSERT_EQ(health.num_processes, 0u);
    drone::monitor::apply_systemd_failures(health, failed, disabled);
    ASSERT_EQ(health.num_processes, 1u);
    EXPECT_STREQ(health.processes[0].name, "perception");
    EXPECT_FALSE(health.processes[0].alive);
    const auto now   = health.timestamp_ns;
    const auto fault = mgr.evaluate(health, make_fc_ok(), now, now);
    EXPECT_TRUE(fault.active_faults & FAULT_PERCEPTION_DEAD);
    EXPECT_EQ(fault.recommended_action, FaultAction::WARN);

    std::ofstream(disabled / "drone-perception.service").put('\n');
    auto opted_out = make_healthy();
    drone::monitor::apply_systemd_failures(opted_out, failed, disabled);
    EXPECT_EQ(opted_out.num_processes, 0u);
    mgr.reset();
    const auto later       = now + MS;
    opted_out.timestamp_ns = later;
    EXPECT_FALSE(mgr.evaluate(opted_out, make_fc_ok(), later, later).active_faults &
                 FAULT_PERCEPTION_DEAD);
}
