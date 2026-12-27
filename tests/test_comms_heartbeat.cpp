#include "comms/fc_transmitter.h"
#include "hal/simulated_fc_link.h"
#include "planner/fault_manager.h"
#include "planner/gcs_command_handler.h"
#include "util/mock_clock.h"

#include <atomic>
#include <chrono>
#include <cstdint>
#include <vector>

#include <gtest/gtest.h>

namespace {

using drone::comms::HeartbeatAction;
using drone::comms::TrajectoryHeartbeat;
using namespace std::chrono_literals;

constexpr uint64_t ns(std::chrono::milliseconds time) {
    return std::chrono::nanoseconds(time).count();
}

TEST(CommsHeartbeatTest, NoMotionCacheDoesNotTriggerReplayOrHold) {
    TrajectoryHeartbeat heartbeat(1000ms);
    EXPECT_EQ(heartbeat.tick(ns(10s)), HeartbeatAction::None);
}

TEST(CommsHeartbeatTest, ReplaysUntilDeadlineThenLatchesIndependentHold) {
    TrajectoryHeartbeat heartbeat(1000ms);
    ASSERT_TRUE(heartbeat.accepts(ns(1s), ns(1s)));
    heartbeat.forwarded(ns(1s), ns(1s));

    EXPECT_EQ(heartbeat.tick(ns(1039ms)), HeartbeatAction::None);
    EXPECT_EQ(heartbeat.tick(ns(1040ms)), HeartbeatAction::Replay);
    heartbeat.replayed(ns(1040ms));
    EXPECT_EQ(heartbeat.tick(ns(1079ms)), HeartbeatAction::None);

    EXPECT_EQ(heartbeat.tick(ns(1999ms)), HeartbeatAction::Replay);
    heartbeat.replayed(ns(1999ms));
    EXPECT_FALSE(heartbeat.accepts(ns(2s), ns(2s)));
    EXPECT_EQ(heartbeat.tick(ns(2s)), HeartbeatAction::RequestHold);
    heartbeat.hold_attempted(true, ns(2s));
    EXPECT_EQ(heartbeat.tick(ns(3s)), HeartbeatAction::None);
    EXPECT_FALSE(heartbeat.accepts(ns(3s), ns(3s)));
    EXPECT_FALSE(heartbeat.permits_motion(ns(3s)));
}

TEST(CommsHeartbeatTest, ChecksProducerTimestampAndRejectsFutureAndDuplicatePackets) {
    TrajectoryHeartbeat heartbeat(500ms);
    EXPECT_FALSE(heartbeat.accepts(ns(500ms), ns(1s)));
    EXPECT_FALSE(heartbeat.accepts(ns(1001ms), ns(1s)));
    ASSERT_TRUE(heartbeat.accepts(ns(501ms), ns(1s)));
    heartbeat.forwarded(ns(501ms), ns(1s));

    EXPECT_FALSE(heartbeat.accepts(ns(501ms), ns(1s)));
    EXPECT_EQ(heartbeat.tick(ns(1001ms)), HeartbeatAction::RequestHold);
}

TEST(CommsHeartbeatTest, OnlyNewForwardedCommandsRenewTheDeadline) {
    TrajectoryHeartbeat heartbeat(500ms);
    heartbeat.forwarded(ns(1s), ns(1s));
    ASSERT_TRUE(heartbeat.accepts(ns(1400ms), ns(1450ms)));
    heartbeat.forwarded(ns(1400ms), ns(1450ms));
    EXPECT_EQ(heartbeat.tick(ns(1899ms)), HeartbeatAction::Replay);
    EXPECT_EQ(heartbeat.tick(ns(1900ms)), HeartbeatAction::RequestHold);
}

TEST(CommsHeartbeatTest, RetriesRejectedHoldWithoutResumingMotion) {
    TrajectoryHeartbeat heartbeat(1000ms);
    heartbeat.forwarded(ns(1s), ns(1s));
    ASSERT_EQ(heartbeat.tick(ns(2s)), HeartbeatAction::RequestHold);
    heartbeat.hold_attempted(false, ns(2s));

    EXPECT_FALSE(heartbeat.accepts(ns(2200ms), ns(2200ms)));
    EXPECT_EQ(heartbeat.tick(ns(2249ms)), HeartbeatAction::None);
    EXPECT_EQ(heartbeat.tick(ns(2250ms)), HeartbeatAction::RequestHold);
    heartbeat.hold_attempted(true, ns(2250ms));
    EXPECT_EQ(heartbeat.tick(ns(3s)), HeartbeatAction::None);
}

TEST(CommsHeartbeatTest, LandingCancelsPendingHoldAndRearmRequiresNewSetpoint) {
    TrajectoryHeartbeat heartbeat(1000ms);
    heartbeat.forwarded(ns(1s), ns(1s));
    ASSERT_EQ(heartbeat.tick(ns(2s)), HeartbeatAction::RequestHold);
    heartbeat.hold_attempted(false, ns(2s));
    heartbeat.suspend();
    EXPECT_EQ(heartbeat.tick(ns(3s)), HeartbeatAction::None);
    EXPECT_FALSE(heartbeat.accepts(ns(3s), ns(3s)));

    heartbeat.armed(ns(3s));
    EXPECT_EQ(heartbeat.tick(ns(3025ms)), HeartbeatAction::None);
    EXPECT_FALSE(heartbeat.accepts(ns(3s), ns(3025ms)));
    EXPECT_TRUE(heartbeat.accepts(ns(3001ms), ns(3025ms)));
}

class RecordingFCLink : public drone::hal::SimulatedFCLink {
public:
    drone::hal::FCState receive_state() override {
        auto state = SimulatedFCLink::receive_state();
        if (native_rtl) state.flight_mode = drone::ipc::kFCModeRtl;
        return state;
    }

    bool send_takeoff(float) override {
        ++takeoff_calls;
        return accept_takeoff;
    }

    bool send_trajectory(float vx, float, float, float) override {
        velocities.push_back(vx);
        return true;
    }

    bool send_mode(uint8_t mode) override {
        modes.push_back(mode);
        if (reject_next_mode) {
            reject_next_mode = false;
            return false;
        }
        return true;
    }

    std::vector<float>   velocities;
    std::vector<uint8_t> modes;
    bool                 reject_next_mode = false;
    bool                 accept_takeoff   = true;
    bool                 native_rtl       = false;
    int                  takeoff_calls    = 0;
};

drone::ipc::FCCommand command_at(drone::ipc::FCCommandType type, uint64_t sequence,
                                 uint64_t stamp) {
    drone::ipc::FCCommand command{};
    command.command      = type;
    command.sequence_id  = sequence;
    command.timestamp_ns = stamp;
    command.valid        = true;
    return command;
}

drone::ipc::TrajectoryCmd motion_at(uint64_t stamp) {
    drone::ipc::TrajectoryCmd trajectory{};
    trajectory.velocity_x   = 3.0f;
    trajectory.timestamp_ns = stamp;
    trajectory.valid        = true;
    return trajectory;
}

class FCTransmitterTest : public ::testing::Test {
protected:
    drone::util::ScopedMockClock clock{ns(1s)};
    RecordingFCLink              fc;
    std::atomic<uint64_t>        hold_since_ns{0};
    drone::comms::FCTransmitter  transmitter{fc, 1000ms, hold_since_ns};

    void check_rejected_mode(drone::ipc::FCCommandType type, uint8_t mode) {
        transmitter.tick({}, motion_at(ns(1s)));
        fc.reject_next_mode = true;
        clock.mock().advance_ms(50);
        transmitter.tick(command_at(type, 1, ns(1050ms)), {});
        EXPECT_EQ(fc.velocities, std::vector<float>{3.0f});
        EXPECT_EQ(fc.modes, std::vector<uint8_t>{mode});

        clock.mock().advance_ms(100);
        transmitter.tick({}, motion_at(ns(1150ms)));
        EXPECT_EQ(fc.velocities, std::vector<float>{3.0f});
        EXPECT_EQ(fc.modes, std::vector<uint8_t>{mode});

        clock.mock().advance_ms(150);
        transmitter.tick({}, {});
        EXPECT_EQ(fc.modes, (std::vector<uint8_t>{mode, mode}));
        EXPECT_EQ(fc.velocities, std::vector<float>{3.0f});
    }

    void check_restarted_planner(drone::ipc::FCCommandType type, uint8_t mode) {
        using drone::ipc::FCCommandType;
        transmitter.tick(command_at(FCCommandType::ARM, 100, ns(1s)), {});
        clock.mock().advance_ms(50);
        transmitter.tick(command_at(FCCommandType::TAKEOFF, 101, ns(1050ms)),
                         motion_at(ns(1050ms)));
        clock.mock().advance_ms(1000);
        transmitter.tick({}, {});
        ASSERT_EQ(fc.modes, std::vector<uint8_t>{0});

        clock.mock().advance_ms(50);
        transmitter.tick(command_at(type, 1, ns(2100ms)), {});
        transmitter.tick(command_at(FCCommandType::RTL, 102, ns(1100ms)), {});
        EXPECT_EQ(fc.modes, (std::vector<uint8_t>{0, mode}));
    }
};

TEST_F(FCTransmitterTest, RejectedLandRemovesMotionEvenWithoutStopPacket) {
    check_rejected_mode(drone::ipc::FCCommandType::LAND, 2);
}

TEST_F(FCTransmitterTest, RejectedRtlRemovesMotionEvenWithoutStopPacket) {
    check_rejected_mode(drone::ipc::FCCommandType::RTL, 3);
}

TEST_F(FCTransmitterTest, FreshLandFromRestartedPlannerSupersedesHold) {
    check_restarted_planner(drone::ipc::FCCommandType::LAND, 2);
}

TEST_F(FCTransmitterTest, FreshRtlFromRestartedPlannerSupersedesHold) {
    check_restarted_planner(drone::ipc::FCCommandType::RTL, 3);
}

TEST_F(FCTransmitterTest, RejectsExpiredDuplicateAndFutureCommands) {
    using drone::ipc::FCCommandType;
    clock.mock().advance_ms(5000);
    transmitter.tick(command_at(FCCommandType::LAND, 1, ns(1s)), {});
    transmitter.tick(command_at(FCCommandType::LAND, 1, ns(6001ms)), {});
    EXPECT_TRUE(fc.modes.empty());

    const auto fresh = command_at(FCCommandType::LAND, 1, ns(6s));
    transmitter.tick(fresh, {});
    transmitter.tick(fresh, {});
    EXPECT_EQ(fc.modes, std::vector<uint8_t>{2});
}

TEST_F(FCTransmitterTest, ReportsTakeoffOutcomeForTheOriginalCommandOnce) {
    using drone::ipc::FCCommandType;
    using drone::ipc::TakeoffOutcome;
    const auto command = command_at(FCCommandType::TAKEOFF, 42, ns(1s));
    fc.accept_takeoff  = false;
    const auto failed  = transmitter.tick(command, {});
    ASSERT_TRUE(failed);
    EXPECT_EQ(failed->command_timestamp_ns, command.timestamp_ns);
    EXPECT_EQ(failed->command_sequence_id, command.sequence_id);
    EXPECT_EQ(failed->outcome, TakeoffOutcome::SEND_FAILED);
    EXPECT_FALSE(transmitter.tick(command, {}));
    EXPECT_EQ(fc.takeoff_calls, 1);

    fc.accept_takeoff = true;
    clock.mock().advance_ms(50);
    const auto accepted = transmitter.tick(command_at(FCCommandType::TAKEOFF, 43, ns(1050ms)), {});
    ASSERT_TRUE(accepted);
    EXPECT_EQ(accepted->outcome, TakeoffOutcome::ACCEPTED);
    EXPECT_EQ(fc.takeoff_calls, 2);
}

TEST_F(FCTransmitterTest, RecoveryHoldRetriesWithoutMotionAndCannotReplaceLanding) {
    using drone::ipc::FCCommandType;
    using drone::ipc::TakeoffOutcome;
    fc.reject_next_mode = true;
    transmitter.tick(command_at(FCCommandType::HOLD, 1, ns(1s)), motion_at(ns(1s)));
    EXPECT_EQ(fc.modes, std::vector<uint8_t>{0});
    EXPECT_TRUE(fc.velocities.empty());

    clock.mock().advance_ms(250);
    const auto blocked = transmitter.tick(command_at(FCCommandType::TAKEOFF, 2, ns(1250ms)), {});
    ASSERT_TRUE(blocked);
    EXPECT_EQ(blocked->outcome, TakeoffOutcome::MOTION_BLOCKED);
    EXPECT_EQ(fc.takeoff_calls, 0);
    EXPECT_EQ(fc.modes, (std::vector<uint8_t>{0, 0}));
    clock.mock().advance_ms(250);
    transmitter.tick(command_at(FCCommandType::HOLD, 3, ns(1500ms)), {});
    EXPECT_EQ(fc.modes, (std::vector<uint8_t>{0, 0}));

    clock.mock().advance_ms(250);
    transmitter.tick(command_at(FCCommandType::LAND, 4, ns(1750ms)), {});
    clock.mock().advance_ms(250);
    transmitter.tick(command_at(FCCommandType::HOLD, 5, ns(2s)), motion_at(ns(2s)));
    EXPECT_EQ(fc.modes, (std::vector<uint8_t>{0, 0, 2}));
    EXPECT_TRUE(fc.velocities.empty());
}

TEST_F(FCTransmitterTest, ShortStallLatchesHoldAndStartsPlannerEscalation) {
    transmitter.tick({}, motion_at(ns(1s)));
    clock.mock().advance_ms(1460);
    transmitter.tick({}, motion_at(ns(2450ms)));
    EXPECT_EQ(fc.velocities, std::vector<float>{3.0f});
    ASSERT_EQ(fc.modes, std::vector<uint8_t>{0});
    ASSERT_EQ(hold_since_ns.load(), ns(2460ms));

    drone::planner::SharedFlightState      flight;
    const drone::ipc::TrajectoryHoldStatus status{ns(2460ms), hold_since_ns.load()};
    flight.observe_trajectory_hold(status, ns(2460ms), true);
    ASSERT_TRUE(flight.trajectory_hold_active);

    drone::planner::FaultConfig config;
    config.loiter_escalation_timeout_ns = ns(30s);
    drone::planner::FaultManager faults(config);
    faults.set_planner_stall(flight.trajectory_hold_active);
    drone::ipc::FCState fc_state{};
    fc_state.armed             = true;
    fc_state.connected         = true;
    fc_state.battery_remaining = 100.0f;
    fc_state.timestamp_ns      = ns(2460ms);
    const auto hold            = faults.evaluate({}, fc_state, ns(2460ms), ns(2460ms));
    EXPECT_EQ(hold.recommended_action, drone::ipc::FaultAction::LOITER);
    EXPECT_NE(hold.active_faults & drone::ipc::FaultType::FAULT_PLANNER_STALL, 0u);

    const uint64_t after_timeout = ns(32461ms);
    fc_state.timestamp_ns        = after_timeout;
    const auto rtl               = faults.evaluate({}, fc_state, after_timeout, after_timeout);
    EXPECT_EQ(rtl.recommended_action, drone::ipc::FaultAction::RTL);
}

TEST_F(FCTransmitterTest, RecoveryHoldPreservesNativeRtlAndAllowsOperatorLand) {
    using drone::ipc::FCCommandType;
    fc.native_rtl = true;
    transmitter.tick(command_at(FCCommandType::HOLD, 1, ns(1s)), motion_at(ns(1s)));
    EXPECT_TRUE(fc.modes.empty());
    EXPECT_TRUE(fc.velocities.empty());

    clock.mock().advance_ms(250);
    transmitter.tick(command_at(FCCommandType::LAND, 2, ns(1250ms)), {});
    EXPECT_EQ(fc.modes, std::vector<uint8_t>{2});
}

TEST_F(FCTransmitterTest, NativeRtlBetweenHoldAttemptsCancelsTheRetry) {
    using drone::ipc::FCCommandType;
    fc.reject_next_mode = true;
    transmitter.tick(command_at(FCCommandType::HOLD, 1, ns(1s)), {});
    ASSERT_EQ(fc.modes, std::vector<uint8_t>{0});

    fc.native_rtl = true;
    clock.mock().advance_ms(250);
    transmitter.tick({}, motion_at(ns(1250ms)));
    clock.mock().advance_ms(250);
    transmitter.tick(command_at(FCCommandType::HOLD, 2, ns(1500ms)), {});
    EXPECT_EQ(fc.modes, std::vector<uint8_t>{0});
    EXPECT_TRUE(fc.velocities.empty());
}

TEST_F(FCTransmitterTest, NativeRtlBlocksEvenAFreshSetpoint) {
    fc.native_rtl = true;
    transmitter.tick({}, motion_at(ns(1s)));
    EXPECT_TRUE(fc.velocities.empty());
    EXPECT_TRUE(fc.modes.empty());
}

}  // namespace
