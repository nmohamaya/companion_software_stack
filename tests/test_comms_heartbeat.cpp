#include "comms/heartbeat_decision.h"

#include <chrono>
#include <cstdint>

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

}  // namespace
