#pragma once

#include <chrono>
#include <cstdint>

namespace drone::comms {

inline constexpr int kDefaultTrajectoryMaxAgeMs = 1000;

enum class HeartbeatAction { None, Replay, RequestHold };

/// Tracks the command stream in the shared monotonic clock domain.
/// Only a newly forwarded trajectory renews the motion deadline.
class TrajectoryHeartbeat {
public:
    explicit TrajectoryHeartbeat(std::chrono::milliseconds max_age)
        : max_age_ns_(std::chrono::nanoseconds(max_age).count()) {}

    [[nodiscard]] bool accepts(uint64_t stamp_ns, uint64_t now_ns) const {
        return permits_motion(now_ns) && stamp_ns > last_trajectory_ns_ && stamp_ns > arm_ns_ &&
               stamp_ns <= now_ns && now_ns - stamp_ns < max_age_ns_;
    }

    void forwarded(uint64_t stamp_ns, uint64_t now_ns) {
        last_trajectory_ns_ = stamp_ns;
        last_send_ns_       = now_ns;
    }

    [[nodiscard]] HeartbeatAction tick(uint64_t now_ns) {
        if (state_ == State::Tracking && expired(now_ns)) {
            state_ = State::HoldPending;
            return HeartbeatAction::RequestHold;
        }
        if (state_ == State::HoldPending && now_ns - last_send_ns_ >= kHoldRetryNs) {
            return HeartbeatAction::RequestHold;
        }
        if (state_ == State::Tracking && last_trajectory_ns_ != 0 &&
            now_ns - last_send_ns_ >= kHeartbeatPeriodNs) {
            return HeartbeatAction::Replay;
        }
        return HeartbeatAction::None;
    }

    void replayed(uint64_t now_ns) { last_send_ns_ = now_ns; }

    void hold_attempted(bool accepted, uint64_t now_ns) {
        last_send_ns_ = now_ns;
        if (accepted) state_ = State::Holding;
    }

    [[nodiscard]] bool permits_motion(uint64_t now_ns) const {
        return state_ == State::Tracking && !expired(now_ns);
    }
    [[nodiscard]] uint64_t last_trajectory_ns() const { return last_trajectory_ns_; }

    /// Suspend trajectory forwarding for a priority flight-controller command.
    void suspend() { state_ = State::Suspended; }

    /// A successful new arm permits trajectories produced after that request.
    void armed(uint64_t arm_ns) {
        arm_ns_             = arm_ns;
        last_trajectory_ns_ = 0;
        state_              = State::Tracking;
    }

private:
    enum class State { Tracking, HoldPending, Holding, Suspended };

    [[nodiscard]] bool expired(uint64_t now_ns) const {
        return last_trajectory_ns_ != 0 && now_ns - last_trajectory_ns_ >= max_age_ns_;
    }

    // SimpleFlight needs a fresh RPC inside its 60 ms setpoint window.
    static constexpr uint64_t kHeartbeatPeriodNs = 40'000'000;
    static constexpr uint64_t kHoldRetryNs       = 250'000'000;

    uint64_t max_age_ns_;
    uint64_t arm_ns_             = 0;
    uint64_t last_trajectory_ns_ = 0;
    uint64_t last_send_ns_       = 0;
    State    state_              = State::Tracking;
};

}  // namespace drone::comms
