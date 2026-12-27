#pragma once

#include "comms/heartbeat_decision.h"
#include "hal/ifc_link.h"
#include "ipc/ipc_types.h"
#include "util/correlation.h"
#include "util/iclock.h"
#include "util/ilogger.h"

#include <atomic>
#include <chrono>
#include <cstdint>
#include <optional>

namespace drone::comms {

/// Owns the cached trajectory, command ordering and safety-mode retries.
class FCTransmitter {
public:
    FCTransmitter(hal::IFCLink& fc, std::chrono::milliseconds trajectory_max_age,
                  std::atomic<uint64_t>& hold_since_ns)
        : fc_(fc), heartbeat_(trajectory_max_age), hold_since_ns_(hold_since_ns) {}

    std::optional<ipc::TakeoffResult> tick(const ipc::FCCommand&     command,
                                           const ipc::TrajectoryCmd& trajectory) {
        std::optional<ipc::TakeoffResult> takeoff;
        auto                              now = util::get_clock().now_ns();
        if (accepts_command(command, now)) {
            takeoff = handle_command(command, now);
            now     = util::get_clock().now_ns();
        }
        if (safety_mode_ && !mode_accepted_ && now >= next_mode_attempt_ns_ &&
            (*safety_mode_ != kHoldMode || !preserve_fc_return())) {
            mode_accepted_ = fc_.send_mode(*safety_mode_);
            if (!mode_accepted_) log_mode_failure();
            now                   = util::get_clock().now_ns();
            next_mode_attempt_ns_ = now + kModeRetryNs;
        }

        if (trajectory.valid && trajectory.validate() &&
            heartbeat_.accepts(trajectory.timestamp_ns, now)) {
            const bool sent = send_trajectory(trajectory);
            now             = util::get_clock().now_ns();
            if (sent) {
                last_trajectory_ = trajectory;
                heartbeat_.forwarded(trajectory.timestamp_ns, now);
            }
        }

        switch (heartbeat_.tick(now)) {
            case HeartbeatAction::None: break;
            case HeartbeatAction::Replay:
                if (send_trajectory(last_trajectory_)) {
                    heartbeat_.replayed(util::get_clock().now_ns());
                }
                break;
            case HeartbeatAction::RequestHold: request_hold(now); break;
        }
        return takeoff;
    }

private:
    static constexpr uint8_t  kHoldMode        = 0;
    static constexpr uint8_t  kGuidedMode      = 1;
    static constexpr uint8_t  kLandMode        = 2;
    static constexpr uint8_t  kRtlMode         = ipc::kFCModeRtl;
    static constexpr uint64_t kMaxCommandAgeNs = 5'000'000'000;
    static constexpr uint64_t kModeRetryNs     = 250'000'000;

    [[nodiscard]] bool accepts_command(const ipc::FCCommand& command, uint64_t now) const {
        if (!command.valid || !command.validate() || command.timestamp_ns == 0 ||
            command.timestamp_ns > now || now - command.timestamp_ns >= kMaxCommandAgeNs) {
            return false;
        }
        // The monotonic timestamp survives a publisher restart. The
        // per-process sequence number breaks ties at the same timestamp.
        return command.timestamp_ns > last_command_ns_ ||
               (command.timestamp_ns == last_command_ns_ && command.sequence_id > last_sequence_);
    }

    std::optional<ipc::TakeoffResult> handle_command(const ipc::FCCommand& command, uint64_t now) {
        last_command_ns_ = command.timestamp_ns;
        last_sequence_   = command.sequence_id;
        util::ScopedCorrelation           guard(command.correlation_id);
        const bool                        permit_motion = heartbeat_.permits_motion(now);
        bool                              sent          = true;
        std::optional<ipc::TakeoffResult> takeoff;

        switch (command.command) {
            case ipc::FCCommandType::ARM: {
                DRONE_LOG_INFO("[Comms] FC cmd: ARM corr={:#x}", command.correlation_id);
                const bool was_armed = fc_.receive_state().armed;
                sent                 = (permit_motion || !was_armed) && fc_.send_arm(true);
                if (sent && !was_armed) {
                    heartbeat_.armed(command.timestamp_ns);
                    safety_mode_.reset();
                    hold_since_ns_.store(0, std::memory_order_release);
                }
                break;
            }
            case ipc::FCCommandType::DISARM:
                DRONE_LOG_INFO("[Comms] FC cmd: DISARM corr={:#x}", command.correlation_id);
                sent = fc_.send_arm(false);
                if (sent) {
                    heartbeat_.suspend();
                    safety_mode_.reset();
                    hold_since_ns_.store(0, std::memory_order_release);
                }
                break;
            case ipc::FCCommandType::TAKEOFF: {
                DRONE_LOG_INFO("[Comms] FC cmd: TAKEOFF to {:.1f}m corr={:#x}", command.param1,
                               command.correlation_id);
                const bool can_take_off = permit_motion && !preserve_fc_return();
                sent                    = can_take_off && fc_.send_takeoff(command.param1);
                takeoff = ipc::TakeoffResult{command.timestamp_ns, command.sequence_id,
                                             !can_take_off ? ipc::TakeoffOutcome::MOTION_BLOCKED
                                             : sent        ? ipc::TakeoffOutcome::ACCEPTED
                                                           : ipc::TakeoffOutcome::SEND_FAILED};
                break;
            }
            case ipc::FCCommandType::SET_MODE:
                sent = set_mode(command.param1, permit_motion);
                break;
            case ipc::FCCommandType::RTL:
                DRONE_LOG_INFO("[Comms] FC cmd: RTL corr={:#x}", command.correlation_id);
                queue_safety_mode(kRtlMode);
                break;
            case ipc::FCCommandType::LAND:
                DRONE_LOG_INFO("[Comms] FC cmd: LAND corr={:#x}", command.correlation_id);
                queue_safety_mode(kLandMode);
                break;
            case ipc::FCCommandType::HOLD:
                // Repeated recovery Hold requests leave a queued or accepted
                // LAND/RTL in control and never restart an active Hold retry.
                if (!safety_mode_) queue_safety_mode(kHoldMode);
                break;
            case ipc::FCCommandType::NONE: break;
        }

        if (!sent) {
            DRONE_LOG_WARN("[Comms] FC command send FAILED: cmd={} seq={}",
                           static_cast<int>(command.command), command.sequence_id);
        }
        return takeoff;
    }

    bool set_mode(float requested_mode, bool permit_motion) {
        if (requested_mode < kHoldMode || requested_mode > kRtlMode ||
            requested_mode != static_cast<uint8_t>(requested_mode)) {
            return false;
        }
        const auto mode = static_cast<uint8_t>(requested_mode);
        DRONE_LOG_INFO("[Comms] FC cmd: SET_MODE {}", mode);
        if (mode == kLandMode || mode == kRtlMode) {
            queue_safety_mode(mode);
            return true;
        }
        return (!safety_mode_ || mode_accepted_) && (mode != kGuidedMode || permit_motion) &&
               (mode != kHoldMode || !preserve_fc_return()) && fc_.send_mode(mode);
    }

    bool preserve_fc_return() {
        if (fc_.receive_state().flight_mode != kRtlMode) return false;
        // Treat onboard RTL as already engaged, with the same priority as
        // an accepted companion RTL. Never resume motion from a cached setpoint.
        heartbeat_.suspend();
        last_trajectory_ = {};
        safety_mode_     = kRtlMode;
        mode_accepted_   = true;
        DRONE_LOG_INFO("[Comms] Preserving FC-initiated RTL");
        return true;
    }

    void queue_safety_mode(uint8_t mode) {
        // The mode request owns the output even if the FC rejects it.
        heartbeat_.suspend();
        last_trajectory_ = {};
        if (safety_mode_ != mode || mode_accepted_) {
            safety_mode_          = mode;
            mode_accepted_        = false;
            next_mode_attempt_ns_ = 0;
            mode_failures_        = 0;
        }
    }

    void log_mode_failure() {
        ++mode_failures_;
        if (mode_failures_ == 1 || mode_failures_ % 100 == 0) {
            DRONE_LOG_WARN("[Comms] FC safety mode {} rejected (attempt {}); will retry",
                           *safety_mode_, mode_failures_);
        }
    }

    bool send_trajectory(const ipc::TrajectoryCmd& cmd) {
        if (preserve_fc_return()) return false;
        if (fc_.send_trajectory(cmd.velocity_x, cmd.velocity_y, cmd.velocity_z, cmd.target_yaw)) {
            return true;
        }
        ++trajectory_failures_;
        if (trajectory_failures_ == 1 || trajectory_failures_ % 100 == 0) {
            DRONE_LOG_WARN("[Comms] Trajectory send failed (#{}); FC link may be degraded",
                           trajectory_failures_);
        }
        return false;
    }

    void request_hold(uint64_t now) {
        if (preserve_fc_return()) return;
        if (hold_since_ns_.load(std::memory_order_relaxed) == 0) {
            hold_since_ns_.store(now, std::memory_order_release);
        }
        const auto age_ms = (now - heartbeat_.last_trajectory_ns()) / 1'000'000;
        const bool held   = fc_.send_mode(kHoldMode);
        heartbeat_.hold_attempted(held, util::get_clock().now_ns());
        if (held) {
            DRONE_LOG_WARN("[Comms] Planner trajectory stale ({} ms); FC accepted Hold", age_ms);
            hold_failures_ = 0;
        } else {
            ++hold_failures_;
            if (hold_failures_ == 1 || hold_failures_ % 100 == 0) {
                DRONE_LOG_ERROR("[Comms] Planner trajectory stale ({} ms); FC Hold failed (#{})",
                                age_ms, hold_failures_);
            }
        }
    }

    hal::IFCLink&          fc_;
    TrajectoryHeartbeat    heartbeat_;
    std::atomic<uint64_t>& hold_since_ns_;
    ipc::TrajectoryCmd     last_trajectory_{};
    std::optional<uint8_t> safety_mode_;
    bool                   mode_accepted_        = false;
    uint64_t               last_command_ns_      = 0;
    uint64_t               last_sequence_        = 0;
    uint64_t               next_mode_attempt_ns_ = 0;
    uint64_t               mode_failures_        = 0;
    uint64_t               trajectory_failures_  = 0;
    uint64_t               hold_failures_        = 0;
};

}  // namespace drone::comms
