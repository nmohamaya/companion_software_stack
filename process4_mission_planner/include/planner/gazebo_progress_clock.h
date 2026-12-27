#pragma once

#include <chrono>
#include <cstdint>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <string>

#include <gz/msgs/world_stats.pb.h>
#include <gz/transport/Node.hh>

namespace drone::planner {

/// A Gazebo clock for navigation progress and recovery. The process-wide clock
/// still timestamps IPC and drives watchdog and freshness checks.
class GazeboProgressClock {
public:
    using Clock = std::chrono::steady_clock;

    [[nodiscard]] bool subscribe(const std::string& topic) {
        return node_.Subscribe<gz::msgs::WorldStatistics>(
            topic, [state = state_](const gz::msgs::WorldStatistics& stats) {
                if (!stats.has_sim_time()) return;
                const auto&       time         = stats.sim_time();
                constexpr int64_t kNsPerSecond = 1'000'000'000;
                const auto        ns           = time.nsec();
                if (time.sec() < 0 || ns < 0 || ns >= kNsPerSecond ||
                    time.sec() > (std::numeric_limits<int64_t>::max() - ns) / kNsPerSecond) {
                    return;
                }
                std::lock_guard<std::mutex> lock(state->mutex);
                state->sim_time =
                    Clock::time_point{std::chrono::nanoseconds{time.sec() * kNsPerSecond + ns}};
                state->received_at = Clock::now();
            });
    }

    [[nodiscard]] std::optional<Clock::time_point> latest() const {
        std::lock_guard<std::mutex> lock(state_->mutex);
        // Detect an absent feed even if the simulator's time has stopped.
        if (Clock::now() - state_->received_at > kMaxUpdateSilence) return std::nullopt;
        return state_->sim_time;
    }

private:
    static constexpr auto kMaxUpdateSilence = std::chrono::seconds(2);

    struct State {
        std::mutex                       mutex;
        std::optional<Clock::time_point> sim_time;
        Clock::time_point                received_at{};
    };

    // The callback owns its cache so it can finish safely during node teardown.
    std::shared_ptr<State> state_ = std::make_shared<State>();
    gz::transport::Node    node_;
};

}  // namespace drone::planner
