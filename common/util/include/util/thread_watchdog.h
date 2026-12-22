// common/util/include/util/thread_watchdog.h
// Background watchdog that scans ThreadHeartbeatRegistry for stuck threads.
// ADR-004 Layer 1 — ThreadWatchdog.
//
// Runs a dedicated low-priority thread that periodically compares each
// thread's last_touch_ns against get_clock().now_ns().  If the delta
// exceeds stuck_threshold and the thread has been touched at least once,
// the stuck callback fires.
#pragma once

#include "util/iclock.h"
#include "util/ilogger.h"
#include "util/thread_heartbeat.h"

#include <algorithm>
#include <atomic>
#include <bitset>
#include <chrono>
#include <cstdlib>
#include <functional>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

namespace drone::util {

class ThreadWatchdog {
public:
    /// Configuration for the watchdog thread.
    struct Config {
        /// How long a thread can go without calling touch() before being
        /// considered stuck.  Default: 5 seconds.
        std::chrono::milliseconds stuck_threshold = std::chrono::milliseconds{5000};

        /// How often the watchdog scans the heartbeat registry.
        /// Default: 1 second.
        std::chrono::milliseconds scan_interval = std::chrono::milliseconds{1000};

        /// When set, terminate after this much continuous critical unhealth.
        /// Leave empty when systemd owns restart decisions.
        std::optional<std::chrono::milliseconds> critical_stall_grace;

        Config() = default;
        Config(std::chrono::milliseconds thresh, std::chrono::milliseconds interval)
            : stuck_threshold(thresh), scan_interval(interval) {}
    };

    /// Callback signature for stuck-thread notification.
    /// Receives a copy of the ThreadHeartbeat that is stuck.
    using StuckCallback = std::function<void(const ThreadHeartbeat& beat)>;

    /// Construct and start the watchdog scan thread.
    explicit ThreadWatchdog(Config cfg) : cfg_(cfg), running_(true) {
        scan_thread_ = std::thread([this] { scan_loop(); });
    }

    /// Construct with defaults: 5s stuck threshold, 1s scan interval.
    ThreadWatchdog() : ThreadWatchdog(Config{}) {}

    /// Stop the scan thread and join.
    ~ThreadWatchdog() {
        running_.store(false, std::memory_order_relaxed);
        if (scan_thread_.joinable()) {
            scan_thread_.join();
        }
    }

    // Non-copyable, non-movable
    ThreadWatchdog(const ThreadWatchdog&)            = delete;
    ThreadWatchdog& operator=(const ThreadWatchdog&) = delete;
    ThreadWatchdog(ThreadWatchdog&&)                 = delete;
    ThreadWatchdog& operator=(ThreadWatchdog&&)      = delete;

    /// Set the callback invoked when a stuck thread is detected.
    /// Thread-safe — may be called while the watchdog is running.
    void set_stuck_callback(StuckCallback cb) {
        std::lock_guard<std::mutex> lock(cb_mutex_);
        callback_ = std::move(cb);
    }

    /// Returns the names of threads currently detected as stuck.
    /// Thread-safe snapshot.
    [[nodiscard]] std::vector<std::string> get_stuck_threads() const {
        std::lock_guard<std::mutex> lock(stuck_mutex_);
        return stuck_names_;
    }

    /// Name of the first critical worker found stalled in the latest scan.
    [[nodiscard]] std::optional<std::string> critical_stuck_thread() const {
        std::lock_guard<std::mutex> lock(stuck_mutex_);
        return critical_stuck_thread_;
    }

private:
    void scan_loop() {
        while (running_.load(std::memory_order_relaxed)) {
            scan_once();

            // Sleep in small increments so we can exit quickly.
            // Use min(remaining, 50ms) so sub-50ms scan intervals are honored.
            const auto deadline = get_clock().now() + cfg_.scan_interval;
            while (running_.load(std::memory_order_relaxed)) {
                const auto now       = get_clock().now();
                auto       remaining = deadline - now;
                if (remaining <= std::chrono::milliseconds::zero()) {
                    break;
                }
                const auto sleep_duration = std::min(
                    remaining, std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                                   std::chrono::milliseconds(50)));
                std::this_thread::sleep_for(sleep_duration);
            }
        }
    }

    void scan_once() {
        const auto now_ns = get_clock().now_ns();

        const auto threshold_ns = static_cast<uint64_t>(
            std::chrono::duration_cast<std::chrono::nanoseconds>(cfg_.stuck_threshold).count());

        auto snap = ThreadHeartbeatRegistry::instance().snapshot();

        std::vector<std::string>   new_stuck;
        std::optional<std::string> critical_stuck;
        std::bitset<kMaxThreads>   stuck;
        for (size_t i = 0; i < snap.count; ++i) {
            const auto& beat = snap[i];
            const auto  last = beat.last_touch_ns.load(std::memory_order_relaxed);
            if (last == 0 || last > now_ns || now_ns - last <= threshold_ns) continue;

            stuck.set(i);
            new_stuck.emplace_back(beat.name);
            if (beat.is_critical && !critical_stuck) critical_stuck = beat.name;
        }

        enforce_critical_stall_policy(critical_stuck, now_ns);

        // Publish the gate before diagnostics. A slow callback must not keep
        // systemd pings enabled while a critical thread is already stuck.
        {
            std::lock_guard<std::mutex> lock(stuck_mutex_);
            stuck_names_.swap(new_stuck);
            critical_stuck_thread_ = std::move(critical_stuck);
        }

        // Copy callback under lock, then invoke outside to avoid deadlock
        StuckCallback cb_copy;
        {
            std::lock_guard<std::mutex> lock(cb_mutex_);
            cb_copy = callback_;
        }

        for (size_t i = 0; i < snap.count; ++i) {
            if (!stuck.test(i)) continue;
            const auto&    beat = snap[i];
            const uint64_t last = beat.last_touch_ns.load(std::memory_order_relaxed);
            if (std::find(new_stuck.begin(), new_stuck.end(), beat.name) == new_stuck.end()) {
                DRONE_LOG_ERROR("[Watchdog] Thread '{}' stuck for {:.1f}s "
                                "(threshold: {:.1f}s, critical: {})",
                                beat.name, static_cast<double>(now_ns - last) / 1e9,
                                static_cast<double>(threshold_ns) / 1e9, beat.is_critical);
            }
            if (cb_copy) cb_copy(beat);
        }
    }

    void enforce_critical_stall_policy(const std::optional<std::string>& stuck, uint64_t now_ns) {
        if (!cfg_.critical_stall_grace) return;
        if (!stuck) {
            critical_stuck_since_ns_.reset();
            return;
        }
        if (!critical_stuck_since_ns_ || now_ns < *critical_stuck_since_ns_) {
            critical_stuck_since_ns_ = now_ns;
        }
        const auto grace_ns =
            std::chrono::duration_cast<std::chrono::nanoseconds>(*cfg_.critical_stall_grace);
        if (std::chrono::nanoseconds(now_ns - *critical_stuck_since_ns_) >= grace_ns) {
            DRONE_LOG_CRITICAL("[Watchdog] Critical thread '{}' remains stuck; terminating",
                               *stuck);
            std::abort();
        }
    }

    Config            cfg_;
    std::atomic<bool> running_{false};
    std::thread       scan_thread_;

    mutable std::mutex cb_mutex_;
    StuckCallback      callback_;

    mutable std::mutex         stuck_mutex_;
    std::vector<std::string>   stuck_names_;
    std::optional<std::string> critical_stuck_thread_;
    std::optional<uint64_t>    critical_stuck_since_ns_;  // scan thread only
};

}  // namespace drone::util
