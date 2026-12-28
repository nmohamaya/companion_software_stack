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
        if (cfg_.critical_stall_grace) {
            try {
                recovery_thread_ = std::thread([this] { recovery_loop(); });
            } catch (...) {
                running_.store(false, std::memory_order_relaxed);
                scan_thread_.join();
                throw;
            }
        }
    }

    /// Construct with defaults: 5s stuck threshold, 1s scan interval.
    ThreadWatchdog() : ThreadWatchdog(Config{}) {}

    /// Stop the scan thread and join.
    ~ThreadWatchdog() {
        running_.store(false, std::memory_order_relaxed);
        if (recovery_thread_.joinable()) recovery_thread_.join();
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

    /// Apply the watchdog threshold to one sampled heartbeat.
    [[nodiscard]] bool is_stuck(uint64_t last_ns, uint64_t now_ns) const {
        return last_ns != 0 && last_ns <= now_ns && now_ns - last_ns > stuck_threshold_ns();
    }

    /// Read live heartbeats independently of the diagnostic scan and its callbacks.
    [[nodiscard]] std::optional<ThreadHeartbeat> critical_stuck_thread() const {
        const auto snapshot = ThreadHeartbeatRegistry::instance().snapshot();
        const auto now_ns   = get_clock().now_ns();
        for (const auto& beat : snapshot) {
            const auto last = beat.last_touch_ns.load(std::memory_order_relaxed);
            if (beat.is_critical && is_stuck(last, now_ns)) {
                return beat;
            }
        }
        return std::nullopt;
    }

private:
    [[nodiscard]] uint64_t stuck_threshold_ns() const {
        return static_cast<uint64_t>(
            std::chrono::duration_cast<std::chrono::nanoseconds>(cfg_.stuck_threshold).count());
    }

    void scan_loop() {
        while (running_.load(std::memory_order_relaxed)) {
            scan_once();
            wait_for_next_scan();
        }
    }

    void wait_for_next_scan() const {
        const auto deadline  = get_clock().now() + cfg_.scan_interval;
        const auto max_sleep = std::chrono::duration_cast<std::chrono::steady_clock::duration>(
            std::chrono::milliseconds(50));
        while (running_.load(std::memory_order_relaxed)) {
            const auto remaining = deadline - get_clock().now();
            if (remaining <= std::chrono::milliseconds::zero()) return;
            std::this_thread::sleep_for(std::min(remaining, max_sleep));
        }
    }

    void scan_once() {
        const auto now_ns = get_clock().now_ns();

        const auto threshold_ns = stuck_threshold_ns();

        auto snap = ThreadHeartbeatRegistry::instance().snapshot();

        std::vector<std::string> new_stuck;
        std::bitset<kMaxThreads> stuck;
        for (size_t i = 0; i < snap.count; ++i) {
            const auto& beat = snap[i];
            const auto  last = beat.last_touch_ns.load(std::memory_order_relaxed);
            if (!is_stuck(last, now_ns)) continue;

            stuck.set(i);
            new_stuck.emplace_back(beat.name);
        }

        {
            std::lock_guard<std::mutex> lock(stuck_mutex_);
            stuck_names_.swap(new_stuck);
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

    void recovery_loop() {
        const auto grace = std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::max(*cfg_.critical_stall_grace, std::chrono::milliseconds::zero()));
        std::optional<uint64_t> stuck_since_ns;
        while (running_.load(std::memory_order_relaxed)) {
            if (critical_stuck_thread()) {
                const auto now_ns = get_clock().now_ns();
                if (!stuck_since_ns || now_ns < *stuck_since_ns) stuck_since_ns = now_ns;
                if (now_ns - *stuck_since_ns >= static_cast<uint64_t>(grace.count())) {
                    // This path cannot call the logger or a diagnostic callback.
                    std::abort();
                }
            } else {
                stuck_since_ns.reset();
            }
            wait_for_next_scan();
        }
    }

    Config            cfg_;
    std::atomic<bool> running_{false};
    std::thread       scan_thread_;
    std::thread       recovery_thread_;

    mutable std::mutex cb_mutex_;
    StuckCallback      callback_;

    mutable std::mutex       stuck_mutex_;
    std::vector<std::string> stuck_names_;
};

}  // namespace drone::util
