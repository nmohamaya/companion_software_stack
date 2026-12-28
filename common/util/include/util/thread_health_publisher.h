// common/util/include/util/thread_health_publisher.h
// Bridges ThreadHeartbeatRegistry + ThreadWatchdog → ThreadHealth → IPublisher.
//
// NOTE: Consumers must link both drone_util and drone_ipc, since this header
//       references types from both libraries (both are header-only INTERFACE
//       targets, so no CMake cross-dependency is required).
#pragma once

#include "ipc/ipc_types.h"
#include "util/iclock.h"
#include "util/safe_name_copy.h"
#include "util/thread_heartbeat.h"
#include "util/thread_watchdog.h"

#include <algorithm>

namespace drone::util {

/// Publishes ThreadHeartbeatRegistry snapshots as ThreadHealth via the
/// provided IPublisher using the watchdog's threshold and the reported heartbeat times.
///
/// Usage in a process's main loop:
///
///   ThreadHealthPublisher health_pub(publisher, "video_capture", watchdog);
///   while (running) {
///       // ... normal work ...
///       health_pub.publish_snapshot();
///       sleep(1);
///   }
template<typename Publisher>
class ThreadHealthPublisher {
public:
    /// @param pub       Reference to an IPublisher<ThreadHealth>.
    /// @param process   Null-terminated process name (max 31 chars).
    /// @param watchdog  Reference to the process's ThreadWatchdog instance.
    ThreadHealthPublisher(Publisher& pub, const char* process, const ThreadWatchdog& watchdog)
        : pub_(pub), watchdog_(watchdog) {
        safe_name_copy(process_name_, process);
    }

    /// Classify and publish a single snapshot of the heartbeat registry.
    void publish_snapshot() {
        drone::ipc::ThreadHealth health{};
        std::copy(std::begin(process_name_), std::end(process_name_),
                  std::begin(health.process_name));

        // Snapshot registered heartbeats (stack-allocated — no heap)
        const auto snap     = ThreadHeartbeatRegistry::instance().snapshot();
        health.timestamp_ns = get_clock().now_ns();

        // Use snap.count — not a separate count() call — to avoid a
        // TOCTOU race where a concurrent register_thread() bumps count_
        // past the snapshot size, causing an out-of-bounds read.
        health.num_threads = static_cast<uint8_t>(
            std::min(snap.count, static_cast<size_t>(drone::ipc::kMaxTrackedThreads)));

        for (uint8_t i = 0; i < health.num_threads; ++i) {
            auto&       dst = health.threads[i];
            const auto& src = snap[i];

            std::fill_n(dst.name, sizeof(dst.name), '\0');
            std::copy(std::begin(src.name), std::end(src.name), std::begin(dst.name));
            dst.critical = src.is_critical;
            dst.last_ns  = src.last_touch_ns.load(std::memory_order_relaxed);

            dst.healthy = !watchdog_.is_stuck(dst.last_ns, health.timestamp_ns);
        }

        pub_.publish(health);
    }

private:
    Publisher&            pub_;
    const ThreadWatchdog& watchdog_;
    char                  process_name_[32] = {};
};

}  // namespace drone::util
