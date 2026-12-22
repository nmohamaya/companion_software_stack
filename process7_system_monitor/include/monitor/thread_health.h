#pragma once

#include "ipc/ipc_types.h"

#include <algorithm>
#include <string_view>

namespace drone::monitor {

/// Each process publishes about once a second. Allow three missed reports.
inline constexpr uint64_t kThreadHealthTimeoutNs = 3'000'000'000;

inline ipc::ProcessThreadFault describe_thread_health(const ipc::ThreadHealth& report,
                                                      std::string_view         expected_process,
                                                      uint64_t started_ns, uint64_t now_ns) {
    using ipc::ThreadHealthState;
    ipc::ProcessThreadFault fault;
    auto name            = std::string_view(report.process_name, sizeof(report.process_name));
    name                 = name.substr(0, name.find('\0'));
    const auto timestamp = report.timestamp_ns;
    if (name != expected_process || timestamp == 0 || timestamp < started_ns ||
        timestamp > now_ns || now_ns - timestamp > kThreadHealthTimeoutNs ||
        report.num_threads == 0 || report.num_threads > ipc::kMaxTrackedThreads) {
        fault.state = now_ns >= started_ns && now_ns - started_ns > kThreadHealthTimeoutNs
                          ? ThreadHealthState::STALE
                          : ThreadHealthState::STARTING;
        return fault;
    }

    for (size_t i = 0; i < report.num_threads; ++i) {
        const auto& thread = report.threads[i];
        if (thread.healthy) continue;
        if (thread.critical || fault.state == ThreadHealthState::HEALTHY) {
            std::copy_n(thread.name, sizeof(fault.thread) - 1, fault.thread);
            fault.state = thread.critical ? ThreadHealthState::CRITICAL
                                          : ThreadHealthState::DEGRADED;
        }
        if (thread.critical) break;
    }
    return fault;
}

}  // namespace drone::monitor
