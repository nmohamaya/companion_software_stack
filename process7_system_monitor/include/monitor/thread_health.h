#pragma once

#include "ipc/ipc_types.h"

#include <algorithm>
#include <string_view>

namespace drone::monitor {

/// Each process publishes about once a second. Allow three missed reports.
inline constexpr uint64_t kThreadHealthTimeoutNs = 3'000'000'000;

inline ipc::ProcessThreadFault describe_thread_health(const ipc::ThreadHealth& report,
                                                      std::string_view         expected_process,
                                                      uint64_t started_ns, uint64_t now_ns,
                                                      bool slam_passthrough = false) {
    using ipc::ThreadHealthState;
    ipc::ProcessThreadFault fault;
    auto name            = std::string_view(report.process_name, sizeof(report.process_name));
    name                 = name.substr(0, name.find('\0'));
    const auto timestamp = report.timestamp_ns;
    const auto pending   = now_ns >= started_ns && now_ns - started_ns > kThreadHealthTimeoutNs
                               ? ThreadHealthState::STALE
                               : ThreadHealthState::STARTING;
    if (name != expected_process || timestamp == 0 || timestamp < started_ns ||
        timestamp > now_ns || now_ns - timestamp > kThreadHealthTimeoutNs ||
        report.num_threads == 0 || report.num_threads > ipc::kMaxTrackedThreads) {
        return {{}, pending};
    }

    const auto touched = [&](std::string_view worker) {
        return std::any_of(report.threads, report.threads + report.num_threads,
                           [worker](const auto& entry) {
                               const std::string_view name(entry.name, sizeof(entry.name));
                               return entry.critical && entry.last_ns != 0 &&
                                      name.substr(0, name.find('\0')) == worker;
                           });
    };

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
    if (fault.state == ThreadHealthState::CRITICAL) return fault;
    if ((expected_process == "comms" && (!touched("fc_rx") || !touched("fc_tx"))) ||
        (expected_process == "slam_vio_nav" &&
         (!touched("pose_publisher") ||
          (!slam_passthrough && (!touched("imu_reader") || !touched("vio_pipeline")))))) {
        return {{}, pending};
    }
    return fault;
}

}  // namespace drone::monitor
