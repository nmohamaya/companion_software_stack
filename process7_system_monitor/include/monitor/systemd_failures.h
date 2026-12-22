#pragma once

#include "ipc/ipc_types.h"
#include "util/restart_policy.h"
#include "util/safe_name_copy.h"

#include <algorithm>
#include <cstring>
#include <filesystem>

namespace drone::monitor {

/// Include terminal failures even when a service never declared a liveliness
/// token. systemd removes its marker on the next actual launch.
inline void apply_systemd_failures(ipc::SystemHealth& health, const std::filesystem::path& failures,
                                   const std::filesystem::path& disabled) {
    const struct {
        const char* process;
        const char* unit;
        bool        critical;
    } services[] = {
        {"video_capture", "drone-video-capture.service", false},
        {"perception", "drone-perception.service", false},
        {"slam_vio_nav", "drone-slam-vio-nav.service", true},
        {"mission_planner", "drone-mission-planner.service", false},
        {"comms", "drone-comms.service", true},
        {"payload_manager", "drone-payload-manager.service", false},
    };

    for (const auto& service : services) {
        std::error_code error;
        if (!std::filesystem::is_regular_file(failures / service.unit, error) ||
            std::filesystem::exists(disabled / service.unit, error)) {
            continue;
        }

        auto* const end = health.processes +
                          std::min(health.num_processes, ipc::kMaxTrackedProcesses);
        auto* entry = std::find_if(health.processes, end, [&](const auto& process) {
            return std::strncmp(process.name, service.process, sizeof(process.name)) == 0;
        });
        if (entry == end && health.num_processes < ipc::kMaxTrackedProcesses) {
            *entry = ipc::ProcessHealthEntry{};
            drone::util::safe_name_copy(entry->name, service.process);
            ++health.num_processes;
        }
        if (entry < health.processes + ipc::kMaxTrackedProcesses) entry->alive = false;
        health.critical_failure |= service.critical;
        const auto status   = service.critical ? util::StackStatus::CRITICAL
                                               : util::StackStatus::DEGRADED;
        health.stack_status = std::max(health.stack_status, static_cast<uint8_t>(status));
    }
}

}  // namespace drone::monitor
