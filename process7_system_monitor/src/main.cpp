// process7_system_monitor/src/main.cpp
// Process 7 — System Monitor: CPU / memory / thermal monitoring, process
// watchdog.  Publishes SystemHealth.

#include "ipc/ipc_types.h"
#include "ipc/zenoh_liveliness.h"
#include "monitor/iprocess_monitor.h"
#include "monitor/process_manager.h"
#include "monitor/sys_info.h"
#include "monitor/thread_health.h"
#include "util/config_keys.h"
#include "util/diagnostic.h"
#include "util/process_context.h"
#include "util/process_graph.h"
#include "util/restart_policy.h"
#include "util/safe_name_copy.h"
#include "util/sd_notify.h"
#include "util/sys_info_factory.h"
#include "util/thread_health_publisher.h"
#include "util/thread_heartbeat.h"
#include "util/thread_watchdog.h"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstring>
#include <memory>
#include <mutex>
#include <thread>
#include <unordered_map>

#include <unistd.h>

#ifdef HAVE_SYSTEMD
#include "monitor/systemd_failures.h"
#endif

static std::atomic<bool> g_running{true};

int main(int argc, char* argv[]) {
    // ── Common boilerplate (args, signals, logging, config, bus) ──
    auto ctx_result = drone::util::init_process(argc, argv, "system_monitor", g_running,
                                                drone::util::system_monitor_schema());
    if (!ctx_result.is_ok()) return ctx_result.error();
    auto& ctx = ctx_result.value();

    // ── Supervised mode: fork+exec child processes ──────────
    //
    // WARNING: init_process() above creates a Zenoh session (background threads,
    // mutexes, SHM). fork() below duplicates mutex state but NOT threads — Zenoh
    // internal mutexes may be locked forever in the child. Current mitigation:
    // child calls close_fds_above(2) + execvp() immediately, never touching Zenoh.
    // This is safe in practice but NOT safe per POSIX (async-signal-unsafe calls
    // between fork and exec are UB). Proper fix: split init_process() into
    // pre-fork (args+config+logging) and post-fork (bus+liveliness) phases.
    // TODO(#284): defer Zenoh session creation until after fork+exec in supervised mode.
    std::unique_ptr<drone::monitor::ProcessManager> supervisor;
    drone::util::ProcessGraph                       process_graph;
    if (ctx.args.supervised) {
        DRONE_LOG_INFO("[Supervisor] Mode ENABLED — will fork+exec child processes");

        // Resolve binary directory from our own /proc/self/exe
        char        self_path[1024] = {};
        ssize_t     len     = ::readlink("/proc/self/exe", self_path, sizeof(self_path) - 1);
        std::string bin_dir = ".";
        if (len > 0) {
            self_path[len] = '\0';
            std::string self(self_path);
            auto        slash = self.rfind('/');
            if (slash != std::string::npos) {
                bin_dir = self.substr(0, slash);
            }
        }

        // Build extra args string (pass through config, log-level, etc.)
        std::string extra_args;
        if (ctx.args.config_path != "config/default.json") {
            extra_args += "--config " + ctx.args.config_path + " ";
        }
        if (ctx.args.log_level != "info") {
            extra_args += "--log-level " + ctx.args.log_level + " ";
        }
        if (ctx.args.simulation) extra_args += "--sim ";
        if (ctx.args.json_logs) extra_args += "--json-logs ";

        // Load per-process configs from "watchdog.processes" section
        auto proc_section = ctx.cfg.section(drone::cfg_key::watchdog::PROCESSES);

        // Default process list (if config section is absent or empty)
        static const std::vector<std::string> default_process_names = {
            "video_capture", "perception",      "slam_vio_nav",
            "comms",         "mission_planner", "payload_manager",
        };

        // Parse per-process configs
        std::vector<drone::util::ProcessConfig> process_configs;
        if (proc_section.is_object() && !proc_section.empty()) {
            for (auto& [name, block] : proc_section.items()) {
                auto pc = drone::util::ProcessConfig::from_json(name, block);
                if (pc.policy.initial_backoff_ms > pc.policy.max_backoff_ms) {
                    DRONE_LOG_WARN("[Supervisor] {} restart backoff {} ms exceeds the cap of {} ms",
                                   name, pc.policy.initial_backoff_ms, pc.policy.max_backoff_ms);
                }
                // Resolve binary path: if not absolute, prefix with bin_dir
                if (pc.binary.empty() || pc.binary[0] != '/') {
                    pc.binary = bin_dir + "/" + (pc.binary.empty() ? name : pc.binary);
                    // Strip "build/bin/" prefix if present (config uses relative paths)
                    auto prefix = std::string("build/bin/");
                    if (pc.binary.find(prefix) != std::string::npos) {
                        auto pos  = pc.binary.find(prefix);
                        pc.binary = bin_dir + "/" + pc.binary.substr(pos + prefix.size());
                    }
                }
                process_configs.push_back(std::move(pc));
            }
        } else {
            // Fallback: use defaults with hardcoded policies
            DRONE_LOG_INFO("[Supervisor] No watchdog.processes config — using defaults");
            for (const auto& name : default_process_names) {
                drone::util::ProcessConfig pc;
                pc.name   = name;
                pc.binary = bin_dir + "/" + name;
                // Use default RestartPolicy
                process_configs.push_back(std::move(pc));
            }
        }

        // Build the process graph and supervisor
        supervisor = std::make_unique<drone::monitor::ProcessManager>();

        for (const auto& pc : process_configs) {
            process_graph.add_process(pc.name);
        }

        // Wire dependency edges
        for (const auto& pc : process_configs) {
            for (const auto& dep : pc.launch_after) {
                process_graph.add_launch_dep(pc.name, dep);
            }
            for (const auto& target : pc.restart_cascade) {
                process_graph.add_cascade(pc.name, target);
            }
        }

        bool graph_valid = process_graph.validate();
        if (!graph_valid) {
            DRONE_LOG_ERROR("[Supervisor] ProcessGraph validation failed — disabling "
                            "cascade logic and using default launch order");
            // Rebuild with populate_defaults() so launch_order() still works
            process_graph = drone::util::ProcessGraph{};
            for (const auto& pc : process_configs) {
                process_graph.add_process(pc.name);
            }
            process_graph.populate_defaults();
        }

        // Register processes in topological launch order
        auto launch_order = process_graph.launch_order();
        if (launch_order.empty()) {
            DRONE_LOG_WARN("[Supervisor] Empty launch order — falling back to config order");
            for (const auto& pc : process_configs) {
                launch_order.push_back(pc.name);
            }
        }

        // Build name -> config lookup
        std::unordered_map<std::string, const drone::util::ProcessConfig*> config_map;
        for (const auto& pc : process_configs) {
            config_map[pc.name] = &pc;
        }

        for (const auto& name : launch_order) {
            auto it = config_map.find(name);
            if (it == config_map.end()) continue;
            const auto& pc = *it->second;
            supervisor->add_process(name.c_str(), pc.binary.c_str(), extra_args.c_str(), pc.policy);
        }

        // Only enable cascade restarts when the graph is valid
        if (graph_valid) {
            supervisor->set_process_graph(&process_graph);
        }

        supervisor->set_death_callback([](const char* name, int exit_code, int signal_num) {
            if (signal_num > 0) {
                DRONE_LOG_ERROR("[Supervisor] {} killed by signal {} ({})", name, signal_num,
                                strsignal(signal_num));
            } else {
                DRONE_LOG_ERROR("[Supervisor] {} exited with code {}", name, exit_code);
            }
        });

        // Launch all children in topological order
        supervisor->launch_all();
        DRONE_LOG_INFO("[Supervisor] All child processes launched (order: {})",
                       fmt::join(launch_order, " -> "));
    }

    // ── IPC channels ────────────────────────────────────────
    auto health_pub =
        ctx.bus.advertise<drone::ipc::SystemHealth>(drone::ipc::topics::SYSTEM_HEALTH);
    if (!health_pub->is_ready()) {
        DRONE_LOG_ERROR("Failed to create system health publisher");
        return 1;
    }

    // ── Optional: subscribe to FC state for battery info ────
    auto fc_sub = ctx.bus.subscribe_optional<drone::ipc::FCState>(drone::ipc::topics::FC_STATE);

    using namespace drone::ipc::topics;
    const bool slam_passthrough = ctx.cfg.get<std::string>(drone::cfg_key::slam::POSE_SOURCE,
                                                           "vio") == "cosys_ground_truth";
    const std::pair<const char*, const char*> thread_health_topics[] = {
        {"video_capture", THREAD_HEALTH_VIDEO_CAPTURE},
        {"perception", THREAD_HEALTH_PERCEPTION},
        {"slam_vio_nav", THREAD_HEALTH_SLAM_VIO_NAV},
        {"mission_planner", THREAD_HEALTH_MISSION_PLANNER},
        {"comms", THREAD_HEALTH_COMMS},
        {"payload_manager", THREAD_HEALTH_PAYLOAD_MANAGER},
        {"system_monitor", THREAD_HEALTH_SYSTEM_MONITOR},
    };
    std::unordered_map<std::string,
                       std::unique_ptr<drone::ipc::ISubscriber<drone::ipc::ThreadHealth>>>
        thread_health_subs;
    for (const auto& [name, topic] : thread_health_topics) {
        thread_health_subs.emplace(name,
                                   ctx.bus.subscribe_optional<drone::ipc::ThreadHealth>(topic));
    }

    // ── Process health monitoring via liveliness tokens ─────
    // Critical processes: if these die, flag critical_failure.
    // Shared state for liveliness events (updated from callbacks)
    struct ProcessLiveness {
        std::mutex mutex;
        struct Event {
            std::string name;
            bool        alive;
            uint64_t    timestamp_ns;
        };
        std::vector<Event> events;
    };
    auto liveness = std::make_shared<ProcessLiveness>();

    drone::ipc::LivelinessMonitor liveliness_monitor(
        [liveness](const std::string& proc) {
            DRONE_LOG_INFO("[SysMon] Process ALIVE: {}", proc);
            auto now_ns =
                static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(
                                          std::chrono::steady_clock::now().time_since_epoch())
                                          .count());
            std::lock_guard<std::mutex> lock(liveness->mutex);
            liveness->events.push_back({proc, true, now_ns});
        },
        [liveness](const std::string& proc) {
            DRONE_LOG_ERROR("[SysMon] Process DIED: {}", proc);
            auto now_ns =
                static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(
                                          std::chrono::steady_clock::now().time_since_epoch())
                                          .count());
            std::lock_guard<std::mutex> lock(liveness->mutex);
            liveness->events.push_back({proc, false, now_ns});
        });

    // Local map: process name -> (alive, last_seen_ns)
    struct ProcessState {
        bool     alive        = false;
        uint64_t last_seen_ns = 0;
    };
    std::unordered_map<std::string, ProcessState> process_alive_map;

    DRONE_LOG_INFO("System Monitor READY");

    // ── systemd readiness + watchdog ─────────────────────────────
    drone::systemd::notify_ready();
    if (drone::systemd::watchdog_enabled()) {
        auto wdog_us = drone::systemd::watchdog_usec();
        DRONE_LOG_INFO("[systemd] Watchdog active: interval={}us ({}s)", wdog_us,
                       wdog_us / 1'000'000);
    }

    // ── Thread heartbeat + watchdog + health publisher ──────
    auto                        health_hb = drone::util::ScopedHeartbeat("health_loop", false);
    drone::util::ThreadWatchdog watchdog(drone::systemd::thread_watchdog_config());
    auto                        thread_health_pub_ch = ctx.bus.advertise<drone::ipc::ThreadHealth>(
        drone::ipc::topics::THREAD_HEALTH_SYSTEM_MONITOR);
    drone::util::ThreadHealthPublisher thread_health_publisher(*thread_health_pub_ch,
                                                               "system_monitor", watchdog);

    // Config-driven thresholds (collected into MonitorThresholds struct)
    const int update_rate   = ctx.cfg.get<int>(drone::cfg_key::system_monitor::UPDATE_RATE_HZ, 1);
    const int loop_sleep_ms = std::max(1, update_rate > 0 ? 1000 / update_rate : 1000);
    const int disk_check_s = ctx.cfg.get<int>(drone::cfg_key::system_monitor::DISK_CHECK_INTERVAL_S,
                                              10);

    drone::monitor::MonitorThresholds thresholds;
    thresholds.cpu_warn =
        ctx.cfg.get<float>(drone::cfg_key::system_monitor::thresholds::CPU_WARN_PERCENT, 90.0f);
    thresholds.mem_warn =
        ctx.cfg.get<float>(drone::cfg_key::system_monitor::thresholds::MEM_WARN_PERCENT, 90.0f);
    thresholds.temp_warn =
        ctx.cfg.get<float>(drone::cfg_key::system_monitor::thresholds::TEMP_WARN_C, 80.0f);
    thresholds.temp_crit =
        ctx.cfg.get<float>(drone::cfg_key::system_monitor::thresholds::TEMP_CRIT_C, 95.0f);
    thresholds.disk_crit =
        ctx.cfg.get<float>(drone::cfg_key::system_monitor::thresholds::DISK_CRIT_PERCENT, 98.0f);
    thresholds.batt_warn =
        ctx.cfg.get<float>(drone::cfg_key::system_monitor::thresholds::BATTERY_WARN_PERCENT, 20.0f);
    thresholds.batt_crit =
        ctx.cfg.get<float>(drone::cfg_key::system_monitor::thresholds::BATTERY_CRIT_PERCENT, 10.0f);
    thresholds.power_coeff = ctx.cfg.get<float>(drone::cfg_key::system_monitor::POWER_COEFF, 0.16f);
    // Convert disk check interval from seconds to ticks (calls)
    thresholds.disk_interval = std::max(1, disk_check_s * (update_rate > 0 ? update_rate : 1));

    // Create platform-specific ISysInfo (linux, jetson, mock)
    const std::string platform = ctx.cfg.get<std::string>(drone::cfg_key::system_monitor::PLATFORM,
                                                          "linux");
    auto              sys_info = drone::util::create_sys_info(platform);
    DRONE_LOG_INFO("Platform sys_info: {} (config='{}')", sys_info->name(), platform);

    // Create process monitor — platform differences are handled by ISysInfo injection
    auto monitor = drone::monitor::create_process_monitor(*sys_info, thresholds);
    DRONE_LOG_INFO("Process monitor: {}", monitor->name());

    // Optional fault-injection override subscriber.
    auto fault_sub =
        ctx.bus.subscribe_optional<drone::ipc::FaultOverrides>(drone::ipc::topics::FAULT_OVERRIDES);

    uint32_t tick = 0;

    // ── Main loop (1 Hz) ────────────────────────────────────
    while (g_running.load(std::memory_order_acquire)) {
        drone::util::ThreadHeartbeatRegistry::instance().touch(health_hb.handle());
        drone::systemd::notify_watchdog(watchdog);
        tick++;

        // Incorporate battery from FC if available
        float               battery = 100.0f;
        drone::ipc::FCState fc{};
        if (fc_sub->is_connected() && fc_sub->receive(fc) && fc.connected) {
            battery = fc.battery_remaining;
        }
        monitor->set_battery_percent(battery);

        // Collect health via IProcessMonitor strategy
        // (battery thresholds are applied inside the strategy)
        drone::util::FrameDiagnostics diag(tick);
        auto                          health = [&]() {
            drone::util::ScopedDiagTimer timer(diag, "Collect");
            return monitor->collect();
        }();

        // Flag slow collection cycles (>200ms is suspicious at 1Hz)
        // The ScopedDiagTimer already recorded the timing; check it.
        constexpr double kCollectWarnMs = 200.0;
        for (const auto& entry : diag.entries()) {
            if (entry.component == "Collect" && entry.value > kCollectWarnMs) {
                diag.add_warning("Collect", "Slow health collection: " +
                                                std::to_string(static_cast<int>(entry.value)) +
                                                "ms");
            }
        }
        if (diag.has_warnings() || diag.has_errors()) {
            diag.log_summary("SystemMonitor");
        }

        // ── Merge liveliness events into health struct ──────
        {
            std::lock_guard<std::mutex> lock(liveness->mutex);
            for (auto& evt : liveness->events) {
                process_alive_map[evt.name] = {evt.alive, evt.timestamp_ns};
            }
            liveness->events.clear();
        }

        // Populate ProcessHealthEntry array
        health.num_processes    = 0;
        health.critical_failure = false;
        bool degraded_threads   = false;
        for (auto& [name, state] : process_alive_map) {
            using drone::ipc::ThreadHealthState;
            drone::ipc::ProcessThreadFault thread_fault;
            if (const auto sub = thread_health_subs.find(name);
                state.alive && sub != thread_health_subs.end()) {
                drone::ipc::ThreadHealth report{};
                if (sub->second) sub->second->receive(report);
                thread_fault = drone::monitor::describe_thread_health(
                    report, name, state.last_seen_ns, drone::util::get_clock().now_ns(),
                    slam_passthrough);
            }
            degraded_threads |= thread_fault.state != ThreadHealthState::HEALTHY;
            if (health.num_processes < drone::ipc::kMaxTrackedProcesses) {
                auto& entry = health.processes[health.num_processes];
                drone::util::safe_name_copy(entry.name, name.c_str());
                entry.alive                                = state.alive;
                entry.last_seen_ns                         = state.last_seen_ns;
                health.thread_faults[health.num_processes] = thread_fault;
                health.num_processes++;
            }
            if (!state.alive || thread_fault.state == ThreadHealthState::CRITICAL ||
                thread_fault.state == ThreadHealthState::STALE) {
                const auto& critical_processes = drone::ipc::kFlightCriticalProcesses;
                if (std::find(critical_processes.begin(), critical_processes.end(), name) !=
                    critical_processes.end()) {
                    health.critical_failure = true;
                }
            }
        }

#ifdef HAVE_SYSTEMD
        if (!supervisor && drone::systemd::watchdog_enabled()) {
            drone::monitor::apply_systemd_failures(health, "/run/drone-service-failures",
                                                   "/etc/drone/disabled");
        }
#endif

        // Apply fault-injection overrides (if any).
        {
            drone::ipc::FaultOverrides ovr{};
            if (fault_sub->receive(ovr)) {
                if (ovr.thermal_zone >= 0) {
                    health.thermal_zone = static_cast<uint8_t>(ovr.thermal_zone);
                }
                if (ovr.cpu_temp_override >= 0.0f) {
                    health.cpu_temp_c = ovr.cpu_temp_override;
                    health.max_temp_c = ovr.cpu_temp_override;
                }
            }
        }

        // ── Supervisor tick: reap zombies, detect deaths, restart ─
        // Must run BEFORE publish so stack_status/total_restarts are current.
        if (supervisor) {
            supervisor->set_thermal_zone(health.thermal_zone);
            supervisor->tick();
            health.stack_status   = static_cast<uint8_t>(supervisor->compute_stack_status());
            health.total_restarts = supervisor->total_restarts();
        }
        using drone::util::StackStatus;
        if (health.critical_failure) {
            health.stack_status = static_cast<uint8_t>(StackStatus::CRITICAL);
        } else if (degraded_threads) {
            health.stack_status = std::max(health.stack_status,
                                           static_cast<uint8_t>(StackStatus::DEGRADED));
        }

        health_pub->publish(health);

        // Log summary
        if (tick % 5 == 0) {
            const char* status_str = "NOMINAL";
            if (health.thermal_zone == 1)
                status_str = "WARM";
            else if (health.thermal_zone == 2)
                status_str = "WARNING";
            else if (health.thermal_zone == 3)
                status_str = "CRITICAL";

            DRONE_LOG_INFO(
                "[SysMon] CPU={:.1f}% MEM={:.1f}% TEMP={:.1f}C "
                "DISK={:.0f}% BATT={:.0f}% thermal_zone={} stack={} => {}",
                health.cpu_usage_percent, health.memory_usage_percent, health.cpu_temp_c,
                health.disk_usage_percent, battery, health.thermal_zone,
                drone::util::to_string(static_cast<drone::util::StackStatus>(health.stack_status)),
                status_str);
        }

        thread_health_publisher.publish_snapshot();

        // Log IPC latency summaries
        if (fc_sub) fc_sub->log_latency_if_due();
        if (fault_sub) fault_sub->log_latency_if_due();

        std::this_thread::sleep_for(std::chrono::milliseconds(loop_sleep_ms));
    }

    // ── Shutdown ─────────────────────────────────────────────
    drone::systemd::notify_stopping();
    if (supervisor) {
        DRONE_LOG_INFO("[Supervisor] Stopping all child processes...");
        supervisor->stop_all();
        DRONE_LOG_INFO("[Supervisor] All children stopped");
    }

    DRONE_LOG_INFO("=== System Monitor stopped ===");
    return 0;
}
