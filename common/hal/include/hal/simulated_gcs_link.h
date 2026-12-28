// common/hal/include/hal/simulated_gcs_link.h
// Simulated GCS link backend.
// Thread-safe: all mutable state guarded by mutex.
#pragma once
#include "hal/igcs_link.h"
#include "util/iclock.h"
#include "util/ilogger.h"

#include <chrono>
#include <cmath>
#include <mutex>
#include <stdexcept>

namespace drone::hal {

class SimulatedGCSLink : public IGCSLink {
public:
    static constexpr double kDefaultRtlAfterS = 300.0;

    explicit SimulatedGCSLink(double rtl_after_s = kDefaultRtlAfterS) : rtl_after_s_(rtl_after_s) {
        if (!std::isfinite(rtl_after_s_) || rtl_after_s_ < 0.0) {
            throw std::invalid_argument("simulated_rtl_after_s must be finite and nonnegative");
        }
    }

    bool open(const std::string& addr, int port) override {
        std::lock_guard<std::mutex> lock(mtx_);
        (void)addr;
        (void)port;
        DRONE_LOG_INFO("[SimulatedGCSLink] Simulated UDP link {}:{}", addr, port);
        connected_  = true;
        start_time_ = drone::util::get_clock().now();
        return true;
    }

    void close() override {
        std::lock_guard<std::mutex> lock(mtx_);
        connected_ = false;
        DRONE_LOG_INFO("[SimulatedGCSLink] Closed");
    }

    bool is_connected() const override {
        std::lock_guard<std::mutex> lock(mtx_);
        return connected_;
    }

    bool send_telemetry(float lat, float lon, float alt, float battery, uint8_t state) override {
        std::lock_guard<std::mutex> lock(mtx_);
        if (!connected_) return false;
        telem_count_++;
        if (telem_count_ % 50 == 0) {
            DRONE_LOG_DEBUG("[SimulatedGCSLink] Telemetry #{}: pos=({:.4f},{:.4f},{:.1f}) "
                            "batt={:.0f}% state={}",
                            telem_count_, lat, lon, alt, battery, state);
        }
        return true;
    }

    GCSCommand poll_command() override {
        std::lock_guard<std::mutex> lock(mtx_);
        if (!connected_ || rtl_sent_ || rtl_after_s_ == 0.0) return {};

        const auto now     = drone::util::get_clock().now();
        const auto elapsed = std::chrono::duration<double>(now - start_time_).count();
        if (elapsed <= rtl_after_s_) return {};

        GCSCommand cmd{};
        cmd.type         = GCSCommandType::RTL;
        cmd.timestamp_ns = static_cast<uint64_t>(
            std::chrono::duration_cast<std::chrono::nanoseconds>(now.time_since_epoch()).count());
        cmd.valid = true;
        rtl_sent_ = true;
        DRONE_LOG_INFO("[SimulatedGCSLink] Simulated RTL command from GCS");
        return cmd;
    }

    std::string name() const override { return "SimulatedGCSLink"; }

private:
    const double                          rtl_after_s_;
    mutable std::mutex                    mtx_;
    bool                                  connected_{false};
    bool                                  rtl_sent_{false};
    uint64_t                              telem_count_{0};
    std::chrono::steady_clock::time_point start_time_;
};

}  // namespace drone::hal
