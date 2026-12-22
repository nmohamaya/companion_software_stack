#pragma once

#include "slam/vio_types.h"
#include "util/triple_buffer.h"

#include <optional>
#include <utility>

namespace drone::slam {

struct PoseHealthSummary {
    Eigen::Vector3d position;
    uint32_t        quality;
    VIOHealth       health;
};

/// The publisher and health logger each have their own single-consumer buffer.
class PoseHandoff {
public:
    // The producer writes only after VIO initialization.
    void write(const Pose& pose, VIOHealth health) {
        buffer_.write(pose);
        health_buffer_.write({pose.position, pose.quality, health});
    }

    /// Before the first write, returns nullptr. Between writes, the publisher
    /// keeps sending the same pose at its own rate with its original timestamp.
    /// The returned pose is owned by the consumer and valid until its next call.
    [[nodiscard]] const Pose* latest() {
        if (auto pose = buffer_.read()) {
            latest_ = std::move(*pose);
        }
        return latest_ ? &*latest_ : nullptr;
    }

    /// Called only by the main thread.
    [[nodiscard]] std::optional<PoseHealthSummary> read_health() { return health_buffer_.read(); }

private:
    drone::TripleBuffer<Pose>              buffer_;
    drone::TripleBuffer<PoseHealthSummary> health_buffer_;
    std::optional<Pose>                    latest_;
};

}  // namespace drone::slam
