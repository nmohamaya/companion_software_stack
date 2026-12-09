#pragma once

#include "util/iclock.h"

#include <chrono>

namespace drone::perception {

/// Construct when an upstream stage stops and the local drain begins.
class DrainDeadline {
public:
    explicit DrainDeadline(std::chrono::milliseconds timeout)
        : deadline_(util::get_clock().now() + timeout) {}

    [[nodiscard]] bool expired() const { return util::get_clock().now() >= deadline_; }

private:
    std::chrono::steady_clock::time_point deadline_;
};

}  // namespace drone::perception
