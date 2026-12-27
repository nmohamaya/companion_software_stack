#include "planner/gazebo_progress_clock.h"

#include <atomic>
#include <chrono>
#include <future>
#include <string>
#include <thread>

#include <gtest/gtest.h>
#include <unistd.h>

namespace {

using drone::planner::GazeboProgressClock;
using namespace std::chrono_literals;

std::string test_topic(const char* name) {
    return "/test/gazebo_progress_clock/" + std::to_string(getpid()) + "/" + name;
}

TEST(GazeboProgressClockTest, FirstSampleWaitTimesOutWithoutPublisher) {
    GazeboProgressClock clock;
    ASSERT_TRUE(clock.subscribe(test_topic("absent")));
    EXPECT_FALSE(clock.wait_for_first_sample(50ms));
    EXPECT_FALSE(clock.latest());
}

TEST(GazeboProgressClockTest, FirstSampleWaitAcceptsDelayedPublisher) {
    const auto          topic = test_topic("delayed");
    GazeboProgressClock clock;
    ASSERT_TRUE(clock.subscribe(topic));
    ASSERT_FALSE(clock.latest());

    std::atomic<bool> stop{false};
    auto              publish = std::async(std::launch::async, [&] {
        std::this_thread::sleep_for(40ms);
        gz::transport::Node node;
        auto                publisher = node.Advertise<gz::msgs::WorldStatistics>(topic);
        if (!publisher) return false;

        gz::msgs::WorldStatistics stats;
        stats.mutable_sim_time()->set_sec(3);
        while (!stop.load()) {
            if (!publisher.Publish(stats)) return false;
            std::this_thread::sleep_for(10ms);
        }
        return true;
    });

    const bool ready = clock.wait_for_first_sample(3s);
    stop.store(true);
    ASSERT_TRUE(publish.get());
    ASSERT_TRUE(ready);
    EXPECT_EQ(clock.latest(), GazeboProgressClock::Clock::time_point{3s});
}

}  // namespace
