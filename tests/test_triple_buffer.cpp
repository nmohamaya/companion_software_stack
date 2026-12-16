// tests/test_triple_buffer.cpp
// Unit tests for TripleBuffer lock-free single-producer single-consumer latest-value handoff.
#include "util/triple_buffer.h"

#include <atomic>
#include <chrono>
#include <future>
#include <string>
#include <thread>
#include <vector>

#include <gtest/gtest.h>

using drone::TripleBuffer;

TEST(TripleBufferTest, WriteAndRead) {
    TripleBuffer<int> buf;
    buf.write(42);

    auto v = buf.read();
    ASSERT_TRUE(v.has_value());
    EXPECT_EQ(*v, 42);
}

TEST(TripleBufferTest, ReadReturnsNulloptWhenEmpty) {
    TripleBuffer<int> buf;
    auto              v = buf.read();
    EXPECT_FALSE(v.has_value());
}

TEST(TripleBufferTest, OverwriteKeepsLatest) {
    TripleBuffer<int> buf;
    buf.write(10);
    buf.write(20);
    buf.write(30);

    auto v = buf.read();
    ASSERT_TRUE(v.has_value());
    EXPECT_EQ(*v, 30);
}

TEST(TripleBufferTest, ReadClearsNewFlag) {
    TripleBuffer<int> buf;
    buf.write(1);

    auto v1 = buf.read();
    ASSERT_TRUE(v1.has_value());
    EXPECT_EQ(*v1, 1);

    // Second read without intervening write returns nullopt
    auto v2 = buf.read();
    EXPECT_FALSE(v2.has_value());
}

TEST(TripleBufferTest, WriteCountTracking) {
    TripleBuffer<int> buf;
    EXPECT_EQ(buf.write_count(), 0u);

    buf.write(1);
    EXPECT_EQ(buf.write_count(), 1u);

    buf.write(2);
    buf.write(3);
    EXPECT_EQ(buf.write_count(), 3u);
}

TEST(TripleBufferTest, ReadCountTracking) {
    TripleBuffer<int> buf;
    EXPECT_EQ(buf.read_count(), 0u);

    buf.write(1);
    (void)buf.read();
    EXPECT_EQ(buf.read_count(), 1u);

    // Failed read (no new data) does not increment
    (void)buf.read();
    EXPECT_EQ(buf.read_count(), 1u);

    buf.write(2);
    (void)buf.read();
    EXPECT_EQ(buf.read_count(), 2u);
}

TEST(TripleBufferTest, MoveSemantics) {
    TripleBuffer<std::vector<std::string>> buf;

    std::vector<std::string> payload = {"hello", "world", "test"};
    buf.write(std::move(payload));

    auto v = buf.read();
    ASSERT_TRUE(v.has_value());
    ASSERT_EQ(v->size(), 3u);
    EXPECT_EQ((*v)[0], "hello");
    EXPECT_EQ((*v)[1], "world");
    EXPECT_EQ((*v)[2], "test");
}

TEST(TripleBufferTest, NonTriviallyCopyable) {
    // std::vector<std::string> is non-trivially copyable — TripleBuffer
    // must handle it correctly (unlike Zenoh SHM zero-copy).
    TripleBuffer<std::vector<std::string>> buf;

    for (int i = 0; i < 100; ++i) {
        std::vector<std::string> v;
        v.push_back("item_" + std::to_string(i));
        buf.write(std::move(v));
    }

    auto v = buf.read();
    ASSERT_TRUE(v.has_value());
    ASSERT_EQ(v->size(), 1u);
    EXPECT_EQ((*v)[0], "item_99");
}

TEST(TripleBufferTest, ConcurrentProducerConsumer) {
    TripleBuffer<uint64_t> buf;
    constexpr uint64_t     COUNT = 100000;
    std::atomic<bool>      done{false};
    std::atomic<uint64_t>  last_read{0};

    std::thread producer([&]() {
        for (uint64_t i = 1; i <= COUNT; ++i) {
            buf.write(i);
        }
        done.store(true, std::memory_order_release);
    });

    std::thread consumer([&]() {
        uint64_t prev = 0;
        while (true) {
            auto v = buf.read();
            if (v.has_value()) {
                // Values must be monotonically increasing (latest-value semantics
                // means we may skip values, but never go backwards)
                EXPECT_GT(*v, prev);
                prev = *v;
            } else if (done.load(std::memory_order_acquire)) {
                // Producer finished — try one final read to drain latest
                auto final_v = buf.read();
                if (final_v.has_value()) {
                    EXPECT_GT(*final_v, prev);
                    prev = *final_v;
                }
                break;
            } else {
                std::this_thread::yield();
            }
        }
        last_read.store(prev, std::memory_order_relaxed);
    });

    producer.join();
    consumer.join();

    // Last value read should be the final written value
    EXPECT_EQ(last_read.load(), COUNT);
    EXPECT_EQ(buf.write_count(), COUNT);
    EXPECT_GT(buf.read_count(), 0u);
}

TEST(TripleBufferTest, HighContentionStress) {
    // Producer at max rate, consumer at ~1kHz. Uses a start barrier to ensure
    // both threads are running before work begins, and a minimum runtime to
    // prevent the producer from finishing before the consumer is scheduled.
    // This was flaky on CI (ctest -j$(nproc)) because the producer could
    // blast 50K writes before the consumer got a single timeslice.
    TripleBuffer<uint64_t> buf;
    std::atomic<bool>      start{false};
    std::atomic<bool>      stop{false};
    std::atomic<uint64_t>  consumer_reads{0};
    constexpr auto         kMinRunTime = std::chrono::milliseconds(50);

    std::thread producer([&]() {
        // Wait for start barrier
        while (!start.load(std::memory_order_acquire)) {
            std::this_thread::yield();
        }
        // Write continuously until stop is signalled
        uint64_t i = 0;
        while (!stop.load(std::memory_order_acquire)) {
            buf.write(++i);
            // Yield occasionally to let consumer run on single-core CI
            if ((i & 0xFF) == 0) std::this_thread::yield();
        }
    });

    std::thread consumer([&]() {
        // Wait for start barrier
        while (!start.load(std::memory_order_acquire)) {
            std::this_thread::yield();
        }
        uint64_t prev = 0;
        while (!stop.load(std::memory_order_acquire)) {
            auto v = buf.read();
            if (v.has_value()) {
                // Monotonically increasing — no corruption
                EXPECT_GT(*v, prev);
                prev = *v;
                consumer_reads.fetch_add(1, std::memory_order_relaxed);
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        // Drain final value
        auto final_v = buf.read();
        if (final_v.has_value()) {
            EXPECT_GT(*final_v, prev);
            consumer_reads.fetch_add(1, std::memory_order_relaxed);
        }
    });

    // Start both threads simultaneously
    start.store(true, std::memory_order_release);

    // Run for at least kMinRunTime, or until consumer has read something
    auto deadline = std::chrono::steady_clock::now() + kMinRunTime;
    while (std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }

    stop.store(true, std::memory_order_release);
    producer.join();
    consumer.join();

    // Consumer must have read at least once in 50ms
    EXPECT_GT(consumer_reads.load(), 0u);
    // Producer must have written many values
    EXPECT_GT(buf.write_count(), 100u);
}

namespace {

struct ReadGate {
    std::promise<void> entered;
    std::future<void>  writes_finished;
};

struct SlowReadPayload {
    int       first = 0;
    int       last  = 0;
    ReadGate* gate  = nullptr;

    SlowReadPayload() = default;
    explicit SlowReadPayload(int value, ReadGate* read_gate = nullptr)
        : first(value), last(value), gate(read_gate) {}

    SlowReadPayload(SlowReadPayload&& other) : first(other.first) {
        if (other.gate) {
            auto* read_gate = other.gate;
            read_gate->entered.set_value();
            read_gate->writes_finished.wait();
        }
        last = other.last;
    }

    SlowReadPayload& operator=(SlowReadPayload&&) = default;
};

}  // namespace

TEST(TripleBufferTest, ProducerCannotOverwriteSlotWhileConsumerMovesItsValue) {
    TripleBuffer<SlowReadPayload> buffer;
    std::promise<void>            writes_finished;
    ReadGate                      gate;
    gate.writes_finished = writes_finished.get_future();
    auto read_entered    = gate.entered.get_future();
    buffer.write(SlowReadPayload(1, &gate));

    std::thread producer([&] {
        if (read_entered.wait_for(std::chrono::seconds(5)) == std::future_status::ready) {
            // Rotate the write and latest slots repeatedly while the read
            // slot is held by the consumer.
            for (int value = 2; value <= 100; ++value) {
                buffer.write(SlowReadPayload(value));
            }
        }
        writes_finished.set_value();
    });

    auto initial = buffer.read();
    producer.join();
    ASSERT_TRUE(initial.has_value());
    EXPECT_EQ(initial->first, 1);
    EXPECT_EQ(initial->last, 1);
    EXPECT_EQ(buffer.write_count(), 100u);

    auto latest = buffer.read();
    ASSERT_TRUE(latest.has_value());
    EXPECT_EQ(latest->first, 100);
    EXPECT_EQ(latest->last, 100);
}
