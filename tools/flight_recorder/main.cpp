#include "ipc/message_bus_factory.h"
#include "recorder/flight_recorder.h"
#include "util/arg_parser.h"
#include "util/config.h"
#include "util/log_config.h"
#include "util/signal_handler.h"

#include <atomic>
#include <chrono>
#include <cstdint>
#include <memory>
#include <string>
#include <thread>
#include <tuple>

namespace {

namespace ipc = drone::ipc;
using drone::recorder::FlightRecorder;
using ipc::WireMessageType;

template<typename T>
class RecordedTopic {
public:
    RecordedTopic(ipc::MessageBus& bus, const char* topic, WireMessageType type)
        : subscriber_(bus.subscribe<T>(topic)), topic_(topic), type_(type) {}

    [[nodiscard]] bool ready() const { return subscriber_->is_connected(); }

    void capture(FlightRecorder& recorder) {
        T        message{};
        uint64_t received_at = 0;
        if (subscriber_->receive(message, &received_at) && received_at != last_received_at_) {
            last_received_at_ = received_at;
            recorder.record(topic_, type_, message, sequence_++);
        }
    }

private:
    std::unique_ptr<ipc::ISubscriber<T>> subscriber_;
    std::string                          topic_;
    WireMessageType                      type_;
    uint64_t                             last_received_at_ = 0;
    uint32_t                             sequence_         = 0;
};

bool flush_recording(FlightRecorder& recorder) {
    const auto records = recorder.entry_count();
    if (records == 0) return true;
    const auto path = recorder.flush();
    if (path.empty()) {
        DRONE_LOG_ERROR("Could not write {} flight records", records);
        return false;
    }
    DRONE_LOG_INFO("Wrote {} flight records to {}", records, path);
    return true;
}

}  // namespace

int main(int argc, char* argv[]) {
    const auto args = parse_args(argc, argv, "flight_recorder");
    if (args.help) return 0;
    LogConfig::init("flight_recorder", LogConfig::resolve_log_dir(), args.log_level,
                    args.json_logs);

    drone::Config cfg;
    if (!cfg.load(args.config_path)) return 1;
    if (!cfg.get<bool>(drone::cfg_key::recorder::ENABLED, false)) return 0;

    static std::atomic<bool> running{true};
    SignalHandler::install(running);
    auto bus    = ipc::create_message_bus(cfg);
    auto topics = std::tuple{
        RecordedTopic<ipc::Pose>(bus, ipc::topics::SLAM_POSE, WireMessageType::SLAM_POSE),
        RecordedTopic<ipc::DetectedObjectList>(bus, ipc::topics::DETECTED_OBJECTS,
                                               WireMessageType::DETECTIONS),
        RecordedTopic<ipc::FCState>(bus, ipc::topics::FC_STATE, WireMessageType::FC_STATE),
        RecordedTopic<ipc::TrajectoryCmd>(bus, ipc::topics::TRAJECTORY_CMD,
                                          WireMessageType::TRAJECTORY_CMD),
        RecordedTopic<ipc::SystemHealth>(bus, ipc::topics::SYSTEM_HEALTH,
                                         WireMessageType::SYSTEM_HEALTH),
        RecordedTopic<ipc::PayloadStatus>(bus, ipc::topics::PAYLOAD_STATUS,
                                          WireMessageType::PAYLOAD_STATUS)};
    auto mission = bus.subscribe<ipc::MissionStatus>(ipc::topics::MISSION_STATUS);
    if (!mission->is_connected() ||
        !std::apply([](const auto&... topic) { return (topic.ready() && ...); }, topics)) {
        DRONE_LOG_ERROR("Could not subscribe to flight recorder topics");
        return 1;
    }

    FlightRecorder recorder(cfg);
    recorder.start();
    uint32_t previous_faults = 0;
    bool     write_failed    = false;
    while (running.load(std::memory_order_relaxed)) {
        std::apply([&](auto&... topic) { (topic.capture(recorder), ...); }, topics);
        ipc::MissionStatus status{};
        if (mission->receive(status)) {
            if ((status.active_faults & ~previous_faults) != 0 && !flush_recording(recorder)) {
                write_failed = true;
            }
            previous_faults = status.active_faults;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    recorder.stop();
    const bool final_flush_ok = flush_recording(recorder);
    return write_failed || !final_flush_ok ? 1 : 0;
}
