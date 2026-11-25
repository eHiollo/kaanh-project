#pragma once
#include <array>
#include <atomic>
#include <cstdint>
#include <filesystem>
#include <mutex>
#include <memory>
#include <string>
#include <thread>
#include <vector>

namespace runtime_log {
constexpr std::size_t max_axes = 32;
constexpr std::size_t ring_capacity = 4096;
struct Axis {
    // Bits 0..6: actual pos/vel/torque/current, target pos/vel/torque.
    // Bits 7..11: control/status word, command/display mode, RT error code.
    std::uint32_t valid = 0, link = 0; // link: online=1, operational=2, virtual=4
    double actual_pos=0, actual_vel=0, actual_torque=0, actual_current=0;
    double target_pos=0, target_vel=0, target_torque=0;
    std::uint16_t control_word=0, status_word=0, error_code=0;
    std::uint8_t command_mode=0, display_mode=0;
};
struct Sample {
    std::uint64_t cycle=0, monotonic_ns=0, interval_ns=0, dropped=0;
    std::int32_t robot_status=0, op_mode=0, activate=0, motion=0, controller_error=0;
    std::uint32_t valid=0, axis_count=0, bus_link=0, slaves_responding=0;
    std::array<char,192> error_message{};
    std::array<Axis, max_axes> axes{};
};
struct Config {
    std::filesystem::path directory="log/robot_state";
    std::uint64_t segment_bytes=64ULL*1024*1024, total_bytes=10ULL*1024*1024*1024;
    std::uint64_t sync_ms=100, heartbeat_ms=5000;
};
enum class Stop : unsigned { none, disconnected, heartbeat_timeout, shutdown, io_error, capacity, sampling_error };
const char* stop_name(Stop) noexcept;
std::uint64_t monotonic_ns() noexcept;
// All wire values are little endian. Records: RLG1 + payload length + type +
// CRC32(type_le + payload). Types: 1 metadata JSON, 2 sample, 3 checkpoint JSON,
// 4 segment end JSON, 5 session end JSON, 6 state-change event JSON.
// No native structs/padding on disk.
struct Recovery {
    std::uint64_t records=0, samples=0, valid_bytes=0, trailing_bytes=0;
    bool segment_complete=false, session_complete=false;
    std::string issue;
};
Recovery inspect(const std::filesystem::path&);

class Recorder {
public:
    explicit Recorder(Config config={});
    ~Recorder();
    Recorder(const Recorder&)=delete;
    // NRT only. Metadata must be a JSON object. Repeated start is idempotent.
    std::string start(const std::string& metadata);
    void touch() noexcept;
    void request_stop(Stop reason) noexcept;
    void shutdown();
    bool active() const noexcept { return active_.load(std::memory_order_acquire); }
    std::uint64_t token() const noexcept { return active()?generation_.load(std::memory_order_acquire):0; }
    // Single RT producer only: no allocation, locks, system calls, or IO.
    void submit(const Sample&, std::uint64_t token=0) noexcept;
    void sampling_failed() noexcept;
    std::string status();
    std::uint64_t dropped() const noexcept { return dropped_.load(); }
private:
    void run() noexcept;
    void write_record(std::uint32_t type, const std::vector<std::uint8_t>&);
    void write_json(std::uint32_t type, const std::string&);
    void sync();
    void open_segment();
    void finish();
    void fail(const std::string&, Stop) noexcept;
    void recover_existing();
    Config config_;
    std::unique_ptr<Sample[]> ring_{new Sample[ring_capacity]{}};
    alignas(64) std::atomic<std::uint64_t> head_{0};
    alignas(64) std::atomic<std::uint64_t> tail_{0};
    std::atomic<unsigned> in_flight_{0};
    std::atomic<bool> active_{false}, quit_{false}, urgent_{false};
    std::atomic<std::uint64_t> dropped_{0}, attempted_{0}, heartbeat_ns_{0};
    std::atomic<std::uint64_t> generation_{0};
    std::uint64_t previous_sample_ns_=0;
    std::atomic<Stop> reason_{Stop::none};
    std::mutex mutex_;
    std::thread writer_;
    int fd_=-1, dir_fd_=-1;
    unsigned segment_=0;
    std::uint64_t file_bytes_=0, used_bytes_=0, written_=0, synced_=0, last_cycle_=0, synced_cycle_=0, last_sync_ns_=0;
    bool dirty_=false;
    std::string session_, metadata_, error_, last_path_;
    std::int32_t previous_error_=0, previous_status_=0;
    std::array<std::uint16_t,max_axes> previous_axis_status_{}, previous_axis_error_{};
    std::array<std::uint32_t,max_axes> previous_axis_link_{};
    std::uint32_t previous_bus_link_=0;
};
}
