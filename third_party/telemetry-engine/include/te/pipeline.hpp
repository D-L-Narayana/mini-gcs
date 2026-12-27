#pragma once
// Pipeline: the multithreaded telemetry path.
//
//   link thread            parser thread              dispatcher thread         logger thread
//   -----------            -------------              -----------------         -------------
//   recv() ──► [chunk ring] ──► Parser ──► [frame ring] ──► VehicleRegistry       [log ring] ──► .tlog
//   (wait-free SPSC)        CRC + framing  (wait-free SPSC)  MsgStats, handlers ▲
//                                  └─────────────────────────────────────────────┘
//
//  * Every hop is a wait-free SPSC ring with pre-allocated slots: no locks and no allocation
//    on the data path. Idle threads spin briefly, yield, then park on a Signal.
//  * Back-pressure: when the dispatcher falls behind, the frame ring fills, the parser stalls,
//    the chunk ring fills and new input is dropped (and counted) at the cheapest point: ingress.
//    The log ring never blocks telemetry; if the disk stalls, log records are dropped and counted.
//  * The receive timestamp is taken once at ingress and travels with each frame, so the
//    ingress→dispatch latency of every frame can be recorded in a histogram.
//  * `threaded = false` runs parser and dispatch synchronously inside push() with no threads at
//    all, for single-threaded targets (WebAssembly) and deterministic unit tests.

#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "te/histogram.hpp"
#include "te/mavlink/frame.hpp"
#include "te/mavlink/parser.hpp"
#include "te/msg_stats.hpp"
#include "te/seqlock.hpp"
#include "te/signal.hpp"
#include "te/spsc_ring.hpp"
#include "te/tlog.hpp"
#include "te/vehicle_state.hpp"

namespace te {

/// One block of received bytes (sized for a full Ethernet-MTU datagram) plus its timestamp.
struct Chunk {
    static constexpr std::size_t kCapacity = 2048 - sizeof(std::uint64_t) - sizeof(std::uint32_t) - 4;
    std::uint64_t rx_time_ns = 0;
    std::uint32_t len = 0;
    std::uint8_t data[kCapacity];
};

struct PipelineConfig {
    bool threaded = true;
    std::size_t chunk_ring_capacity = 1024;
    std::size_t frame_ring_capacity = 8192;
    std::size_t log_ring_capacity = 8192;
    std::string tlog_path;                             ///< empty: logging disabled
    bool record_latency = true;
    int spin_iterations = 2000;                        ///< busy-polls before yielding
    int yield_iterations = 32;                         ///< yields before parking
    std::chrono::microseconds park_timeout{2000};      ///< upper bound for one park
    std::chrono::milliseconds stale_flush_after{100};  ///< idle time before a stuck partial frame is abandoned
};

struct PipelineStats {
    std::uint64_t bytes_in = 0;
    std::uint64_t chunks_in = 0;
    std::uint64_t chunks_dropped = 0;   ///< ingress drops caused by back-pressure
    std::uint64_t bytes_dropped = 0;
    std::uint64_t frames_parsed = 0;
    std::uint64_t frames_dispatched = 0;
    std::uint64_t crc_errors = 0;
    std::uint64_t unknown_ids = 0;
    std::uint64_t garbage_bytes = 0;
    std::uint64_t log_records = 0;
    std::uint64_t log_dropped = 0;
    std::size_t chunk_queue_depth = 0;
    std::size_t frame_queue_depth = 0;
};

class Pipeline {
public:
    using FrameHandler = std::function<void(const mavlink::Frame&)>;

    explicit Pipeline(PipelineConfig config = PipelineConfig());
    ~Pipeline();
    Pipeline(const Pipeline&) = delete;
    Pipeline& operator=(const Pipeline&) = delete;

    /// Registers a handler that is called for every frame (on the dispatcher thread in threaded
    /// mode). Must be called before start().
    void subscribe(FrameHandler handler);

    void start();
    /// Drains everything already accepted, then joins the worker threads. Idempotent.
    void stop();
    bool running() const noexcept { return running_.load(std::memory_order_acquire); }

    // ---- ingress: exactly one thread may call these ---------------------------------------------

    /// Copies bytes into the pipeline. Returns false if any part had to be dropped.
    bool push(const std::uint8_t* data, std::size_t n);

    /// Zero-copy ingress: write up to Chunk::kCapacity bytes into the returned chunk's data and
    /// then call commit_chunk(). Returns nullptr when the pipeline is saturated.
    Chunk* begin_chunk() noexcept;
    void commit_chunk(std::size_t len);
    /// Records input the caller had to discard because begin_chunk() returned nullptr.
    void count_drop(std::size_t bytes) noexcept;

    /// Inline mode only: call when the link has been quiet so stale partial frames are released.
    void poll_idle();

    // ---- observers: any thread -------------------------------------------------------------------

    const VehicleRegistry& vehicles() const noexcept { return registry_; }
    const MsgStats& msg_stats() const noexcept { return msg_stats_; }
    const LatencyHistogram& latency() const noexcept { return latency_; }
    LatencyHistogram& latency() noexcept { return latency_; }
    PipelineStats stats() const noexcept;
    const PipelineConfig& config() const noexcept { return config_; }

    /// Monotonic clock used for rx_time_ns.
    static std::uint64_t now_ns() noexcept {
        return static_cast<std::uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(
                                              std::chrono::steady_clock::now().time_since_epoch())
                                              .count());
    }

private:
    struct LogRecord {
        std::uint64_t rx_time_ns = 0;
        std::uint16_t len = 0;
        std::uint8_t data[mavlink::kMaxFrameLen];
    };

    void parser_loop();
    void dispatcher_loop();
    void logger_loop();
    void dispatch(const mavlink::Frame& frame);
    void on_parsed_threaded(const mavlink::FrameView& view, std::uint64_t rx_time_ns);
    void on_parsed_inline(const mavlink::FrameView& view, std::uint64_t rx_time_ns);
    void publish_parser_stats();
    std::uint64_t to_unix_us(std::uint64_t steady_ns) const noexcept;

    const PipelineConfig config_;
    std::vector<FrameHandler> handlers_;

    mavlink::Parser parser_;
    VehicleRegistry registry_;
    MsgStats msg_stats_;
    LatencyHistogram latency_;
    TlogWriter tlog_;
    std::int64_t unix_offset_ns_ = 0;  ///< system_clock - steady_clock at start()

    std::unique_ptr<SpscRing<Chunk>> chunks_;
    std::unique_ptr<SpscRing<mavlink::Frame>> frames_;
    std::unique_ptr<SpscRing<LogRecord>> log_;
    Signal chunk_signal_;
    Signal frame_signal_;
    Signal log_signal_;

    std::thread parser_thread_;
    std::thread dispatcher_thread_;
    std::thread logger_thread_;
    std::atomic<bool> running_{false};
    std::atomic<bool> stop_requested_{false};
    std::atomic<bool> parser_done_{false};

    // counters (each written by exactly one thread, read by anyone)
    std::atomic<std::uint64_t> bytes_in_{0};
    std::atomic<std::uint64_t> chunks_in_{0};
    std::atomic<std::uint64_t> chunks_dropped_{0};
    std::atomic<std::uint64_t> bytes_dropped_{0};
    std::atomic<std::uint64_t> frames_dispatched_{0};
    std::atomic<std::uint64_t> log_records_{0};
    std::atomic<std::uint64_t> log_dropped_{0};
    SeqLock<mavlink::ParserStats> parser_stats_;
    std::uint64_t last_input_ns_ = 0;  ///< inline mode: time of the last push()
    std::unique_ptr<Chunk> inline_chunk_;  ///< inline mode: scratch chunk for begin_chunk()
};

}  // namespace te
