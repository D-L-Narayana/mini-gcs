#include "te/pipeline.hpp"

#include <algorithm>
#include <cstring>
#include <utility>

namespace te {

using mavlink::Frame;
using mavlink::FrameView;

Pipeline::Pipeline(PipelineConfig config) : config_(std::move(config)) {
    if (config_.threaded) {
        chunks_ = std::make_unique<SpscRing<Chunk>>(config_.chunk_ring_capacity);
        frames_ = std::make_unique<SpscRing<Frame>>(config_.frame_ring_capacity);
        if (!config_.tlog_path.empty()) log_ = std::make_unique<SpscRing<LogRecord>>(config_.log_ring_capacity);
    } else {
        inline_chunk_ = std::make_unique<Chunk>();
    }
}

Pipeline::~Pipeline() { stop(); }

void Pipeline::subscribe(FrameHandler handler) { handlers_.push_back(std::move(handler)); }

void Pipeline::start() {
    if (running_.exchange(true, std::memory_order_acq_rel)) return;
    stop_requested_.store(false, std::memory_order_release);
    parser_done_.store(false, std::memory_order_release);
    const auto wall = std::chrono::duration_cast<std::chrono::nanoseconds>(
                          std::chrono::system_clock::now().time_since_epoch())
                          .count();
    unix_offset_ns_ = static_cast<std::int64_t>(wall) - static_cast<std::int64_t>(now_ns());
    if (!config_.tlog_path.empty()) tlog_.open(config_.tlog_path);
    if (config_.threaded) {
        dispatcher_thread_ = std::thread([this] { dispatcher_loop(); });
        if (log_) logger_thread_ = std::thread([this] { logger_loop(); });
        parser_thread_ = std::thread([this] { parser_loop(); });
    }
}

void Pipeline::stop() {
    if (!running_.exchange(false, std::memory_order_acq_rel)) return;
    if (config_.threaded) {
        stop_requested_.store(true, std::memory_order_release);
        chunk_signal_.notify();
        if (parser_thread_.joinable()) parser_thread_.join();  // drains the chunk ring first
        frame_signal_.notify();
        log_signal_.notify();
        if (dispatcher_thread_.joinable()) dispatcher_thread_.join();
        if (logger_thread_.joinable()) logger_thread_.join();
    }
    tlog_.close();
}

std::uint64_t Pipeline::to_unix_us(std::uint64_t steady_ns) const noexcept {
    return static_cast<std::uint64_t>(static_cast<std::int64_t>(steady_ns) + unix_offset_ns_) / 1000u;
}

// ---- ingress -------------------------------------------------------------------------------------

bool Pipeline::push(const std::uint8_t* data, std::size_t n) {
    if (!running_.load(std::memory_order_acquire)) return false;
    if (!config_.threaded) {
        const std::uint64_t rx = now_ns();
        bytes_in_.store(bytes_in_.load(std::memory_order_relaxed) + n, std::memory_order_relaxed);
        chunks_in_.store(chunks_in_.load(std::memory_order_relaxed) + 1, std::memory_order_relaxed);
        parser_.feed(data, n, [this, rx](const FrameView& v) { on_parsed_inline(v, rx); });
        last_input_ns_ = rx;
        publish_parser_stats();
        return true;
    }
    while (n != 0) {
        Chunk* c = chunks_->try_begin_push();
        if (c == nullptr) {
            chunks_dropped_.store(chunks_dropped_.load(std::memory_order_relaxed) + 1, std::memory_order_relaxed);
            bytes_dropped_.store(bytes_dropped_.load(std::memory_order_relaxed) + n, std::memory_order_relaxed);
            chunk_signal_.notify();
            return false;
        }
        const std::size_t take = std::min(n, Chunk::kCapacity);
        std::memcpy(c->data, data, take);
        commit_chunk(take);
        data += take;
        n -= take;
    }
    return true;
}

Chunk* Pipeline::begin_chunk() noexcept {
    if (!config_.threaded) return inline_chunk_.get();
    return chunks_->try_begin_push();  // nullptr: saturated right now; the caller decides to retry or drop
}

void Pipeline::count_drop(std::size_t bytes) noexcept {
    chunks_dropped_.store(chunks_dropped_.load(std::memory_order_relaxed) + 1, std::memory_order_relaxed);
    bytes_dropped_.store(bytes_dropped_.load(std::memory_order_relaxed) + bytes, std::memory_order_relaxed);
}

void Pipeline::commit_chunk(std::size_t len) {
    if (!config_.threaded) {
        push(inline_chunk_->data, len);
        return;
    }
    Chunk* c = chunks_->try_begin_push();  // same slot begin_chunk()/push() handed out
    if (c == nullptr) return;
    c->len = static_cast<std::uint32_t>(len);
    c->rx_time_ns = now_ns();
    chunks_->commit_push();
    bytes_in_.store(bytes_in_.load(std::memory_order_relaxed) + len, std::memory_order_relaxed);
    chunks_in_.store(chunks_in_.load(std::memory_order_relaxed) + 1, std::memory_order_relaxed);
    chunk_signal_.notify();
}

void Pipeline::poll_idle() {
    if (config_.threaded || parser_.pending_bytes() == 0) return;
    const std::uint64_t now = now_ns();
    const std::uint64_t stale_ns =
        static_cast<std::uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(config_.stale_flush_after).count());
    if (now - last_input_ns_ < stale_ns) return;
    parser_.flush_stale([this, now](const FrameView& v) { on_parsed_inline(v, now); });
    last_input_ns_ = now;
    publish_parser_stats();
}

// ---- stage bodies --------------------------------------------------------------------------------

void Pipeline::publish_parser_stats() { parser_stats_.store(parser_.stats()); }

void Pipeline::on_parsed_inline(const FrameView& view, std::uint64_t rx_time_ns) {
    Frame frame;
    view.copy_to(frame);
    frame.rx_time_ns = rx_time_ns;
    dispatch(frame);
    if (tlog_.is_open()) {
        if (tlog_.write(to_unix_us(rx_time_ns), view.data, view.size)) {
            log_records_.store(log_records_.load(std::memory_order_relaxed) + 1, std::memory_order_relaxed);
        }
    }
}

void Pipeline::on_parsed_threaded(const FrameView& view, std::uint64_t rx_time_ns) {
    Frame* slot = frames_->try_begin_push();
    if (slot == nullptr) {
        // Dispatcher is behind: wake it and wait for space (back-pressure towards ingress).
        frame_signal_.notify();
        Backoff backoff(config_.spin_iterations, config_.yield_iterations);
        while ((slot = frames_->try_begin_push()) == nullptr) {
            if (!backoff.spin_or_yield()) std::this_thread::sleep_for(std::chrono::microseconds(50));
        }
    }
    view.copy_to(*slot);
    slot->rx_time_ns = rx_time_ns;
    frames_->commit_push();

    if (log_) {
        LogRecord* rec = log_->try_begin_push();
        if (rec != nullptr) {
            rec->rx_time_ns = rx_time_ns;
            rec->len = view.size;
            mavlink::copy_frame_bytes(rec->data, view.data, view.size);
            log_->commit_push();
        } else {
            log_dropped_.store(log_dropped_.load(std::memory_order_relaxed) + 1, std::memory_order_relaxed);
        }
    }
}

void Pipeline::parser_loop() {
    Backoff backoff(config_.spin_iterations, config_.yield_iterations);
    const std::uint64_t stale_ns =
        static_cast<std::uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(config_.stale_flush_after).count());
    std::uint64_t last_activity_ns = now_ns();
    for (;;) {
        Chunk* c = chunks_->front();
        if (c != nullptr) {
            const std::uint64_t rx = c->rx_time_ns;
            const std::uint64_t frames_before = parser_.stats().frames;
            parser_.feed(c->data, c->len, [this, rx](const FrameView& v) { on_parsed_threaded(v, rx); });
            chunks_->pop();
            last_activity_ns = rx;
            backoff.reset();
            // Once per chunk (not per frame): publish counters and wake the consumers. notify() is a
            // single fence + load when nobody is parked, so this costs nothing under load and keeps
            // the wake-up latency of a parked dispatcher independent of how long the burst is.
            publish_parser_stats();
            if (parser_.stats().frames != frames_before) {
                frame_signal_.notify();
                if (log_) log_signal_.notify();
            }
            continue;
        }
        if (stop_requested_.load(std::memory_order_acquire)) {
            if (chunks_->front() != nullptr) continue;  // a chunk raced with the stop request
            break;
        }
        if (backoff.spin_or_yield()) continue;

        if (parser_.pending_bytes() != 0) {
            const std::uint64_t now = now_ns();
            if (now - last_activity_ns > stale_ns) {
                parser_.flush_stale([this, now](const FrameView& v) { on_parsed_threaded(v, now); });
                last_activity_ns = now;
                publish_parser_stats();
                frame_signal_.notify();
                if (log_) log_signal_.notify();
            }
        }
        chunk_signal_.wait_for(config_.park_timeout, [this] {
            return chunks_->front() != nullptr || stop_requested_.load(std::memory_order_acquire);
        });
    }
    publish_parser_stats();
    parser_done_.store(true, std::memory_order_release);
    frame_signal_.notify();
    log_signal_.notify();
}

void Pipeline::dispatch(const Frame& frame) {
    registry_.on_frame(frame);
    msg_stats_.on_frame(frame);
    for (const FrameHandler& handler : handlers_) handler(frame);
    if (config_.record_latency && config_.threaded) {
        const std::uint64_t now = now_ns();
        latency_.record(now > frame.rx_time_ns ? now - frame.rx_time_ns : 0);
    }
    frames_dispatched_.store(frames_dispatched_.load(std::memory_order_relaxed) + 1, std::memory_order_relaxed);
}

void Pipeline::dispatcher_loop() {
    Backoff backoff(config_.spin_iterations, config_.yield_iterations);
    for (;;) {
        Frame* f = frames_->front();
        if (f != nullptr) {
            dispatch(*f);
            frames_->pop();
            backoff.reset();
            continue;
        }
        if (parser_done_.load(std::memory_order_acquire)) {
            if (frames_->front() != nullptr) continue;
            break;
        }
        if (backoff.spin_or_yield()) continue;
        frame_signal_.wait_for(config_.park_timeout, [this] {
            return frames_->front() != nullptr || parser_done_.load(std::memory_order_acquire);
        });
    }
}

void Pipeline::logger_loop() {
    Backoff backoff(64, 8);  // the logger is not latency sensitive: park quickly
    std::uint64_t last_flush_ns = now_ns();
    for (;;) {
        LogRecord* rec = log_->front();
        if (rec != nullptr) {
            if (tlog_.write(to_unix_us(rec->rx_time_ns), rec->data, rec->len)) {
                log_records_.store(log_records_.load(std::memory_order_relaxed) + 1, std::memory_order_relaxed);
            }
            log_->pop();
            backoff.reset();
            continue;
        }
        const std::uint64_t now = now_ns();
        if (now - last_flush_ns > 200'000'000ull) {
            tlog_.flush();
            last_flush_ns = now;
        }
        if (parser_done_.load(std::memory_order_acquire)) {
            if (log_->front() != nullptr) continue;
            break;
        }
        if (backoff.spin_or_yield()) continue;
        log_signal_.wait_for(std::chrono::milliseconds(20), [this] {
            return log_->front() != nullptr || parser_done_.load(std::memory_order_acquire);
        });
    }
    tlog_.flush();
}

PipelineStats Pipeline::stats() const noexcept {
    PipelineStats s;
    const mavlink::ParserStats p = parser_stats_.load();
    s.bytes_in = bytes_in_.load(std::memory_order_relaxed);
    s.chunks_in = chunks_in_.load(std::memory_order_relaxed);
    s.chunks_dropped = chunks_dropped_.load(std::memory_order_relaxed);
    s.bytes_dropped = bytes_dropped_.load(std::memory_order_relaxed);
    s.frames_parsed = p.frames;
    s.crc_errors = p.crc_errors;
    s.unknown_ids = p.unknown_ids;
    s.garbage_bytes = p.garbage_bytes;
    s.frames_dispatched = frames_dispatched_.load(std::memory_order_relaxed);
    s.log_records = log_records_.load(std::memory_order_relaxed);
    s.log_dropped = log_dropped_.load(std::memory_order_relaxed);
    s.chunk_queue_depth = chunks_ ? chunks_->size_approx() : 0;
    s.frame_queue_depth = frames_ ? frames_->size_approx() : 0;
    return s;
}

}  // namespace te
