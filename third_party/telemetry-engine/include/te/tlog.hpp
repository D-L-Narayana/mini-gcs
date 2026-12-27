#pragma once
// Telemetry log (.tlog) reader/writer, compatible with Mission Planner / MAVProxy / QGroundControl:
// each record is an 8-byte big-endian UNIX timestamp in microseconds followed by one raw frame.

#include <cstdint>
#include <cstdio>
#include <string>
#include <vector>

#include "te/mavlink/frame.hpp"

namespace te {

class TlogWriter {
public:
    TlogWriter() = default;
    ~TlogWriter();
    TlogWriter(const TlogWriter&) = delete;
    TlogWriter& operator=(const TlogWriter&) = delete;

    bool open(const std::string& path);
    bool is_open() const noexcept { return file_ != nullptr; }
    /// Appends one record. Writes are buffered; call flush() periodically.
    bool write(std::uint64_t unix_time_us, const std::uint8_t* frame, std::size_t len);
    void flush();
    void close();
    std::uint64_t records() const noexcept { return records_; }
    std::uint64_t bytes() const noexcept { return bytes_; }

private:
    std::FILE* file_ = nullptr;
    std::vector<char> buffer_;
    std::uint64_t records_ = 0;
    std::uint64_t bytes_ = 0;
};

class TlogReader {
public:
    struct Record {
        std::uint64_t unix_time_us = 0;
        const std::uint8_t* data = nullptr;  ///< points into the reader's buffer
        std::size_t len = 0;
    };

    /// Loads a whole log into memory (logs are tens of MB at most).
    bool open(const std::string& path);
    /// Parses a log already held in memory (e.g. a bundled resource). The buffer is copied.
    bool open_memory(const std::uint8_t* data, std::size_t len);
    /// Reads the next record; returns false at end of log or on corruption.
    bool next(Record& rec);
    void rewind() noexcept { pos_ = 0; }
    std::size_t size_bytes() const noexcept { return data_.size(); }

private:
    std::vector<std::uint8_t> data_;
    std::size_t pos_ = 0;
};

}  // namespace te
