#include "te/tlog.hpp"

#include <cstring>

namespace te {

namespace {
constexpr std::size_t kIoBuffer = 256 * 1024;

std::size_t frame_length(const std::uint8_t* p, std::size_t avail) noexcept {
    if (avail < 3) return 0;
    if (p[0] == mavlink::kStxV2) {
        return mavlink::kHeaderLenV2 + p[1] + mavlink::kChecksumLen +
               ((p[2] & mavlink::kIncompatSigned) ? mavlink::kSignatureLen : 0);
    }
    if (p[0] == mavlink::kStxV1) return mavlink::kHeaderLenV1 + p[1] + mavlink::kChecksumLen;
    return 0;
}
}  // namespace

TlogWriter::~TlogWriter() { close(); }

bool TlogWriter::open(const std::string& path) {
    close();
    file_ = std::fopen(path.c_str(), "wb");
    if (file_ == nullptr) return false;
    buffer_.resize(kIoBuffer);
    std::setvbuf(file_, buffer_.data(), _IOFBF, buffer_.size());
    records_ = 0;
    bytes_ = 0;
    return true;
}

bool TlogWriter::write(std::uint64_t unix_time_us, const std::uint8_t* frame, std::size_t len) {
    if (file_ == nullptr) return false;
    std::uint8_t ts[8];
    for (int i = 0; i < 8; ++i) ts[i] = static_cast<std::uint8_t>(unix_time_us >> (56 - 8 * i));
    if (std::fwrite(ts, 1, sizeof(ts), file_) != sizeof(ts)) return false;
    if (std::fwrite(frame, 1, len, file_) != len) return false;
    ++records_;
    bytes_ += sizeof(ts) + len;
    return true;
}

void TlogWriter::flush() {
    if (file_ != nullptr) std::fflush(file_);
}

void TlogWriter::close() {
    if (file_ != nullptr) {
        std::fclose(file_);
        file_ = nullptr;
    }
}

bool TlogReader::open(const std::string& path) {
    std::FILE* f = std::fopen(path.c_str(), "rb");
    if (f == nullptr) return false;
    data_.clear();
    std::uint8_t buf[65536];
    std::size_t n;
    while ((n = std::fread(buf, 1, sizeof(buf), f)) > 0) data_.insert(data_.end(), buf, buf + n);
    std::fclose(f);
    pos_ = 0;
    return true;
}

bool TlogReader::open_memory(const std::uint8_t* data, std::size_t len) {
    data_.assign(data, data + len);
    pos_ = 0;
    return true;
}

bool TlogReader::next(Record& rec) {
    if (pos_ + 8 + 3 > data_.size()) return false;
    const std::uint8_t* p = data_.data() + pos_;
    std::uint64_t ts = 0;
    for (int i = 0; i < 8; ++i) ts = (ts << 8) | p[i];
    const std::size_t len = frame_length(p + 8, data_.size() - pos_ - 8);
    if (len == 0 || pos_ + 8 + len > data_.size()) return false;
    rec.unix_time_us = ts;
    rec.data = p + 8;
    rec.len = len;
    pos_ += 8 + len;
    return true;
}

}  // namespace te
