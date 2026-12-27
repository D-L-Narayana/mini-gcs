#pragma once
// Little-endian (de)serialisation helpers used by the generated message code.

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <string>

#include "te/mavlink/crc.hpp"
#include "te/mavlink/frame.hpp"

#if defined(__BYTE_ORDER__) && defined(__ORDER_BIG_ENDIAN__) && (__BYTE_ORDER__ == __ORDER_BIG_ENDIAN__)
#error "telemetry-engine assumes a little-endian host (MAVLink is little-endian on the wire)"
#endif

namespace te {
namespace mavlink {
namespace wire {

template <typename T>
inline void put(std::uint8_t* p, T v) noexcept {
    std::memcpy(p, &v, sizeof(T));
}

template <typename T>
inline void put_array(std::uint8_t* p, const T* v, std::size_t n) noexcept {
    std::memcpy(p, v, n * sizeof(T));
}

/// Bounds-aware payload reader. MAVLink 2 senders strip trailing zero bytes from the payload,
/// so any byte beyond `len` is defined to be zero; reads past the end therefore zero-extend.
struct Reader {
    const std::uint8_t* p;
    std::size_t len;

    template <typename T>
    T get(std::size_t off) const noexcept {
        T v{};
        if (off + sizeof(T) <= len) {
            std::memcpy(&v, p + off, sizeof(T));
        } else if (off < len) {
            std::memcpy(&v, p + off, len - off);  // field straddles the trimmed tail
        }
        return v;
    }

    template <typename T>
    void get_array(std::size_t off, T* out, std::size_t n) const noexcept {
        const std::size_t bytes = n * sizeof(T);
        std::memset(out, 0, bytes);
        if (off < len) std::memcpy(out, p + off, std::min(bytes, len - off));
    }
};

inline std::string to_string(const char* s, std::size_t max_len) {
    std::size_t n = 0;
    while (n < max_len && s[n] != '\0') ++n;
    return std::string(s, n);
}

inline void from_string(const std::string& s, char* out, std::size_t max_len) noexcept {
    std::memset(out, 0, max_len);
    std::memcpy(out, s.data(), std::min(s.size(), max_len));
}

/// Wraps a payload into a complete MAVLink 2 frame. Returns the total frame length.
inline std::size_t finalize_v2(std::uint32_t msgid, std::uint8_t crc_extra, const std::uint8_t* payload,
                               std::size_t full_len, std::uint8_t sysid, std::uint8_t compid, std::uint8_t seq,
                               std::uint8_t* out) noexcept {
    std::size_t len = full_len;
    while (len > 1 && payload[len - 1] == 0) --len;  // zero-trimming; the first payload byte is always sent
    out[0] = kStxV2;
    out[1] = static_cast<std::uint8_t>(len);
    out[2] = 0;  // incompat flags
    out[3] = 0;  // compat flags
    out[4] = seq;
    out[5] = sysid;
    out[6] = compid;
    out[7] = static_cast<std::uint8_t>(msgid & 0xFF);
    out[8] = static_cast<std::uint8_t>((msgid >> 8) & 0xFF);
    out[9] = static_cast<std::uint8_t>((msgid >> 16) & 0xFF);
    copy_frame_bytes(out + kHeaderLenV2, payload, len);
    std::uint16_t crc = crc_x25(out + 1, kHeaderLenV2 - 1 + len);
    crc = crc_accumulate(crc_extra, crc);
    out[kHeaderLenV2 + len] = static_cast<std::uint8_t>(crc & 0xFF);
    out[kHeaderLenV2 + len + 1] = static_cast<std::uint8_t>(crc >> 8);
    return kHeaderLenV2 + len + kChecksumLen;
}

}  // namespace wire
}  // namespace mavlink
}  // namespace te
