#pragma once
// MAVLink frame constants and the owning Frame type.
//
// Wire format (MAVLink 2):
//   STX(0xFD) LEN INCOMPAT COMPAT SEQ SYSID COMPID MSGID[3] PAYLOAD[LEN] CRC[2] [SIGNATURE[13]]
// Wire format (MAVLink 1):
//   STX(0xFE) LEN SEQ SYSID COMPID MSGID PAYLOAD[LEN] CRC[2]

#include <cstddef>
#include <cstdint>
#include <cstring>

namespace te {
namespace mavlink {

inline constexpr std::uint8_t kStxV1 = 0xFE;
inline constexpr std::uint8_t kStxV2 = 0xFD;
inline constexpr std::size_t kHeaderLenV1 = 6;
inline constexpr std::size_t kHeaderLenV2 = 10;
inline constexpr std::size_t kChecksumLen = 2;
inline constexpr std::size_t kSignatureLen = 13;
inline constexpr std::size_t kMaxPayloadLen = 255;
inline constexpr std::size_t kMaxFrameLen = kHeaderLenV2 + kMaxPayloadLen + kChecksumLen + kSignatureLen;  // 280
inline constexpr std::uint8_t kIncompatSigned = 0x01;

/// Copies n bytes (n <= kMaxFrameLen) of frame data, fully inlined.
///
/// Frames are short (30 to 60 bytes is typical) and their length is only known at run time, which
/// is the worst case for a general-purpose memcpy: the call, the size dispatch and, on recent x86,
/// the start-up cost of `rep movsb` outweigh the copy itself (measured: about 27 ns per frame
/// versus about 2.5 ns for this routine, see bench/bench_parser.cpp). Copying in 16-byte blocks
/// with an overlapping final block needs no per-byte tail loop and never reads or writes outside
/// [0, n).
inline void copy_frame_bytes(std::uint8_t* dst, const std::uint8_t* src, std::size_t n) noexcept {
    if (n >= 16) {
        std::size_t i = 0;
        for (; i + 16 <= n; i += 16) std::memcpy(dst + i, src + i, 16);
        std::memcpy(dst + n - 16, src + n - 16, 16);  // overlaps the previous block when n % 16 != 0
    } else if (n >= 8) {
        std::memcpy(dst, src, 8);
        std::memcpy(dst + n - 8, src + n - 8, 8);
    } else {
        for (std::size_t i = 0; i < n; ++i) dst[i] = src[i];
    }
}

/// One validated MAVLink frame, owning a copy of the raw bytes.
/// The struct is trivially copyable so it can live in pre-allocated ring-buffer slots.
struct Frame {
    std::uint64_t rx_time_ns = 0;    ///< monotonic receive timestamp, stamped at pipeline ingress
    std::uint32_t msgid = 0;
    std::uint16_t raw_len = 0;       ///< number of valid bytes in raw[]
    std::uint8_t version = 0;        ///< 1 or 2
    std::uint8_t len = 0;            ///< payload length on the wire (MAVLink 2 trims trailing zeros)
    std::uint8_t seq = 0;
    std::uint8_t sysid = 0;
    std::uint8_t compid = 0;
    std::uint8_t incompat_flags = 0;
    std::uint8_t compat_flags = 0;
    std::uint8_t raw[kMaxFrameLen];  ///< the complete frame exactly as received (STX .. CRC [.. signature])

    const std::uint8_t* payload() const noexcept {
        return raw + (version == 2 ? kHeaderLenV2 : kHeaderLenV1);
    }
    bool is_signed() const noexcept { return version == 2 && (incompat_flags & kIncompatSigned) != 0; }
};

}  // namespace mavlink
}  // namespace te
