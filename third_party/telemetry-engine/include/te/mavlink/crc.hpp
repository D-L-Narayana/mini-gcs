#pragma once
// CRC-16/MCRF4XX (X.25 without the final XOR), the checksum used by MAVLink.
//
// Three implementations are provided and benchmarked against each other (bench/bench_parser.cpp):
//   * crc_x25_shift():   the branch-free shift/xor form used by the reference C library
//   * crc_x25_table():   classic byte-wise lookup table
//   * crc_x25_slice8():  slicing-by-8 (the default)
//
// Why slicing: the byte-wise forms carry a dependency from every byte to the next
// (crc -> xor -> table load -> xor -> crc), so they run at the latency of that chain, about
// 7 CPU cycles per byte, no matter how wide the core is. Profiling showed this chain was most of
// the parser's time. Slicing-by-8 folds eight bytes per step with eight independent table
// lookups, so the chain is paid once per 8 bytes. All tables are generated at compile time
// (4 KiB, comfortably inside the L1 cache).

#include <array>
#include <cstddef>
#include <cstdint>

namespace te {
namespace mavlink {

inline constexpr std::uint16_t kCrcInit = 0xFFFF;

/// Folds one byte into the running CRC (reference formulation).
constexpr std::uint16_t crc_accumulate(std::uint8_t byte, std::uint16_t crc) noexcept {
    std::uint8_t tmp = static_cast<std::uint8_t>(byte ^ static_cast<std::uint8_t>(crc & 0xFF));
    tmp = static_cast<std::uint8_t>(tmp ^ static_cast<std::uint8_t>(tmp << 4));
    return static_cast<std::uint16_t>((crc >> 8) ^ (static_cast<std::uint16_t>(tmp) << 8) ^
                                      (static_cast<std::uint16_t>(tmp) << 3) ^ (tmp >> 4));
}

namespace detail {

using CrcTables = std::array<std::array<std::uint16_t, 256>, 8>;

/// tables[0] is the classic byte table; tables[k][i] is the CRC of byte i followed by k zero bytes.
constexpr CrcTables make_crc_tables() noexcept {
    CrcTables t{};
    for (std::uint32_t i = 0; i < 256; ++i) {
        std::uint16_t crc = static_cast<std::uint16_t>(i);
        for (int bit = 0; bit < 8; ++bit) {
            crc = static_cast<std::uint16_t>((crc & 1u) ? ((crc >> 1) ^ 0x8408u) : (crc >> 1));  // reflected 0x1021
        }
        t[0][i] = crc;
    }
    for (std::size_t k = 1; k < 8; ++k) {
        for (std::uint32_t i = 0; i < 256; ++i) {
            const std::uint16_t prev = t[k - 1][i];
            t[k][i] = static_cast<std::uint16_t>((prev >> 8) ^ t[0][prev & 0xFFu]);
        }
    }
    return t;
}

inline constexpr CrcTables kCrcTables = make_crc_tables();

}  // namespace detail

/// Shift/xor implementation over a buffer.
inline std::uint16_t crc_x25_shift(const std::uint8_t* data, std::size_t n, std::uint16_t crc = kCrcInit) noexcept {
    for (std::size_t i = 0; i < n; ++i) crc = crc_accumulate(data[i], crc);
    return crc;
}

/// Byte-wise table implementation over a buffer.
inline std::uint16_t crc_x25_table(const std::uint8_t* data, std::size_t n, std::uint16_t crc = kCrcInit) noexcept {
    const auto& t0 = detail::kCrcTables[0];
    for (std::size_t i = 0; i < n; ++i) {
        crc = static_cast<std::uint16_t>((crc >> 8) ^ t0[(crc ^ data[i]) & 0xFFu]);
    }
    return crc;
}

/// Slicing-by-8 implementation over a buffer (4 bytes at a time for a 4..7 byte remainder).
inline std::uint16_t crc_x25_slice8(const std::uint8_t* data, std::size_t n, std::uint16_t crc = kCrcInit) noexcept {
    const auto& t = detail::kCrcTables;
    while (n >= 8) {
        const std::uint32_t lo = static_cast<std::uint32_t>(data[0] ^ (crc & 0xFFu));
        const std::uint32_t hi = static_cast<std::uint32_t>(data[1] ^ (crc >> 8));
        crc = static_cast<std::uint16_t>(t[7][lo] ^ t[6][hi] ^ t[5][data[2]] ^ t[4][data[3]] ^ t[3][data[4]] ^
                                         t[2][data[5]] ^ t[1][data[6]] ^ t[0][data[7]]);
        data += 8;
        n -= 8;
    }
    if (n >= 4) {
        const std::uint32_t lo = static_cast<std::uint32_t>(data[0] ^ (crc & 0xFFu));
        const std::uint32_t hi = static_cast<std::uint32_t>(data[1] ^ (crc >> 8));
        crc = static_cast<std::uint16_t>(t[3][lo] ^ t[2][hi] ^ t[1][data[2]] ^ t[0][data[3]]);
        data += 4;
        n -= 4;
    }
    while (n != 0) {
        crc = static_cast<std::uint16_t>((crc >> 8) ^ t[0][(crc ^ *data) & 0xFFu]);
        ++data;
        --n;
    }
    return crc;
}

/// Default CRC used by the parser and encoder.
inline std::uint16_t crc_x25(const std::uint8_t* data, std::size_t n, std::uint16_t crc = kCrcInit) noexcept {
    return crc_x25_slice8(data, n, crc);
}

}  // namespace mavlink
}  // namespace te
