#pragma once
// Lookup of per-message metadata (CRC_EXTRA seed, payload lengths, name).
// The table is generated from the official XML and covers the complete
// common + ardupilotmega dialect tree, so every standard frame can be checksum-validated.

#include <cstddef>
#include <cstdint>

namespace te {
namespace mavlink {

struct MsgEntry {
    std::uint32_t msgid;
    std::uint8_t crc_extra;
    std::uint8_t min_len;  ///< payload length without extension fields
    std::uint8_t max_len;  ///< payload length including extension fields
    const char* name;
};

/// O(1) for the dense low id range, binary search above it. Returns nullptr for unknown ids.
const MsgEntry* find_msg_entry(std::uint32_t msgid) noexcept;

/// Message name or "UNKNOWN".
const char* msg_name(std::uint32_t msgid) noexcept;

/// Whole table (sorted by msgid).
const MsgEntry* msg_table(std::size_t& count) noexcept;

}  // namespace mavlink
}  // namespace te
