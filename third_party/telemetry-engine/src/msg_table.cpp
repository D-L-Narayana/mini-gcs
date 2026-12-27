#include "te/mavlink/msg_table.hpp"

#include <cstdint>

namespace te {
namespace mavlink {
namespace {

constexpr MsgEntry kEntries[] = {
#include "te/mavlink/generated/msg_table.inc"
};
constexpr std::size_t kCount = sizeof(kEntries) / sizeof(kEntries[0]);

// Most traffic uses ids below 512 (the whole "common" telemetry set); index those directly.
constexpr std::size_t kDirectSize = 512;

struct DirectIndex {
    std::int16_t idx[kDirectSize];
};

constexpr DirectIndex make_direct_index() {
    DirectIndex d{};
    for (std::size_t i = 0; i < kDirectSize; ++i) d.idx[i] = -1;
    for (std::size_t i = 0; i < kCount; ++i) {
        if (kEntries[i].msgid < kDirectSize) d.idx[kEntries[i].msgid] = static_cast<std::int16_t>(i);
    }
    return d;
}

constexpr DirectIndex kDirect = make_direct_index();

}  // namespace

const MsgEntry* find_msg_entry(std::uint32_t msgid) noexcept {
    if (msgid < kDirectSize) {
        const std::int16_t i = kDirect.idx[msgid];
        return i >= 0 ? &kEntries[i] : nullptr;
    }
    std::size_t lo = 0;
    std::size_t hi = kCount;
    while (lo < hi) {
        const std::size_t mid = lo + (hi - lo) / 2;
        if (kEntries[mid].msgid < msgid) {
            lo = mid + 1;
        } else {
            hi = mid;
        }
    }
    return (lo < kCount && kEntries[lo].msgid == msgid) ? &kEntries[lo] : nullptr;
}

const char* msg_name(std::uint32_t msgid) noexcept {
    const MsgEntry* e = find_msg_entry(msgid);
    return e ? e->name : "UNKNOWN";
}

const MsgEntry* msg_table(std::size_t& count) noexcept {
    count = kCount;
    return kEntries;
}

}  // namespace mavlink
}  // namespace te
