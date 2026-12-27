#pragma once
// Streaming MAVLink 1/2 frame parser.
//
// Design notes
//  * Block oriented: scans whole buffers instead of pushing one byte at a time through a
//    state machine, and validates frames in place. Frames that are complete inside the
//    caller's buffer are never copied by the parser (zero-copy fast path). Only the tail of
//    a buffer that ends mid-frame is carried over (at most kMaxFrameLen - 1 bytes).
//  * Resynchronisation: if a candidate frame fails validation, only its first byte is
//    discarded and scanning resumes at the next byte. A corrupt length field can therefore
//    never swallow the valid frames that follow it.
//  * A candidate is rejected when its CRC does not match, its message id is unknown (the
//    checksum cannot be seeded without CRC_EXTRA) or it uses unknown incompat flags.
//
// The parser itself is single-threaded; thread hand-off is the pipeline's job.

#include <cstddef>
#include <cstdint>
#include <cstring>

#include "te/mavlink/crc.hpp"
#include "te/mavlink/frame.hpp"
#include "te/mavlink/msg_table.hpp"

namespace te {
namespace mavlink {

/// Non-owning view of a validated frame. Only valid during the sink callback.
struct FrameView {
    const std::uint8_t* data = nullptr;  ///< first byte (STX)
    std::uint16_t size = 0;              ///< total frame length
    const MsgEntry* entry = nullptr;     ///< metadata for msgid (never null for validated frames)
    std::uint32_t msgid = 0;
    std::uint8_t version = 0;
    std::uint8_t len = 0;
    std::uint8_t seq = 0;
    std::uint8_t sysid = 0;
    std::uint8_t compid = 0;
    std::uint8_t incompat_flags = 0;
    std::uint8_t compat_flags = 0;

    const std::uint8_t* payload() const noexcept { return data + (version == 2 ? kHeaderLenV2 : kHeaderLenV1); }

    /// Copies the view into an owning Frame (rx_time_ns is left untouched).
    void copy_to(Frame& f) const noexcept {
        f.msgid = msgid;
        f.raw_len = size;
        f.version = version;
        f.len = len;
        f.seq = seq;
        f.sysid = sysid;
        f.compid = compid;
        f.incompat_flags = incompat_flags;
        f.compat_flags = compat_flags;
        copy_frame_bytes(f.raw, data, size);
    }
};

struct ParserStats {
    std::uint64_t bytes = 0;          ///< bytes fed
    std::uint64_t frames = 0;         ///< validated frames delivered
    std::uint64_t frames_v1 = 0;
    std::uint64_t frames_signed = 0;
    std::uint64_t crc_errors = 0;     ///< candidates with a known id whose checksum failed
    std::uint64_t unknown_ids = 0;    ///< candidates with an id missing from the dialect table
    std::uint64_t garbage_bytes = 0;  ///< bytes skipped while hunting for a frame start
};

class Parser {
public:
    /// Feeds a chunk of the byte stream. `sink(const FrameView&)` is invoked for every valid frame.
    template <typename Sink>
    void feed(const std::uint8_t* data, std::size_t n, Sink&& sink) {
        stats_.bytes += n;
        if (carry_len_ != 0) {
            // Finish the frame that straddled the previous chunk boundary.
            const std::size_t old = carry_len_;
            if (old + n < need_) {
                // Still not enough bytes to decide anything about the pending candidate (scan()
                // told us how many it needs): just stash them. This keeps trickling input, such
                // as a serial port delivering a byte or two at a time, cheap.
                copy_small(carry_ + old, data, n);
                carry_len_ = old + n;
                return;
            }
            const std::size_t take = n < (sizeof(carry_) - old) ? n : (sizeof(carry_) - old);
            copy_frame_bytes(carry_ + old, data, take);
            carry_len_ = old + take;
            const std::size_t used = scan(carry_, carry_len_, sink);
            if (used >= old) {
                // Everything carried over has been consumed: resume zero-copy scanning in the
                // caller's buffer right after the bytes that were consumed through the carry.
                const std::size_t input_used = used - old;
                data += input_used;
                n -= input_used;
                carry_len_ = 0;
            } else {
                // Still waiting inside the carried bytes; this only happens when the whole input fit.
                carry_len_ -= used;
                if (used != 0) std::memmove(carry_, carry_ + used, carry_len_);
                return;
            }
        }
        const std::size_t used = scan(data, n, sink);
        const std::size_t rest = n - used;
        if (rest >= kMaxFrameLen) {
            // Unreachable: scan() only stops early inside an incomplete frame, which is shorter than
            // kMaxFrameLen. The check costs one predictable branch and keeps the copy below provably
            // inside carry_ even if that invariant were ever broken: this code parses untrusted input.
            reset();
            return;
        }
        carry_len_ = rest;
        if (rest != 0) copy_small(carry_, data + used, rest);
    }

    /// Call when the link has been idle for a while: abandons a pending candidate that never
    /// completed (e.g. a stray STX byte with a large bogus length) so that frames queued
    /// behind it are released instead of waiting for more bytes.
    template <typename Sink>
    void flush_stale(Sink&& sink) {
        if (carry_len_ == 0) return;
        ++stats_.garbage_bytes;
        const std::size_t used = 1 + scan(carry_ + 1, carry_len_ - 1, sink);
        carry_len_ -= used;
        if (carry_len_ != 0) std::memmove(carry_, carry_ + used, carry_len_);
    }

    void reset() noexcept {
        carry_len_ = 0;
        need_ = 0;
    }
    std::size_t pending_bytes() const noexcept { return carry_len_; }
    const ParserStats& stats() const noexcept { return stats_; }

private:
    /// Parses as many frames as possible from [d, d+n). Returns the number of bytes consumed;
    /// the unconsumed tail (if any) starts with an incomplete frame candidate.
    template <typename Sink>
    std::size_t scan(const std::uint8_t* d, std::size_t n, Sink& sink) {
        std::size_t i = 0;
        while (i < n) {
            const std::uint8_t stx = d[i];
            if (stx != kStxV2 && stx != kStxV1) {
                ++i;
                ++stats_.garbage_bytes;
                continue;
            }
            const std::size_t avail = n - i;
            const bool v2 = (stx == kStxV2);
            if (avail < (v2 ? 3u : 2u)) {  // need LEN (and INCOMPAT for v2) to size the frame
                need_ = v2 ? 3u : 2u;
                break;
            }
            const std::size_t len = d[i + 1];
            std::size_t total;
            std::uint8_t incompat = 0;
            if (v2) {
                incompat = d[i + 2];
                if ((incompat & static_cast<std::uint8_t>(~kIncompatSigned)) != 0) {
                    ++i;  // unknown incompat flag: by specification the frame must be dropped
                    ++stats_.garbage_bytes;
                    continue;
                }
                total = kHeaderLenV2 + len + kChecksumLen + ((incompat & kIncompatSigned) ? kSignatureLen : 0);
            } else {
                total = kHeaderLenV1 + len + kChecksumLen;
            }
            if (avail < total) {  // incomplete: wait for more bytes
                need_ = total;
                break;
            }

            const std::uint8_t* f = d + i;
            const std::size_t hdr = v2 ? kHeaderLenV2 : kHeaderLenV1;
            const std::uint32_t msgid = v2 ? (static_cast<std::uint32_t>(f[7]) | (static_cast<std::uint32_t>(f[8]) << 8) |
                                              (static_cast<std::uint32_t>(f[9]) << 16))
                                           : f[5];
            const MsgEntry* entry = find_msg_entry(msgid);
            if (entry == nullptr) {
                ++stats_.unknown_ids;
                ++stats_.garbage_bytes;
                ++i;
                continue;
            }
            std::uint16_t crc = crc_x25(f + 1, hdr - 1 + len);
            crc = crc_accumulate(entry->crc_extra, crc);
            const std::uint16_t wire_crc =
                static_cast<std::uint16_t>(f[hdr + len] | (static_cast<std::uint16_t>(f[hdr + len + 1]) << 8));
            if (crc != wire_crc) {
                ++stats_.crc_errors;
                ++stats_.garbage_bytes;
                ++i;
                continue;
            }

            FrameView view;
            view.data = f;
            view.size = static_cast<std::uint16_t>(total);
            view.entry = entry;
            view.msgid = msgid;
            view.version = v2 ? 2 : 1;
            view.len = static_cast<std::uint8_t>(len);
            if (v2) {
                view.incompat_flags = incompat;
                view.compat_flags = f[3];
                view.seq = f[4];
                view.sysid = f[5];
                view.compid = f[6];
                if (incompat & kIncompatSigned) ++stats_.frames_signed;
            } else {
                view.seq = f[2];
                view.sysid = f[3];
                view.compid = f[4];
                ++stats_.frames_v1;
            }
            ++stats_.frames;
            sink(static_cast<const FrameView&>(view));
            i += total;
        }
        return i;
    }

    /// Short tails (always shorter than one frame) are copied inline, see copy_frame_bytes().
    static void copy_small(std::uint8_t* dst, const std::uint8_t* src, std::size_t n) noexcept {
        copy_frame_bytes(dst, src, n);
    }

    // Large enough for a carried partial frame plus one maximum-size frame, which guarantees
    // that topping the carry up from a big chunk always resolves the pending candidate.
    std::uint8_t carry_[2 * kMaxFrameLen];
    std::size_t carry_len_ = 0;
    std::size_t need_ = 0;  ///< bytes the pending candidate needs before scan() can make progress
    ParserStats stats_;
};

}  // namespace mavlink
}  // namespace te
