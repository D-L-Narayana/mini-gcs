#pragma once
// MissionTransfer: the ground-station side of the MAVLink mission protocol (upload and download)
// as a small explicit state machine.
//
//   upload:    GCS  MISSION_COUNT ───────────────►  vehicle
//              GCS  ◄──── MISSION_REQUEST[_INT] n   vehicle      (repeated for every item)
//              GCS  MISSION_ITEM_INT n ──────────►  vehicle
//              GCS  ◄──────────────── MISSION_ACK   vehicle
//
//   download:  GCS  MISSION_REQUEST_LIST ────────►  vehicle
//              GCS  ◄────────────── MISSION_COUNT   vehicle
//              GCS  MISSION_REQUEST_INT n ───────►  vehicle      (repeated for every item)
//              GCS  ◄──────────── MISSION_ITEM_INT  vehicle
//              GCS  MISSION_ACK ─────────────────►  vehicle
//
// The link is lossy, so every step is guarded by a timeout with a bounded number of retries.
// The class is transport and clock independent: the owner passes in received frames, the
// current time and a send function. It is not thread-safe; drive it from one thread.
//
// Notes from testing against ArduPilot 4.7 SITL:
//  * ArduPilot asks with the deprecated MISSION_REQUEST, so both request flavours are accepted
//    and always answered with MISSION_ITEM_INT. Item 0 of an ArduPilot mission is the home position.
//  * The awkward case is a lost final MISSION_ACK: the vehicle has stored the mission and stopped
//    talking. The specification says to repeat the last item; PX4 then acknowledges again (going
//    by its source), but ArduPilot answers MAV_MISSION_ERROR because for it the transfer is over. That reply is
//    ambiguous, so instead of guessing the mission is read back and compared with what was sent:
//    identical means the upload succeeded, anything else is a failure.

#include <cstdint>
#include <functional>
#include <utility>
#include <vector>

#include "te/gcs/command_encoder.hpp"
#include "te/mavlink/frame.hpp"
#include "te/mavlink/generated/enums.hpp"
#include "te/mavlink/generated/messages.hpp"
#include "te/mission.hpp"

namespace te {
namespace gcs {

class MissionTransfer {
public:
    enum class State { Idle, Uploading, Downloading, Done, Failed };
    using SendFn = std::function<void(const Bytes&)>;

    struct Timing {
        double retry_s = 0.75;   ///< resend our last message when the vehicle stays silent this long
        int max_retries = 5;
        double stall_s = 6.0;    ///< upload: give up when the vehicle stops asking for this long
    };

    MissionTransfer(CommandEncoder& encoder, SendFn send) : enc_(encoder), send_(std::move(send)) {}

    void set_timing(const Timing& t) noexcept { timing_ = t; }

    /// Starts sending `items` to `target`. Sequence numbers are assigned from the vector order.
    void start_upload(std::uint8_t target, std::vector<MissionItem> items, double now_s) {
        target_ = target;
        items_ = std::move(items);
        for (std::size_t i = 0; i < items_.size(); ++i) items_[i].seq = static_cast<std::uint16_t>(i);
        state_ = State::Uploading;
        result_ = 0;
        error_ = "";
        next_seq_ = 0;
        retries_ = 0;
        got_request_ = false;
        verifying_ = false;
        final_item_repeated_ = false;
        last_tx_s_ = last_rx_s_ = now_s;
        send_(enc_.mission_count(target_, static_cast<std::uint16_t>(items_.size())));
    }

    /// Starts reading the mission stored on `target`.
    void start_download(std::uint8_t target, double now_s) {
        target_ = target;
        items_.clear();
        state_ = State::Downloading;
        result_ = 0;
        error_ = "";
        next_seq_ = 0;
        expected_ = 0;
        retries_ = 0;
        have_count_ = false;
        verifying_ = false;
        last_tx_s_ = last_rx_s_ = now_s;
        send_(enc_.mission_request_list(target_));
    }

    /// Aborts the transfer in progress (the vehicle times out on its own).
    void cancel() noexcept {
        if (busy()) fail("cancelled");
    }

    /// Feed every received frame; frames that do not belong to the active transfer are ignored.
    void on_frame(const mavlink::Frame& f, double now_s) {
        if (!busy() || f.sysid != target_) return;
        using namespace mavlink;
        if (state_ == State::Uploading && !verifying_) {
            switch (f.msgid) {
                case MissionRequestInt::kId: {
                    MissionRequestInt m;
                    if (decode(f, m) && addressed_to_us(m.target_system) && m.mission_type == MAV_MISSION_TYPE_MISSION) {
                        answer_request(m.seq, now_s);
                    }
                    break;
                }
                case MissionRequest::kId: {
                    MissionRequest m;
                    if (decode(f, m) && addressed_to_us(m.target_system) && m.mission_type == MAV_MISSION_TYPE_MISSION) {
                        answer_request(m.seq, now_s);
                    }
                    break;
                }
                case MissionAck::kId: {
                    MissionAck m;
                    if (decode(f, m) && addressed_to_us(m.target_system) && m.mission_type == MAV_MISSION_TYPE_MISSION) {
                        result_ = m.type;
                        if (m.type == MAV_MISSION_ACCEPTED) {
                            // An ACK before the last item was requested means the vehicle aborted.
                            if (items_.empty() || static_cast<std::size_t>(next_seq_) + 1 >= items_.size()) {
                                state_ = State::Done;
                            } else {
                                fail("vehicle acknowledged before all items were sent");
                            }
                        } else if (final_item_repeated_) {
                            // Error in reply to a repeated final item: the vehicle may simply have
                            // finished already (ArduPilot). Find out instead of guessing.
                            begin_verify(now_s);
                        } else {
                            fail("vehicle rejected the mission");
                        }
                    }
                    break;
                }
                default:
                    break;
            }
        } else {  // Downloading, or reading back to verify an upload
            std::vector<MissionItem>& store = verifying_ ? readback_ : items_;
            switch (f.msgid) {
                case MissionCount::kId: {
                    MissionCount m;
                    if (decode(f, m) && addressed_to_us(m.target_system) && m.mission_type == MAV_MISSION_TYPE_MISSION &&
                        !have_count_) {
                        have_count_ = true;
                        expected_ = m.count;
                        store.reserve(expected_);
                        last_rx_s_ = now_s;
                        retries_ = 0;
                        request_next(now_s);
                    }
                    break;
                }
                case MissionItemInt::kId: {
                    MissionItemInt m;
                    if (decode(f, m) && addressed_to_us(m.target_system) && m.mission_type == MAV_MISSION_TYPE_MISSION &&
                        have_count_ && m.seq == next_seq_) {
                        MissionItem it;
                        it.seq = m.seq;
                        it.frame = m.frame;
                        it.command = m.command;
                        it.autocontinue = m.autocontinue;
                        it.param1 = m.param1;
                        it.param2 = m.param2;
                        it.param3 = m.param3;
                        it.param4 = m.param4;
                        it.x = m.x;
                        it.y = m.y;
                        it.z = m.z;
                        store.push_back(it);
                        ++next_seq_;
                        last_rx_s_ = now_s;
                        retries_ = 0;
                        request_next(now_s);
                    }
                    break;
                }
                case MissionAck::kId: {
                    MissionAck m;
                    if (decode(f, m) && addressed_to_us(m.target_system) && m.type != MAV_MISSION_ACCEPTED) {
                        result_ = m.type;
                        fail("vehicle refused the download");
                    }
                    break;
                }
                default:
                    break;
            }
        }
    }

    /// Call regularly (10 Hz is plenty) to drive retries and timeouts.
    void tick(double now_s) {
        if (!busy()) return;
        if (state_ == State::Uploading && !verifying_) {
            if (!got_request_) {
                // The vehicle never reacted to MISSION_COUNT: repeat it.
                if (now_s - last_tx_s_ >= timing_.retry_s) {
                    if (++retries_ > timing_.max_retries) {
                        fail("no response to MISSION_COUNT");
                        return;
                    }
                    last_tx_s_ = now_s;
                    send_(enc_.mission_count(target_, static_cast<std::uint16_t>(items_.size())));
                }
            } else if (static_cast<std::size_t>(next_seq_) + 1 == items_.size()) {
                // The last item is out but no MISSION_ACK came back: either the item or the ACK was
                // lost. Resend the item, as the protocol specification asks. A vehicle that already
                // stored the mission acknowledges again (PX4) or answers with an error (ArduPilot);
                // the latter triggers a read-back, see on_frame().
                if (now_s - last_tx_s_ >= timing_.retry_s) {
                    if (++retries_ > timing_.max_retries) {
                        fail("no acknowledgement after the last item");
                        return;
                    }
                    last_tx_s_ = now_s;
                    final_item_repeated_ = true;
                    send_(enc_.mission_item(target_, items_[next_seq_]));
                }
            } else if (now_s - last_rx_s_ >= timing_.stall_s) {
                // Mid-transfer the vehicle re-requests lost items itself; if it went quiet the link is gone.
                fail("upload stalled");
            }
        } else if (now_s - last_tx_s_ >= timing_.retry_s) {
            if (++retries_ > timing_.max_retries) {
                fail(have_count_ ? "no response to MISSION_REQUEST_INT" : "no response to MISSION_REQUEST_LIST");
                return;
            }
            last_tx_s_ = now_s;
            if (!have_count_) {
                send_(enc_.mission_request_list(target_));
            } else {
                send_(enc_.mission_request_int(target_, next_seq_));
            }
        }
    }

    State state() const noexcept { return state_; }
    bool busy() const noexcept { return state_ == State::Uploading || state_ == State::Downloading; }
    std::uint8_t target() const noexcept { return target_; }
    /// MAV_MISSION_RESULT reported by the vehicle (meaningful in Done / Failed).
    std::uint8_t result() const noexcept { return result_; }
    const char* error() const noexcept { return error_; }
    /// The mission being uploaded, or the items downloaded so far.
    const std::vector<MissionItem>& items() const noexcept { return items_; }
    std::size_t total() const noexcept { return state_ == State::Uploading ? items_.size() : expected_; }
    /// True while an upload is being confirmed by reading the mission back (see the notes above).
    bool verifying() const noexcept { return busy() && verifying_; }

    /// 0..1, for a progress bar.
    double progress() const noexcept {
        if (state_ == State::Done) return 1.0;
        const std::size_t n = total();
        if (n == 0) return 0.0;
        std::size_t done = items_.size();
        if (state_ == State::Uploading) done = verifying_ ? n : (got_request_ ? next_seq_ : 0);
        return static_cast<double>(done) / static_cast<double>(n);
    }

    /// True when a mission read back from a vehicle is the one that was sent. Item 0 is skipped
    /// (ArduPilot replaces it with its home position) and altitudes are compared with a small
    /// tolerance because autopilots store them in centimetres.
    static bool same_mission(const std::vector<MissionItem>& sent, const std::vector<MissionItem>& read) noexcept {
        if (sent.size() != read.size()) return false;
        for (std::size_t i = 1; i < sent.size(); ++i) {
            const MissionItem& a = sent[i];
            const MissionItem& b = read[i];
            const float dz = a.z > b.z ? a.z - b.z : b.z - a.z;
            if (a.command != b.command || a.x != b.x || a.y != b.y || dz > 0.011f) return false;
        }
        return true;
    }

private:
    bool addressed_to_us(std::uint8_t target_system) const noexcept {
        return target_system == 0 || target_system == enc_.sysid();
    }

    void answer_request(std::uint16_t seq, double now_s) {
        if (seq >= items_.size()) {
            fail("vehicle requested an item that does not exist");
            send_(enc_.mission_ack(target_, static_cast<std::uint8_t>(mavlink::MAV_MISSION_INVALID_SEQUENCE)));
            return;
        }
        got_request_ = true;
        next_seq_ = seq;
        retries_ = 0;
        last_rx_s_ = last_tx_s_ = now_s;
        send_(enc_.mission_item(target_, items_[seq]));
    }

    void request_next(double now_s) {
        if (next_seq_ >= expected_) {
            send_(enc_.mission_ack(target_));
            if (verifying_ && !same_mission(items_, readback_)) {
                fail("the mission read back after a lost acknowledgement differs from what was sent");
                return;
            }
            state_ = State::Done;
            result_ = static_cast<std::uint8_t>(mavlink::MAV_MISSION_ACCEPTED);
            return;
        }
        last_tx_s_ = now_s;
        send_(enc_.mission_request_int(target_, next_seq_));
    }

    /// Switches an upload whose outcome is unknown into reading the mission back.
    void begin_verify(double now_s) {
        verifying_ = true;
        readback_.clear();
        have_count_ = false;
        expected_ = 0;
        next_seq_ = 0;
        retries_ = 0;
        last_tx_s_ = last_rx_s_ = now_s;
        send_(enc_.mission_request_list(target_));
    }

    void fail(const char* why) noexcept {
        state_ = State::Failed;
        error_ = why;
    }

    CommandEncoder& enc_;
    SendFn send_;
    Timing timing_;
    State state_ = State::Idle;
    std::uint8_t target_ = 0;
    std::uint8_t result_ = 0;
    const char* error_ = "";
    std::vector<MissionItem> items_;
    std::vector<MissionItem> readback_;  ///< verification only
    bool verifying_ = false;
    bool final_item_repeated_ = false;
    std::uint16_t next_seq_ = 0;
    std::uint16_t expected_ = 0;
    int retries_ = 0;
    bool got_request_ = false;
    bool have_count_ = false;
    double last_tx_s_ = 0.0;
    double last_rx_s_ = 0.0;
};

}  // namespace gcs
}  // namespace te
