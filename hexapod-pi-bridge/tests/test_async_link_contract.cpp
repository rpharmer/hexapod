#include "async_link_protocol.hpp"
#include "async_clock_health.hpp"
#include "async_state_mailbox.hpp"
#include "async_target_scheduler.hpp"

#include <array>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <vector>

#include "framing.hpp"
#include "protocol_codec.hpp"
#include "protocol_ids.hpp"

namespace link = hexapod_bridge::async_link;

namespace {

constexpr hexapod_bridge::TargetAuthorizationEvidence kReadyEvidence{
    uint8_t(CAPABILITY_TARGET_WATCHDOG | CAPABILITY_SAFE_BOOT_OUTPUTS_OFF), true, true};

bool expect(bool condition, const char* name) {
    if (!condition) std::cerr << "FAIL: " << name << '\n';
    return condition;
}

link::Message target(uint64_t epoch = 7, uint64_t sequence = 1);

bool clock_health_bounds() {
    namespace clock = hexapod_bridge::async_clock_health;
    bool ok = true;
    const auto symmetric = clock::round_trip_offset_bound_us(1'000'000, 1'003'000, 1'006'000);
    ok &= expect(symmetric && *symmetric == 3'000,
                 "round-trip bound does not assume symmetric one-way latency");
    const auto skewed = clock::round_trip_offset_bound_us(1'000'000, 1'021'000, 1'006'000);
    ok &= expect(skewed && *skewed == 21'000,
                 "peer clock offset contributes to conservative bound");
    ok &= expect(!clock::round_trip_offset_bound_us(1'006'000, 1'003'000, 1'000'000),
                 "backward local clock rejects preflight");
    ok &= expect(clock::wall_clock_continuous(1'000'000, 5'000, 1'006'100, 11'000, 200),
                 "small wall-clock slew remains within bound");
    ok &= expect(!clock::wall_clock_continuous(1'000'000, 5'000, 1'011'000, 11'000, 200),
                 "forward wall-clock step invalidates bound");
    ok &= expect(!clock::wall_clock_continuous(1'000'000, 5'000, 999'000, 11'000, 200),
                 "backward wall-clock step invalidates bound");
    ok &= expect(clock::probe_fresh(10'000, 1'010'000, 1'000'000) &&
                 !clock::probe_fresh(10'000, 1'010'001, 1'000'000) &&
                 !clock::probe_fresh(0, 100, 1'000'000),
                 "stale or absent clock probe cannot authorize target send");
    const auto short_lease = clock::conservative_target_lease_us(100'000, 20'000);
    auto skewed_target = target();
    skewed_target.valid_for_us = short_lease.value_or(0);
    ok &= expect(short_lease && *short_lease == 80'000 &&
                 !link::remaining_validity_us(skewed_target, 1'081'000, 2'000) &&
                 !clock::conservative_target_lease_us(100'000, 100'000),
                 "receiver underestimating clock error cannot extend target lifetime");
    return ok;
}

link::Message target(uint64_t epoch, uint64_t sequence) {
    std::array<float, kProtocolJointCount> positions{};
    for (std::size_t i = 0; i < positions.size(); ++i)
        positions[i] = static_cast<float>(i) * 0.125f;
    return {link::Kind::Target, epoch, sequence, 1'000'000, 40'000,
            link::encode_target_payload(positions)};
}

link::Message state(uint64_t epoch = 7, uint64_t sequence = 1) {
    protocol::FullHardwareState sample{};
    sample.voltage = 0.05f;
    sample.current = 0.0f;
    sample.foot_contacts[0] = 1;
    return {link::Kind::State, epoch, sequence, 1'000'000, 50'000,
            protocol::encode_full_hardware_state(sample)};
}

void repair_crc(std::vector<uint8_t>& frame) {
    const uint16_t crc = crc16_ccitt(frame.data(), frame.size() - 2);
    frame[frame.size() - 2] = static_cast<uint8_t>(crc);
    frame.back() = static_cast<uint8_t>(crc >> 8);
}

bool codec_roundtrip_and_rejections() {
    bool ok = true;
    const auto original = target();
    const auto frame = link::encode(original);
    ok &= expect(frame.size() == link::kHeaderBytes + original.payload.size() + 2,
                 "bounded target frame size");
    ok &= expect(frame[0] == 'H' && frame[1] == 'X' && frame[4] == 1 &&
                     frame[5] == 0 && frame[8] == original.payload.size(),
                 "distinct magic, version and little-endian length");
    link::Message decoded{};
    ok &= expect(link::decode(frame, decoded) && decoded.kind == link::Kind::Target &&
                     decoded.epoch == 7 && decoded.sequence == 1 &&
                     decoded.created_unix_us == 1'000'000 &&
                     decoded.payload == original.payload,
                 "target round trip");
    std::array<float, kProtocolJointCount> positions{};
    ok &= expect(link::decode_target_payload(decoded.payload, positions) &&
                     positions[17] == 2.125f, "target wire order round trip");
    link::Decoder stream;
    for (std::size_t i = 0; i < frame.size(); ++i) {
        const auto result = stream.byte(frame[i], decoded);
        ok &= expect(result == (i + 1 == frame.size() ? link::Decoder::Result::Complete
                                                      : link::Decoder::Result::Incomplete),
                     "fragmented stream frame");
    }
    for (auto mutation : {4, 6, 7, 8, 10, 38}) {
        auto changed = frame;
        changed[mutation] ^= 0x01;
        ok &= expect(!link::decode(changed, decoded), "corruption rejected");
    }
    auto wrong_version = frame;
    wrong_version[4] = 2;
    repair_crc(wrong_version);
    ok &= expect(!link::decode(wrong_version, decoded), "mixed version rejected");
    auto wrong_flags = frame;
    wrong_flags[7] = 1;
    repair_crc(wrong_flags);
    ok &= expect(!link::decode(wrong_flags, decoded), "unknown flags rejected");
    auto bad_angle = frame;
    bad_angle[link::kHeaderBytes + 2] = 0x80;
    bad_angle[link::kHeaderBytes + 3] = 0x7f;  // First float becomes +infinity.
    repair_crc(bad_angle);
    ok &= expect(!link::decode(bad_angle, decoded), "non-finite target rejected");
    auto bad_length = frame;
    bad_length[9] = 1;
    ok &= expect(!link::decode(bad_length, decoded), "oversized frame rejected");
    link::Decoder short_stream;
    for (std::size_t i = 0; i < link::kHeaderBytes; ++i) {
        const auto result = short_stream.byte(bad_length[i], decoded);
        ok &= expect(result == (i + 1 == link::kHeaderBytes
                                  ? link::Decoder::Result::Reject
                                  : link::Decoder::Result::Incomplete),
                     "invalid stream length rejects at bounded header");
    }

    auto s = state();
    ok &= expect(link::decode(link::encode(s), decoded) &&
                     decoded.kind == link::Kind::State,
                 "full hardware state round trip");
    s.payload[18 * 4] = 2;
    ok &= expect(!link::valid_message(s), "non-Boolean foot contact rejected");
    auto ack = link::Message{link::Kind::TargetAck, 7, 1, 1'000'100, 0,
                             {static_cast<uint8_t>(link::TargetAckCode::Accepted)}};
    ok &= expect(link::decode(link::encode(ack), decoded) && decoded.payload[0] == 1,
                 "accepted receipt has distinct code");
    ack.payload[0] = static_cast<uint8_t>(link::TargetAckCode::AppliedByPico);
    ok &= expect(link::decode(link::encode(ack), decoded) && decoded.payload[0] == 2,
                 "Pico-applied acknowledgement has distinct code");
    const link::Message drive_request{link::Kind::DriveHello, 7, 0,
                                      1'000'100, 0, {}};
    const link::Message drive_grant{link::Kind::DriveHello, 7, 0,
                                    1'000'101, 0, {uint8_t(
                                        CAPABILITY_TARGET_WATCHDOG |
                                        CAPABILITY_SAFE_BOOT_OUTPUTS_OFF)}};
    ok &= expect(link::decode(link::encode(drive_request), decoded) &&
                     decoded.payload.empty(), "explicit drive request round trip");
    ok &= expect(link::decode(link::encode(drive_grant), decoded) &&
                     decoded.payload == drive_grant.payload,
                 "watchdog-granted drive response round trip");
    auto bad_grant = drive_grant;
    bad_grant.payload[0] = 0;
    ok &= expect(!link::valid_message(bad_grant),
                 "drive response cannot claim an absent watchdog grant");
    return ok;
}

bool age_and_state_handoff() {
    bool ok = true;
    const auto t = target();
    ok &= expect(link::remaining_validity_us(t, 1'005'000, 1'000) == 34'000,
                 "elapsed time and clock uncertainty reduce target lease");
    ok &= expect(!link::remaining_validity_us(t, 1'040'000, 0),
                 "target expires at deadline");
    ok &= expect(!link::remaining_validity_us(t, 1'000'000, 40'000),
                 "uncertainty consuming lease rejects target");
    ok &= expect(!link::remaining_validity_us(t, 900'000, 1'000),
                 "unexplained future timestamp rejected");

    hexapod_bridge::AsyncTargetScheduler scheduler(0, 50'000);
    scheduler.begin_epoch(7);
    scheduler.authorize_epoch(7, kReadyEvidence);
    ok &= expect(hexapod_bridge::offer_target_message(
                     scheduler, t, 1'005'000, 200'000, 1'000) ==
                     hexapod_bridge::TargetOfferResult::Accepted,
                 "target ingress carries shortened lease into local queue");
    ok &= expect(scheduler.dispatch(200'000).has_value(),
                 "fresh target dispatched locally");
    ok &= expect(!scheduler.check_deadlines(234'000) && scheduler.faulted(),
                 "target expires at original end-to-end deadline");
    scheduler.begin_epoch(8);
    scheduler.authorize_epoch(8, kReadyEvidence);
    ok &= expect(hexapod_bridge::offer_target_message(
                     scheduler, target(8), 1'040'000, 240'000, 0) ==
                     hexapod_bridge::TargetOfferResult::Stale,
                 "expired network target never reaches scheduler");

    link::AsyncStateMailbox mailbox;
    mailbox.begin_epoch(7);
    ok &= expect(mailbox.publish(state(), 1'010'000, 200'000, 1'000) ==
                     link::StatePublishResult::Accepted, "fresh state published");
    ok &= expect(mailbox.publish(state(), 1'011'000, 201'000, 1'000) ==
                     link::StatePublishResult::Replay, "duplicate sample ID rejected");
    const auto sample = mailbox.consume(202'000);
    ok &= expect(sample && sample->message.sequence == 1 &&
                     sample->expires_monotonic_us == 239'000,
                 "state retains acquisition age and bounded expiry");
    ok &= expect(!mailbox.consume(202'001),
                 "cached sample cannot masquerade as a second bus read");
    auto backwards = state(7, 2);
    backwards.created_unix_us = 999'000;
    ok &= expect(mailbox.publish(backwards, 1'010'000, 210'000, 1'000) ==
                     link::StatePublishResult::Invalid,
                 "new sample ID cannot move acquisition time backward");
    ok &= expect(mailbox.publish(state(7, 2), 1'010'000, 199'000, 1'000) ==
                     link::StatePublishResult::Invalid,
                 "receipt monotonic clock cannot move backward");
    ok &= expect(mailbox.publish(state(7, 2), 1'060'000, 260'000, 1'000) ==
                     link::StatePublishResult::Stale, "stale state rejected");
    ok &= expect(mailbox.publish(state(7, 2), 1'020'000, 220'000, 1'000) ==
                     link::StatePublishResult::Accepted, "newer sample accepted");
    ok &= expect(!mailbox.consume(249'000), "queued sample expires locally");
    mailbox.begin_epoch(8);
    ok &= expect(mailbox.publish(state(7, 3), 1'010'000, 210'000, 1'000) ==
                     link::StatePublishResult::WrongEpoch, "old epoch state rejected");
    ok &= expect(mailbox.publish(state(8, 1), 1'010'000, 210'000, 1'000) ==
                     link::StatePublishResult::Accepted, "new epoch starts sequence anew");
    mailbox.disconnect();
    ok &= expect(!mailbox.consume(211'000) && mailbox.faulted(),
                 "disconnect discards unread state");
    mailbox.begin_epoch(8);
    ok &= expect(mailbox.faulted(), "reused epoch cannot clear fault");
    return ok;
}

}  // namespace

int main() {
    bool ok = true;
    ok &= codec_roundtrip_and_rejections();
    ok &= age_and_state_handoff();
    ok &= clock_health_bounds();
    return ok ? 0 : 1;
}
