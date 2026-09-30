#include "visualiser/robot/imu_observation.hpp"
#include "visualiser/parsing/json_extract.hpp"

#include <algorithm>
#include <cmath>
#include <initializer_list>
#include <utility>

namespace visualiser::robot {
namespace {
bool contains(std::string_view value, std::initializer_list<std::string_view> choices) {
  return std::find(choices.begin(), choices.end(), value) != choices.end();
}
bool identity(const std::string& value) {
  return value.size() == 32 && value.find_first_not_of("0123456789abcdef") == std::string::npos;
}
bool sequence(double value) {
  return std::isfinite(value) && value >= 0 && value <= 9007199254740991.0 && std::floor(value) == value;
}
}  // namespace

bool ParseImuObservation(std::string_view payload, ImuObservationState& state, double now_ms) {
  using namespace visualiser::parsing;
  if (!std::isfinite(now_ms) || now_ms < 0 || payload.size() > 8192
      || ExtractStringField(payload, "type") != "imu_observation"
      || ExtractDoubleField(payload, "schema_version") != 1.0
      || ExtractBoolField(payload, "qualified_for_control") != false
      || ExtractStringField(payload, "frame") != "sensor_unmapped"
      || ExtractStringField(payload, "age_basis") != "host_receipt_plus_round_trip") return false;
  const auto observer = ExtractStringField(payload, "observer_id");
  const auto sensor = ExtractStringField(payload, "sensor_id");
  const auto stream = ExtractStringField(payload, "source_stream_id");
  const auto provenance = ExtractStringField(payload, "provenance");
  const auto transport = ExtractStringField(payload, "transport_state");
  const auto authenticated = ExtractBoolField(payload, "peer_authenticated");
  const auto seq = ExtractDoubleField(payload, "observer_sequence");
  const auto epoch = ExtractDoubleField(payload, "source_epoch");
  const auto published = ExtractDoubleField(payload, "observer_send_monotonic_ms");
  const auto threshold = ExtractDoubleField(payload, "stale_after_ms");
  const auto round_trip = ExtractDoubleField(payload, "round_trip_ms");
  const auto mask = ExtractIntField(payload, "fresh_mask");
  if (!observer || !identity(*observer) || !sensor || sensor->empty() || sensor->size() > 32
      || sensor->find_first_not_of("abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_.-") != std::string::npos
      || !stream || (*stream != "none" && !identity(*stream)) || !provenance
      || !contains(*provenance, {"none", "recorded", "live_unqualified"}) || !transport
      || !contains(*transport, {"listening", "connected", "disconnected", "rejected", "stopped"})
      || !authenticated || !seq || !sequence(*seq) || *seq < 1 || !epoch || !sequence(*epoch)
      || !published || !std::isfinite(*published) || *published < 0 || *published > now_ms
      || !threshold || !std::isfinite(*threshold) || *threshold < 1 || *threshold > 60000
      || !round_trip || !std::isfinite(*round_trip) || *round_trip < 0 || *round_trip > 60000
      || !mask || *mask < 0 || *mask > 15) return false;
  if (state.valid && (*published < state.published_ms ||
      (*observer == state.observer_id && *seq <= static_cast<double>(state.sequence)))) return false;
  if ((*transport == "connected") != *authenticated || (!*authenticated && *mask != 0)) return false;
  ImuObservationState next{};
  next.observer_id = *observer;
  next.sensor_id = *sensor;
  next.stream_id = *stream;
  next.sequence = static_cast<std::uint64_t>(*seq);
  next.source_epoch = static_cast<std::uint64_t>(*epoch);
  next.provenance = *provenance;
  if (const auto reason = ExtractStringField(payload, "source_reason")) {
    if (!contains(*reason, {"none", "waiting_for_reader", "reader_eof", "reader_disconnected",
                           "invalid_source_record", "transport_unavailable"})) return false;
    next.source_reason = *reason;
  }
  next.transport_state = *transport;
  next.peer_authenticated = *authenticated;
  next.published_ms = *published;
  next.stale_after_ms = *threshold;
  next.round_trip_ms = *round_trip;
  constexpr std::array<const char*, 4> names{{"raw", "quaternion", "euler", "barometer"}};
  constexpr std::array<std::size_t, 4> lengths{{9, 4, 3, 4}};
  int computed_mask = 0;
  for (std::size_t i = 0; i < names.size(); ++i) {
    const std::string prefix = std::string("imu_") + names[i];
    const auto channel = ExtractStringField(payload, prefix + "_state");
    const auto age = ExtractDoubleField(payload, prefix + "_age_upper_ms");
    if (!channel || !contains(*channel, {"missing", "disconnected", "invalid", "fresh", "stale"})
        || !age || !std::isfinite(*age) || (*age < 0 && *age != -1)) return false;
    next.states[i] = *channel;
    next.ages_ms[i] = *age;
    const auto values = ExtractFloatArrayField(payload, prefix + "_values");
    if (values) {
      if (!*authenticated || values->size() != lengths[i] ||
          !std::all_of(values->begin(), values->end(), [](float v) { return std::isfinite(v); })) return false;
      next.values[i] = *values;
    }
    if (*channel == "fresh") {
      if (!*authenticated || !values || *age < 0 || *age >= *threshold) return false;
      computed_mask |= 1 << i;
    }
  }
  if (computed_mask != *mask) return false;
  next.valid = true;
  state = std::move(next);  // Rejects never partially modify display state.
  return true;
}
}  // namespace visualiser::robot
