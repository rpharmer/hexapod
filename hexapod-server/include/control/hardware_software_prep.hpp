#pragma once

#include "protocol_ids.hpp"
#include "protocol_layout.hpp"

#include <cstdint>
#include <string_view>

/** Roadmap §4.1 software-only prep fixtures (host / mocks).
 *
 * Verifies firmware compatibility, link leases, telemetry time alignment,
 * watchdog terminal state, and software recovery for loss of server, bridge,
 * or valid actuation leases. Records observation age and quality alongside
 * motion targets.
 *
 * Defaults stay off. Physical observations deferred. No sensor/ToF authority
 * and no production wiring — fixtures / host-test only.
 */
namespace hw_software_prep {

inline constexpr std::uint8_t kExpectedProtocolVersion = PROTOCOL_VERSION;
inline constexpr std::uint8_t kRequiredWatchdogCaps =
    CAPABILITY_TARGET_WATCHDOG | CAPABILITY_SAFE_BOOT_OUTPUTS_OFF;
inline constexpr std::int64_t kTargetWatchdogTimeoutUs = 250'000;
inline constexpr std::int64_t kHostLivenessTimeoutUs = 2'000'000;
inline constexpr std::uint64_t kDefaultMaxTelemetrySkewUs = 5'000;
inline constexpr std::uint64_t kDefaultMaxObservationAgeUs = 20'000;

enum class FixtureId {
    FirmwareCompatMatch,
    FirmwareVersionMismatchRefuse,
    FirmwareMissingWatchdogCapsRefuse,
    LinkLeaseClaimHold,
    LinkLeaseForeignRefuse,
    LinkLeaseTimeoutRelease,
    TelemetryAlignedPass,
    TelemetrySkewRefuse,
    TelemetryStaleAgeRefuse,
    WatchdogArmedHold,
    WatchdogExpiryTerminal,
    WatchdogFaultBlocksRerearm,
    RecoveryServerLoss,
    RecoveryBridgeLoss,
    RecoveryActuationLeaseLoss,
};

enum class Domain {
    FirmwareCompat,
    LinkLease,
    TelemetryAlign,
    WatchdogTerminal,
    SoftwareRecovery,
};

enum class Verdict {
    Pass,
    Hold,
    Refuse,
    Terminal,
    Recover,
};

enum class Reason {
    None,
    Compatible,
    VersionMismatch,
    MissingCapabilities,
    LeaseHeld,
    ForeignClaim,
    LeaseExpired,
    TimeAligned,
    SkewExceedsBound,
    ObservationStale,
    WatchdogArmed,
    WatchdogExpired,
    FaultLatchedNeedsReset,
    ServerLeaseLost,
    BridgeLeaseLost,
    ActuationLeaseLost,
};

enum class LeaseKind { None, Link, Server, Bridge, Actuation };

struct HelloEvidence {
    std::uint8_t host_version{kExpectedProtocolVersion};
    std::uint8_t device_version{kExpectedProtocolVersion};
    std::uint8_t requested_caps{kRequiredWatchdogCaps};
    std::uint8_t granted_caps{kRequiredWatchdogCaps};
};

struct LinkLeaseEvidence {
    bool owned{false};
    bool claim_from_owner{true};
    bool foreign_claim{false};
    std::int64_t last_activity_us{0};
    std::int64_t now_us{0};
    std::int64_t host_liveness_timeout_us{kHostLivenessTimeoutUs};
};

struct TelemetryEvidence {
    std::uint64_t host_time_us{0};
    std::uint64_t device_time_us{0};
    std::uint64_t observation_age_us{0};
    double observation_quality{1.0};  // 0..1
    double motion_target_vx_mps{0.0};
    std::uint64_t max_skew_us{kDefaultMaxTelemetrySkewUs};
    std::uint64_t max_observation_age_us{kDefaultMaxObservationAgeUs};
    double min_quality{0.5};
};

struct WatchdogEvidence {
    bool enabled{true};
    bool fault_latched{false};
    bool outputs_enabled{false};
    std::int64_t last_valid_target_us{0};
    std::int64_t now_us{0};
    std::int64_t timeout_us{kTargetWatchdogTimeoutUs};
    bool attempt_rerearm_without_reset{false};
};

struct RecoveryEvidence {
    bool server_lease_valid{true};
    bool bridge_lease_valid{true};
    bool actuation_lease_valid{true};
};

struct Decision {
    Verdict verdict{Verdict::Refuse};
    Reason reason{Reason::None};
    Domain domain{Domain::FirmwareCompat};
    LeaseKind lease{LeaseKind::None};
    bool outputs_enabled{false};
    bool fault_latched{false};
    bool requires_firmware_reset{false};
    bool sensor_authority{false};
    bool defaults_promoted{false};
    bool physical{false};
    std::uint64_t observation_age_us{0};
    double observation_quality{0.0};
    double motion_target_vx_mps{0.0};
    const char* detail{""};
};

struct Fixture {
    FixtureId id{FixtureId::FirmwareCompatMatch};
    Domain domain{Domain::FirmwareCompat};
    const char* label{nullptr};
    HelloEvidence hello{};
    LinkLeaseEvidence link{};
    TelemetryEvidence telemetry{};
    WatchdogEvidence watchdog{};
    RecoveryEvidence recovery{};
    Verdict expected_verdict{Verdict::Pass};
    Reason expected_reason{Reason::None};
};

[[nodiscard]] Decision evaluateFirmwareCompat(const HelloEvidence& hello);
[[nodiscard]] Decision evaluateLinkLease(const LinkLeaseEvidence& link);
[[nodiscard]] Decision evaluateTelemetryAlign(const TelemetryEvidence& telemetry);
[[nodiscard]] Decision evaluateWatchdog(const WatchdogEvidence& watchdog);
[[nodiscard]] Decision evaluateRecovery(const RecoveryEvidence& recovery);
[[nodiscard]] Decision evaluate(const Fixture& fixture);
[[nodiscard]] Fixture makeFixture(FixtureId id);

[[nodiscard]] const char* domainName(Domain d);
[[nodiscard]] const char* verdictName(Verdict v);
[[nodiscard]] const char* reasonName(Reason r);
[[nodiscard]] const char* fixtureName(FixtureId id);

}  // namespace hw_software_prep
