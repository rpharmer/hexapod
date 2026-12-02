#include "hardware_software_prep.hpp"

#include <cmath>

namespace hw_software_prep {
namespace {

Decision baseDecision(Domain domain) {
    Decision d;
    d.domain = domain;
    d.sensor_authority = false;
    d.defaults_promoted = false;
    d.physical = false;
    return d;
}

}  // namespace

Decision evaluateFirmwareCompat(const HelloEvidence& hello) {
    Decision d = baseDecision(Domain::FirmwareCompat);
    if (hello.host_version != kExpectedProtocolVersion ||
        hello.device_version != kExpectedProtocolVersion ||
        hello.host_version != hello.device_version) {
        d.verdict = Verdict::Refuse;
        d.reason = Reason::VersionMismatch;
        d.detail = "protocol_version_mismatch";
        return d;
    }
    if ((hello.granted_caps & kRequiredWatchdogCaps) != kRequiredWatchdogCaps ||
        (hello.requested_caps & CAPABILITY_TARGET_WATCHDOG) == 0) {
        d.verdict = Verdict::Refuse;
        d.reason = Reason::MissingCapabilities;
        d.detail = "missing_watchdog_or_safe_boot_caps";
        return d;
    }
    d.verdict = Verdict::Pass;
    d.reason = Reason::Compatible;
    d.detail = "firmware_compatible";
    return d;
}

Decision evaluateLinkLease(const LinkLeaseEvidence& link) {
    Decision d = baseDecision(Domain::LinkLease);
    d.lease = LeaseKind::Link;
    if (link.foreign_claim && link.owned) {
        d.verdict = Verdict::Refuse;
        d.reason = Reason::ForeignClaim;
        d.detail = "foreign_claim_while_owned";
        return d;
    }
    if (link.owned) {
        const std::int64_t age = link.now_us - link.last_activity_us;
        if (age >= link.host_liveness_timeout_us) {
            d.verdict = Verdict::Recover;
            d.reason = Reason::LeaseExpired;
            d.detail = "host_liveness_timeout_release";
            return d;
        }
        d.verdict = Verdict::Hold;
        d.reason = Reason::LeaseHeld;
        d.detail = "link_lease_held";
        return d;
    }
    if (link.claim_from_owner) {
        d.verdict = Verdict::Pass;
        d.reason = Reason::LeaseHeld;
        d.detail = "link_lease_claimable";
        return d;
    }
    d.verdict = Verdict::Refuse;
    d.reason = Reason::ForeignClaim;
    d.detail = "link_lease_unavailable";
    return d;
}

Decision evaluateTelemetryAlign(const TelemetryEvidence& telemetry) {
    Decision d = baseDecision(Domain::TelemetryAlign);
    d.observation_age_us = telemetry.observation_age_us;
    d.observation_quality = telemetry.observation_quality;
    d.motion_target_vx_mps = telemetry.motion_target_vx_mps;

    const std::uint64_t skew = telemetry.host_time_us >= telemetry.device_time_us
                                   ? (telemetry.host_time_us - telemetry.device_time_us)
                                   : (telemetry.device_time_us - telemetry.host_time_us);
    if (skew > telemetry.max_skew_us) {
        d.verdict = Verdict::Refuse;
        d.reason = Reason::SkewExceedsBound;
        d.detail = "telemetry_skew";
        return d;
    }
    if (telemetry.observation_age_us > telemetry.max_observation_age_us ||
        telemetry.observation_quality + 1e-12 < telemetry.min_quality) {
        d.verdict = Verdict::Refuse;
        d.reason = Reason::ObservationStale;
        d.detail = "observation_age_or_quality";
        return d;
    }
    d.verdict = Verdict::Pass;
    d.reason = Reason::TimeAligned;
    d.detail = "telemetry_aligned_with_motion_target";
    return d;
}

Decision evaluateWatchdog(const WatchdogEvidence& watchdog) {
    Decision d = baseDecision(Domain::WatchdogTerminal);
    d.lease = LeaseKind::Actuation;
    d.outputs_enabled = watchdog.outputs_enabled;
    d.fault_latched = watchdog.fault_latched;

    if (watchdog.fault_latched) {
        d.verdict = Verdict::Terminal;
        d.reason = Reason::FaultLatchedNeedsReset;
        d.requires_firmware_reset = true;
        d.outputs_enabled = false;
        d.detail = "watchdog_fault_latched";
        return d;
    }
    if (!watchdog.enabled) {
        d.verdict = Verdict::Refuse;
        d.reason = Reason::MissingCapabilities;
        d.detail = "watchdog_not_enabled";
        return d;
    }
    if (watchdog.attempt_rerearm_without_reset) {
        d.verdict = Verdict::Terminal;
        d.reason = Reason::FaultLatchedNeedsReset;
        d.requires_firmware_reset = true;
        d.detail = "rerearm_blocked_without_reset";
        return d;
    }
    const std::int64_t age = watchdog.now_us - watchdog.last_valid_target_us;
    if (age >= watchdog.timeout_us) {
        d.verdict = Verdict::Terminal;
        d.reason = Reason::WatchdogExpired;
        d.fault_latched = true;
        d.outputs_enabled = false;
        d.requires_firmware_reset = true;
        d.detail = "watchdog_expiry_terminal";
        return d;
    }
    d.verdict = Verdict::Hold;
    d.reason = Reason::WatchdogArmed;
    d.detail = "watchdog_armed";
    return d;
}

Decision evaluateRecovery(const RecoveryEvidence& recovery) {
    Decision d = baseDecision(Domain::SoftwareRecovery);
    if (!recovery.server_lease_valid) {
        d.verdict = Verdict::Recover;
        d.reason = Reason::ServerLeaseLost;
        d.lease = LeaseKind::Server;
        d.outputs_enabled = false;
        d.detail = "recover_server_lease_loss";
        return d;
    }
    if (!recovery.bridge_lease_valid) {
        d.verdict = Verdict::Recover;
        d.reason = Reason::BridgeLeaseLost;
        d.lease = LeaseKind::Bridge;
        d.outputs_enabled = false;
        d.detail = "recover_bridge_lease_loss";
        return d;
    }
    if (!recovery.actuation_lease_valid) {
        d.verdict = Verdict::Recover;
        d.reason = Reason::ActuationLeaseLost;
        d.lease = LeaseKind::Actuation;
        d.outputs_enabled = false;
        d.requires_firmware_reset = true;
        d.detail = "recover_actuation_lease_loss";
        return d;
    }
    d.verdict = Verdict::Pass;
    d.reason = Reason::None;
    d.detail = "leases_valid";
    return d;
}

Decision evaluate(const Fixture& fixture) {
    switch (fixture.domain) {
        case Domain::FirmwareCompat:
            return evaluateFirmwareCompat(fixture.hello);
        case Domain::LinkLease:
            return evaluateLinkLease(fixture.link);
        case Domain::TelemetryAlign:
            return evaluateTelemetryAlign(fixture.telemetry);
        case Domain::WatchdogTerminal:
            return evaluateWatchdog(fixture.watchdog);
        case Domain::SoftwareRecovery:
            return evaluateRecovery(fixture.recovery);
    }
    Decision d = baseDecision(fixture.domain);
    d.verdict = Verdict::Refuse;
    d.detail = "unknown_domain";
    return d;
}

Fixture makeFixture(FixtureId id) {
    Fixture f;
    f.id = id;
    f.hello = HelloEvidence{};
    f.link = LinkLeaseEvidence{};
    f.telemetry = TelemetryEvidence{};
    f.telemetry.host_time_us = 1'000'000;
    f.telemetry.device_time_us = 1'000'000;
    f.telemetry.observation_age_us = 1'000;
    f.telemetry.observation_quality = 0.95;
    f.telemetry.motion_target_vx_mps = 0.08;
    f.watchdog = WatchdogEvidence{};
    f.watchdog.enabled = true;
    f.watchdog.last_valid_target_us = 1'000'000;
    f.watchdog.now_us = 1'100'000;
    f.recovery = RecoveryEvidence{};

    switch (id) {
        case FixtureId::FirmwareCompatMatch:
            f.domain = Domain::FirmwareCompat;
            f.label = "FirmwareCompatMatch";
            f.expected_verdict = Verdict::Pass;
            f.expected_reason = Reason::Compatible;
            break;
        case FixtureId::FirmwareVersionMismatchRefuse:
            f.domain = Domain::FirmwareCompat;
            f.label = "FirmwareVersionMismatchRefuse";
            f.hello.device_version = static_cast<std::uint8_t>(kExpectedProtocolVersion + 1);
            f.expected_verdict = Verdict::Refuse;
            f.expected_reason = Reason::VersionMismatch;
            break;
        case FixtureId::FirmwareMissingWatchdogCapsRefuse:
            f.domain = Domain::FirmwareCompat;
            f.label = "FirmwareMissingWatchdogCapsRefuse";
            f.hello.requested_caps = 0;
            f.hello.granted_caps = 0;
            f.expected_verdict = Verdict::Refuse;
            f.expected_reason = Reason::MissingCapabilities;
            break;
        case FixtureId::LinkLeaseClaimHold:
            f.domain = Domain::LinkLease;
            f.label = "LinkLeaseClaimHold";
            f.link.owned = true;
            f.link.claim_from_owner = true;
            f.link.last_activity_us = 1'000'000;
            f.link.now_us = 1'500'000;  // < 2 s
            f.expected_verdict = Verdict::Hold;
            f.expected_reason = Reason::LeaseHeld;
            break;
        case FixtureId::LinkLeaseForeignRefuse:
            f.domain = Domain::LinkLease;
            f.label = "LinkLeaseForeignRefuse";
            f.link.owned = true;
            f.link.foreign_claim = true;
            f.link.last_activity_us = 1'000'000;
            f.link.now_us = 1'100'000;
            f.expected_verdict = Verdict::Refuse;
            f.expected_reason = Reason::ForeignClaim;
            break;
        case FixtureId::LinkLeaseTimeoutRelease:
            f.domain = Domain::LinkLease;
            f.label = "LinkLeaseTimeoutRelease";
            f.link.owned = true;
            f.link.last_activity_us = 1'000'000;
            f.link.now_us = 3'000'000;  // >= 2 s
            f.expected_verdict = Verdict::Recover;
            f.expected_reason = Reason::LeaseExpired;
            break;
        case FixtureId::TelemetryAlignedPass:
            f.domain = Domain::TelemetryAlign;
            f.label = "TelemetryAlignedPass";
            f.expected_verdict = Verdict::Pass;
            f.expected_reason = Reason::TimeAligned;
            break;
        case FixtureId::TelemetrySkewRefuse:
            f.domain = Domain::TelemetryAlign;
            f.label = "TelemetrySkewRefuse";
            f.telemetry.device_time_us = f.telemetry.host_time_us + 50'000;
            f.expected_verdict = Verdict::Refuse;
            f.expected_reason = Reason::SkewExceedsBound;
            break;
        case FixtureId::TelemetryStaleAgeRefuse:
            f.domain = Domain::TelemetryAlign;
            f.label = "TelemetryStaleAgeRefuse";
            f.telemetry.observation_age_us = 50'000;
            f.expected_verdict = Verdict::Refuse;
            f.expected_reason = Reason::ObservationStale;
            break;
        case FixtureId::WatchdogArmedHold:
            f.domain = Domain::WatchdogTerminal;
            f.label = "WatchdogArmedHold";
            f.watchdog.outputs_enabled = true;
            f.expected_verdict = Verdict::Hold;
            f.expected_reason = Reason::WatchdogArmed;
            break;
        case FixtureId::WatchdogExpiryTerminal:
            f.domain = Domain::WatchdogTerminal;
            f.label = "WatchdogExpiryTerminal";
            f.watchdog.outputs_enabled = true;
            f.watchdog.last_valid_target_us = 1'000'000;
            f.watchdog.now_us = 1'250'000;  // exactly 250 ms
            f.expected_verdict = Verdict::Terminal;
            f.expected_reason = Reason::WatchdogExpired;
            break;
        case FixtureId::WatchdogFaultBlocksRerearm:
            f.domain = Domain::WatchdogTerminal;
            f.label = "WatchdogFaultBlocksRerearm";
            f.watchdog.fault_latched = true;
            f.watchdog.attempt_rerearm_without_reset = true;
            f.expected_verdict = Verdict::Terminal;
            f.expected_reason = Reason::FaultLatchedNeedsReset;
            break;
        case FixtureId::RecoveryServerLoss:
            f.domain = Domain::SoftwareRecovery;
            f.label = "RecoveryServerLoss";
            f.recovery.server_lease_valid = false;
            f.expected_verdict = Verdict::Recover;
            f.expected_reason = Reason::ServerLeaseLost;
            break;
        case FixtureId::RecoveryBridgeLoss:
            f.domain = Domain::SoftwareRecovery;
            f.label = "RecoveryBridgeLoss";
            f.recovery.bridge_lease_valid = false;
            f.expected_verdict = Verdict::Recover;
            f.expected_reason = Reason::BridgeLeaseLost;
            break;
        case FixtureId::RecoveryActuationLeaseLoss:
            f.domain = Domain::SoftwareRecovery;
            f.label = "RecoveryActuationLeaseLoss";
            f.recovery.actuation_lease_valid = false;
            f.expected_verdict = Verdict::Recover;
            f.expected_reason = Reason::ActuationLeaseLost;
            break;
    }
    return f;
}

const char* domainName(Domain d) {
    switch (d) {
        case Domain::FirmwareCompat:
            return "firmware_compat";
        case Domain::LinkLease:
            return "link_lease";
        case Domain::TelemetryAlign:
            return "telemetry_align";
        case Domain::WatchdogTerminal:
            return "watchdog_terminal";
        case Domain::SoftwareRecovery:
            return "software_recovery";
    }
    return "unknown";
}

const char* verdictName(Verdict v) {
    switch (v) {
        case Verdict::Pass:
            return "pass";
        case Verdict::Hold:
            return "hold";
        case Verdict::Refuse:
            return "refuse";
        case Verdict::Terminal:
            return "terminal";
        case Verdict::Recover:
            return "recover";
    }
    return "unknown";
}

const char* reasonName(Reason r) {
    switch (r) {
        case Reason::None:
            return "none";
        case Reason::Compatible:
            return "compatible";
        case Reason::VersionMismatch:
            return "version_mismatch";
        case Reason::MissingCapabilities:
            return "missing_capabilities";
        case Reason::LeaseHeld:
            return "lease_held";
        case Reason::ForeignClaim:
            return "foreign_claim";
        case Reason::LeaseExpired:
            return "lease_expired";
        case Reason::TimeAligned:
            return "time_aligned";
        case Reason::SkewExceedsBound:
            return "skew_exceeds_bound";
        case Reason::ObservationStale:
            return "observation_stale";
        case Reason::WatchdogArmed:
            return "watchdog_armed";
        case Reason::WatchdogExpired:
            return "watchdog_expired";
        case Reason::FaultLatchedNeedsReset:
            return "fault_latched_needs_reset";
        case Reason::ServerLeaseLost:
            return "server_lease_lost";
        case Reason::BridgeLeaseLost:
            return "bridge_lease_lost";
        case Reason::ActuationLeaseLost:
            return "actuation_lease_lost";
    }
    return "unknown";
}

const char* fixtureName(FixtureId id) {
    return makeFixture(id).label;
}

}  // namespace hw_software_prep
