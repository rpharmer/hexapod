#!/usr/bin/env python3
"""Catalogue for roadmap §4.1 hardware software-only prep fixtures.

Host / mock observation only. Defaults stay off. Physical deferred.
"""

from __future__ import annotations

import argparse
import json
from typing import Any

DOC = "docs/HARDWARE_SOFTWARE_PREP.md"
ROADMAP = "docs/LOCOMOTION_ROADMAP.md#4-verify-hardware-and-sensor-transfer-deferred"
BRINGUP = "docs/FIRST_POWERED_BRINGUP.md"

FIXTURES = [
    {"id": "FirmwareCompatMatch", "domain": "firmware_compat", "expected": "pass:compatible"},
    {"id": "FirmwareVersionMismatchRefuse", "domain": "firmware_compat", "expected": "refuse:version_mismatch"},
    {"id": "FirmwareMissingWatchdogCapsRefuse", "domain": "firmware_compat", "expected": "refuse:missing_capabilities"},
    {"id": "LinkLeaseClaimHold", "domain": "link_lease", "expected": "hold:lease_held"},
    {"id": "LinkLeaseForeignRefuse", "domain": "link_lease", "expected": "refuse:foreign_claim"},
    {"id": "LinkLeaseTimeoutRelease", "domain": "link_lease", "expected": "recover:lease_expired"},
    {"id": "TelemetryAlignedPass", "domain": "telemetry_align", "expected": "pass:time_aligned"},
    {"id": "TelemetrySkewRefuse", "domain": "telemetry_align", "expected": "refuse:skew_exceeds_bound"},
    {"id": "TelemetryStaleAgeRefuse", "domain": "telemetry_align", "expected": "refuse:observation_stale"},
    {"id": "WatchdogArmedHold", "domain": "watchdog_terminal", "expected": "hold:watchdog_armed"},
    {"id": "WatchdogExpiryTerminal", "domain": "watchdog_terminal", "expected": "terminal:watchdog_expired"},
    {"id": "WatchdogFaultBlocksRerearm", "domain": "watchdog_terminal", "expected": "terminal:fault_latched_needs_reset"},
    {"id": "RecoveryServerLoss", "domain": "software_recovery", "expected": "recover:server_lease_lost"},
    {"id": "RecoveryBridgeLoss", "domain": "software_recovery", "expected": "recover:bridge_lease_lost"},
    {"id": "RecoveryActuationLeaseLoss", "domain": "software_recovery", "expected": "recover:actuation_lease_lost"},
]

CONSTANTS = {
    "protocol_version": "PROTOCOL_VERSION (0x04)",
    "required_caps": ["CAPABILITY_TARGET_WATCHDOG", "CAPABILITY_SAFE_BOOT_OUTPUTS_OFF"],
    "target_watchdog_timeout_us": 250_000,
    "host_liveness_timeout_us": 2_000_000,
    "max_telemetry_skew_us": 5_000,
    "max_observation_age_us": 20_000,
}


def catalogue() -> dict[str, Any]:
    return {
        "schema_version": 1,
        "kind": "hardware_software_prep_catalogue",
        "doc": DOC,
        "roadmap": ROADMAP,
        "bringup_pointer": BRINGUP,
        "defaults": "off",
        "physical": "deferred",
        "sensor_authority": "deferred",
        "slice": "section4_1_software_only_prep_fixtures",
        "module": {
            "header": "hexapod-server/include/control/hardware_software_prep.hpp",
            "source": "hexapod-server/src/control/hardware_software_prep.cpp",
            "host_test": "hexapod-server/tests/test_hardware_software_prep.cpp",
            "ctest_name": "hardware_software_prep",
        },
        "constants": CONSTANTS,
        "fixtures": FIXTURES,
        "gaps": [
            {
                "id": "physical_observation_contract",
                "detail": "§4.2 joint order/sign/neutral, IMU/flow/range physical checks deferred.",
            },
            {
                "id": "supported_observations_before_floor",
                "detail": "§4.3 supported stance / clearance / supply before floor motion.",
            },
            {
                "id": "supervised_level_floor_pilot",
                "detail": "§4.4 separately approved short conservative move.",
            },
        ],
        "next_slice_recommendation": "section4-2-physical-observation-contract-when-approved",
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--json", action="store_true")
    args = parser.parse_args()
    payload = catalogue()
    if args.json:
        print(json.dumps(payload, indent=2))
        return 0
    print(f"doc: {payload['doc']}")
    print(f"slice: {payload['slice']}")
    print(f"defaults: {payload['defaults']}; physical: {payload['physical']}")
    print("\n## fixtures")
    for row in payload["fixtures"]:
        print(f"- {row['id']}: {row['expected']}")
    print("\n## gaps")
    for row in payload["gaps"]:
        print(f"- {row['id']}")
    print(f"\nnext: {payload['next_slice_recommendation']}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
