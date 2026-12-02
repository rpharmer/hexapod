# Hardware / sensor transfer — software-only prep (§4.1)

Host fixtures and mocks for
[LOCOMOTION_ROADMAP §4 item 1](LOCOMOTION_ROADMAP.md#4-verify-hardware-and-sensor-transfer-deferred).
Physical observations remain deferred. Defaults stay off. No sensor / ToF
authority and no production wiring.

## Contract

| Domain | Check |
| --- | --- |
| Firmware compatibility | `PROTOCOL_VERSION` match; granted `TARGET_WATCHDOG` + `SAFE_BOOT_OUTPUTS_OFF` when requested |
| Link leases | Exclusive claim; foreign claim refuse; 2 s host-liveness timeout → release / recover |
| Telemetry time alignment | Host↔device skew bound; observation age + quality recorded **alongside** motion targets |
| Watchdog terminal | 250 ms target watchdog expiry → outputs off, fault latched, firmware reset required |
| Software recovery | Loss of server, bridge, or actuation leases → recover (actuation loss needs reset) |

Executable/config that produced each result should be archived with the
fixture catalogue when promoting beyond observation.

## Module

- Header: `hexapod-server/include/control/hardware_software_prep.hpp`
- Source: `hexapod-server/src/control/hardware_software_prep.cpp`
- Host test: `hexapod-server/tests/test_hardware_software_prep.cpp`
- Catalogue: `scripts/list_hardware_software_prep.py`

Constants mirror firmware / protocol (`protocol_ids.hpp`,
`kTargetWatchdogTimeoutUs = 250 ms`, `HOST_LIVENESS_TIMEOUT_US = 2 s`).

## Fixtures (15)

Firmware: `FirmwareCompatMatch`, `FirmwareVersionMismatchRefuse`,
`FirmwareMissingWatchdogCapsRefuse`

Link: `LinkLeaseClaimHold`, `LinkLeaseForeignRefuse`, `LinkLeaseTimeoutRelease`

Telemetry: `TelemetryAlignedPass`, `TelemetrySkewRefuse`, `TelemetryStaleAgeRefuse`

Watchdog: `WatchdogArmedHold`, `WatchdogExpiryTerminal`, `WatchdogFaultBlocksRerearm`

Recovery: `RecoveryServerLoss`, `RecoveryBridgeLoss`, `RecoveryActuationLeaseLoss`

## Build / test (from `hexapod-server/`)

```bash
cmake -S . -B build-tests
cmake --build build-tests -j2 --target test_hardware_software_prep
./build-tests/test_hardware_software_prep
python3 ../scripts/list_hardware_software_prep.py
```

## Non-goals

- Physical joint / IMU / ToF / supply observations (§4.2+)
- Supervised floor pilot
- Promoting any gate to a production default
- Live bridge or firmware mutation from these fixtures
