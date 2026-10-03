# Pi async link: software deployment preparation

Status: preparation only, 2026-10-02. **Do not install or start an
actuation-capable service, connect the servo rail, or treat a successful
software test as powered qualification.** Track the physical gates in
[HARDWARE_WIFI_BRIDGE_CAMPAIGN.md](HARDWARE_WIFI_BRIDGE_CAMPAIGN.md).

## What is ready in software

- The selected link is off-robot `hexapod-server --hardware-link wifi-async`
  over mutual TLS to the Pi's opt-in `--async-drive`, then exclusive USB CDC
  to the Servo 2040. The normal Pi service template remains diagnostics-only.
- A Pi-native build and 15 WSL Pi-bridge CTests pass, including real server
  adapter/Pi-daemon and full interactive server/Pi-daemon/virtual-Pico tests.
  The latter uses a local refreshed STAND command and verifies actual target
  and output-enable readback. No physical device is opened.
- The actual Pi/Pico passed rail-disconnected USB and short cross-host tests;
  those tests used disposable credentials and a staging checkout, not a
  production installation.

## Credentials and endpoint boundaries

Before deployment, provision **distinct** Pi server and off-robot client
leaf certificates, with appropriate server/client purposes and the Pi's
numeric IP in its server certificate's IP subjectAltName. Keep CA private
keys off the Pi. The Pi daemon checks its private key's owner and mode;
the server checks its client key similarly. Record certificate fingerprints,
expiry and rotation procedure without putting any private key in Git.

Bind the Pi listener to its selected LAN address and permit only the control
host through the Pi firewall. Keep the local UDP command channel bound to
loopback; it is **not** the authenticated robot link. Do not expose it on the
LAN as a substitute for a remote operator protocol. A second control server
must be rejected, and a reconnect must require a new explicit owner decision.

## Time and operator authorization

Both hosts need an operating-system time service and a fresh measured bound
on clock disagreement before each trial. `--hardware-clock-bound-us` and
`--clock-uncertainty-us` are **bounds supplied by the operator**, not clock
synchronizers. A good short LAN exchange alone does not prove sustained
sync: the October bench included a 123 ms network outlier and the Windows
time-service root dispersion remained high. Do not copy its 10 ms test bound
into a persistent service configuration. Add an operational clock-health
check and stop rule before any automatic startup is considered.

The Pi's re-arm file is one use, owner-only, in a directory owned by the
bridge user, and must be created less than 60 seconds before the session.
The daemon removes it on successful ownership. The opt-in async process
must **not** be automatically restarted with another token. In particular,
do not add async drive flags to the existing diagnostics service's
`Restart=on-failure` configuration. A later actuation service should be a
separate, manually initiated unit with `Restart=no`, after physical safety
approval and a reviewed token-creation procedure. No such unit is installed
by this repository.

## Reproducible software gate

From the repository root on a Linux development host with OpenSSL:

```bash
cmake -S hexapod-server -B hexapod-server/build-tests -DCMAKE_BUILD_TYPE=RelWithDebInfo -DHEXAPOD_SERVER_BUILD_TESTS=ON
cmake --build hexapod-server/build-tests -j4
cmake -S hexapod-pi-bridge -B hexapod-pi-bridge/build -DCMAKE_BUILD_TYPE=Release
cmake --build hexapod-pi-bridge/build -j4
ctest --test-dir hexapod-server/build-tests -R 'robot_runtime_loop_behavior|command_channel|async_drive_bridge' --output-on-failure
ctest --test-dir hexapod-pi-bridge/build --output-on-failure
```

The Pi CMake project registers its two cross-binary tests when the server
test binaries already exist in the sibling build directory. The full
`scripts/verify.sh` run also builds the simulator, firmware host tests and
other project suites; do not report the system green from the focused link
tests alone. Record binary revision, test output, measured clock status and
credentials' public fingerprints for each qualification run.

## Still software-open

1. Sustained/loaded delay and fault-injection soak, including clock steps,
   state staleness, dropped/late ACKs and server/Pi process restart. A short
   network-owner disconnect test already verifies one-use closure, but longer
   interruptions under target load remain open. A target older than its
   original lease must be rejected; it must never receive a fresh lease on
   arrival.
2. A production clock-health/preflight mechanism and operator diagnostics
   for target age, state age, applied ACKs, lease expiry and owner status.
3. Robot-specific credentials, service identity, firewall and packaging,
   prepared without enabling actuation.
4. The async link implementation has a local source checkpoint, but the full
   software gate was red in the earlier attempts: 115/117, then 116/117 server
   tests. The separate feedforward stand test had accidentally selected legacy
   PGS instead of the production proximal solver; the synthetic 50 Hz IMU in
   the velocity-shadow test also aliased a single 5 ms acceleration sample at
   contact transitions. Both test facilities are now corrected without changing
   production control or fault thresholds. On 2026-10-03, `scripts/verify.sh`
   passed in full: server 117/117, Servo 2040 firmware host 3/3, ESP bridge host
   1/1, Pi bridge 15/15 and the scenario smoke. This is a software gate, not
   powered-robot qualification.

Power, emergency stop, foot switches, controlled fall/torque-off behavior and
physical disconnect tests remain separate hands-on gates.
