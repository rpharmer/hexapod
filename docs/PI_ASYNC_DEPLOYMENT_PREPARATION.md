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

## Runtime clock and lease preflight — 2026-10-03

The opt-in async-driving server now measures a conservative server–Pi clock
offset bound from the authenticated `DriveHello` round trip. It makes no
assumption that the two network directions have equal latency: the Pi reply
timestamp must lie within the server's send/receive interval after accounting
for clock offset. If the resulting worst-case absolute bound exceeds the
operator's `--hardware-clock-bound-us`, no target is sent. Each Pi `Accepted`
target ACK refreshes the bound; a target cannot be sent after a one-second
measurement gap. Both processes compare wall-clock elapsed time with monotonic
elapsed time and close the one-use session on a step beyond their configured
bound. This measures **relative** clock safety for the link; it is not a time
service or an assertion that either clock has accurate UTC.

The server subtracts its entire measured bound from every 100 ms target lease
on the wire. This keeps target expiry conservative even if the Pi was given an
optimistic `--clock-uncertainty-us`; the Pi still subtracts its own allowance.
Neither side extends a lease or reconnects after a fault. Server health logs
report measured clock bound, probe age, state age/lease, target queue age,
accepted-ACK round trip and counts; Pi logs state, applied-target and expired
target counters. These are operator diagnostics, not authorization to power
the robot.

The software-only virtual-Pico fault test drops the 60th target's USB reply
after sustained traffic. It requires one-use Pi closure, no later Pico target
and a server safety fault. An uninterrupted 30-second virtual-Pico STAND run
applied 1,411 targets with a 22.35 ms maximum target gap. Neither test measures
cross-host Wi-Fi interference, Pi power, real servo current or a physical
watchdog/fall outcome. A high measured network-delay bound may make a session
refuse to start; do not raise the 50 ms configuration ceiling or the target
lease to force it through.

## Still software-open

1. Repeat the sustained and fault-injection soak under representative,
   interfered cross-host Wi-Fi conditions. Software tests now cover a missing
   target ACK after 60 virtual-Pico targets, bad peer timestamps, local clock
   continuity policy, stale leases and network-owner loss. Live clock steps,
   late ACK bursts, state staleness and server/Pi restarts under loaded Wi-Fi
   remain open. A target older than its original lease must never receive a
   fresh lease on arrival.
2. Record live server–Pi clock bounds and host time-service health together
   with target age, state age, applied ACKs, lease expiry and owner status
   during representative Wi-Fi trials. The runtime preflight is implemented,
   but the previous bench's clock/service and network outliers do not qualify
   a persistent 2 ms bound.
3. Robot-specific credentials, service identity, firewall and packaging,
   prepared without enabling actuation.
4. Keep the complete `scripts/verify.sh` green after each link change. The
   2026-10-03 clock/fault batch passed 117/117 server, 3/3 Servo 2040 host,
   1/1 ESP host, 16/16 Pi bridge (including the new fault soak), and the
   scenario smoke. This is still software-only qualification.

Power, emergency stop, foot switches, controlled fall/torque-off behavior and
physical disconnect tests remain separate hands-on gates.
