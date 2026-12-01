# Pi async link: software deployment preparation

Status: diagnostics-only service installed and inactive after a successful
rail-off read-only trial; dedicated bridge-port firewall active. Windows and
WSL time services repaired; a fresh 100-sample WSL–Pi best bound on
2026-10-07 was 0.278–2.399 ms. Recheck after sleep/resume and before each
robot trial; this is not a sustained/interference bound.
**Do not install or start an actuation-capable service, connect the servo rail, or treat a successful
software test as powered qualification.** Track the physical gates in
[HARDWARE_WIFI_BRIDGE_CAMPAIGN.md](HARDWARE_WIFI_BRIDGE_CAMPAIGN.md).

## What is ready in software

- The selected link is off-robot `hexapod-server --hardware-link wifi-async`
  over mutual TLS to the Pi's opt-in `--async-drive`, then exclusive USB CDC
  to the Servo 2040. The normal Pi service template remains diagnostics-only.
- A Pi-native build and 16 WSL Pi-bridge CTests passed in the last full run
  (2026-10-03), including real server adapter/Pi-daemon and full interactive
  server/Pi-daemon/virtual-Pico tests.
  The latter uses a local refreshed STAND command and verifies actual target
  and output-enable readback. No physical device is opened.
- The actual Pi/Pico passed rail-disconnected USB and short cross-host tests.
  Those earlier bench tests used disposable credentials and a staging checkout;
  the separate diagnostics-only installation is recorded below.

## Credentials and endpoint boundaries

For each deployment, provision **distinct** Pi server and off-robot client
leaf certificates, with appropriate server/client purposes and the Pi's
exact DNS name (or fixed numeric IP) in its server certificate's subjectAltName. Keep CA private
keys off the Pi. The Pi daemon checks its private key's owner and mode;
the server checks its client key similarly. Record certificate fingerprints,
expiry and rotation procedure without putting any private key in Git.

Bind the Pi listener to its selected LAN interface and permit only the control
host through the Pi firewall. Keep the local UDP command channel bound to
loopback; it is **not** the authenticated robot link. Do not expose it on the
LAN as a substitute for a remote operator protocol. A second control server
must be rejected, and a reconnect must require a new explicit owner decision.

### Diagnostics package prepared — 2026-10-05

The repository now has an offline, non-overwriting two-CA credential bundle
generator and a read-only installed-credential checker at
`hexapod-pi-bridge/deploy/credentials.py`. It verifies explicit server/client
purposes, an exact Pi DNS SAN (or numeric IP SAN), separate issuer/trust roots, certificate/key
match, 30 days of remaining validity, and owner-only private-key permissions.
The public manifest records expiry and SHA-256 fingerprints. The component CTest uses disposable credentials, completes a
real mutual-TLS handshake with a pseudo-USB bridge, and checks wrong-name/IP,
wrong-CA, wrong-key, expiry, permissions and non-overwrite cases.

The diagnostics-only Pi unit now omits its former environment-controlled
actuation flag and the systemd `[Install]` section. An `ExecStartPre`
credential check rejects incomplete identity setup; the example environment
requires an explicit interface name rather than binding `0.0.0.0`. The control
host resolves the configured DNS name afresh when opening a TLS session and
verifies that exact name against the certificate. If the Pi interface address
changes, the diagnostics process exits so systemd can rebind it; this restart
policy must not be copied to an actuation service. In this WSL setup,
`raspberrypi.local` does not resolve, so a chosen router-DNS name or other
verified name-resolution path is required. The unit may be
manually started for read-only work after the rail-off preflight, but cannot
be enabled for automatic boot with this template. The repository build itself
does not install or start a service; the separately performed diagnostics-only
installation is recorded below. A manifest-driven tool now plans, stages, verifies and
rolls back the diagnostics package without starting/enabling it or changing
firewall policy. Exact staging, permission, firewall and rotation steps
are in the [Pi bridge README](../hexapod-pi-bridge/README.md#supervised-deployment).
An actuation unit remains deliberately absent.

### Diagnostics installation — 2026-10-05

The current Pi identity is `raspberrypi.ultrahub`. Router DNS resolved it from
Windows, WSL and the Pi at installation time; no address-change test has been
performed. A DNS-only production certificate bundle was generated outside Git
under `/home/volly/.local/share/hexapod-credentials/robot-001` on WSL. A
single owner-only, **unencrypted** archive for offline transfer is at
`/home/volly/.local/share/hexapod-credentials/robot-001-offline.tgz`
(SHA-256 `bf844236287a5d07173fce4fff76d0816b2913eb5bf92b2603d75209550a65e7`).
Its private CA keys are still on this online host and **must be moved to safe
offline storage**. The control host's runtime leaf and public CAs are
separately installed under `/home/volly/.config/hexapod-bridge`, so moving the
bundle will not break the runtime credential paths.

The current Pi bridge source built natively in an isolated temporary
directory. Its full Pi-native suite passed 14/14 after allowing enough time
for ARM certificate generation and including the IMU test helpers. Only the
Pi leaf key and public CAs were transferred to the
Pi. The manifest-driven package was rehearsed in a temporary filesystem and
then installed under `/usr/local` and `/etc/hexapod-bridge`. Live verification
passed: service account `hexapod` is non-login; credential directory is
`root:hexapod 0750`; leaf key is `hexapod:hexapod 0600`; the systemd unit is
`static` and `inactive`. No service was started or enabled, no firewall rule was
changed, and no actuation command was sent. The installed package includes
its rollback tool and a durable manifest; verification no longer depends on
temporary build paths. Temporary Pi leaf-key copies were hash-matched to the
installed key and then removed. The WSL bundle remains the recovery copy.

At installation, the next gates were offline CA storage, a narrow Pi
firewall, clock health, and the rail-off direct-USB preflight. The later
diagnostic trial below closed the firewall and rail-off preflight items;
the 2026-10-06 repair closed the immediate clock mismatch for that session.
Offline CA storage and sustained clock qualification remain open.
The isolated rail-off ADC excursion is not being pursued further by owner
choice; normal physical supply/cutoff checks still apply. No powered trial is
authorised by this installation.

At the post-install read-only check, the Pi reported NTP synchronized, but
Windows W32Time reported `not synchronized` with 9.23 s root dispersion and
a pending peer. A five-sample check against `time.windows.com` showed roughly
+121 ms offset. WSL reported `NTPSynchronized=yes` while its own
`systemd-timesyncd` was inactive; that flag alone does not establish the
cross-host bound required for 100 ms target leases. Do not infer clock
qualification from the installed certificates or Pi service state.

### Rail-off diagnostics and narrow firewall — 2026-10-05

The operator confirmed the servo rail physically off and the robot supported.
The direct Pico USB preflight sent only HELLO and read commands: protocol 4,
18/18 outputs disabled, rail 0.049 V, current 0 A. The Pi had no active
firewall rules or bridge listener; SSH remained on TCP 22. The operator chose
to allow bridge TCP 9872 from the Windows control host's current DHCP address
`192.168.1.15` only, deliberately failing closed if that address changes.
An isolated `inet hexapod_bridge` nftables table now accepts that source on
9872 and drops other sources on 9872; it has policy accept for unrelated
ports and does not flush existing tables. Its dedicated systemd unit is
enabled and active; the Pi's general `nftables.service` remains disabled.
The diagnostics bridge unit has a `BindsTo`/`After` dependency on that
firewall unit. Verify the chosen source address before each future start;
no DHCP reservation or alternative-source test was performed here.

The first supervised service start exposed two packaging faults, both fixed
and re-verified through the manifest deployment: `getifaddrs()` needs
`AF_NETLINK` in the service's address-family sandbox, and this Pi grants
the Pico `ttyACM0` to `plugdev` rather than `dialout`. The service still
uses the exact USB by-id device and limits device access to `char-ttyACM`.
The read-only probe now pins the numeric Pi address while verifying the
certificate's `raspberrypi.ultrahub` DNS SAN; TLS verification was not
disabled. With a **bench-only** measured +129 ms timestamp adjustment, 30
authenticated state reads passed: TLS 1.3, 18 outputs disabled, maximum rail
0.055 V, current 0 A, median RTT 7.90 ms, p95 9.25 ms. The adjustment is
not part of production control and sends no motor commands. The bridge was
then stopped; it remains `static` and `inactive`, and TCP 9872 is not open.

Clock health was **not qualified on 2026-10-05**. After an elevated Windows time resync,
W32Time reported synchronized but root dispersion remained 7.90 s. Direct
100-sample WSL→Pi bounds were 128.02–130.15 ms, then 138.12–140.20 ms on a
later check. Both exceed the 100 ms target lease and the change needs
investigation before timed commands. At the later check, Windows measured
about +136 ms against `time.windows.com`, whereas the Pi's own time service
reported about +0.3 ms offset and 17.6 ms root distance. This points toward
Windows/WSL clock health, but does not isolate WSL from Windows precisely.
The Pi clock's synchronized flag alone does not override the direct measured
bounds. CA private keys still need moving
offline; no powered trial is authorised.

### Windows and WSL clock repair — 2026-10-06

An overnight recheck found Windows about **0.95 s ahead** of
`time.windows.com`, `time.cloudflare.com`, and `time.google.com` (the three
sources agreed within a few milliseconds). Its time service had no successful
sync between 20:21 and 07:56, intermittently logged DNS failures, and used
the `time.windows.com,0x9` special-poll peer with
`SpecialPollInterval=32768` seconds. The peer displayed roughly 32,600 s
until its next poll. WSL chrony was running with `-x`, which observes NTP
but does **not** discipline the WSL clock; it measured about the same 0.94 s
error. This is a host time-service issue, not a Pi or robot-protocol offset.

Microsoft documents long special-poll intervals on workgroup clients as a
cause of missed synchronization and recommends removing the `0x1` special
poll flag; its high-accuracy guidance uses 64-second polling and a shorter
update interval. The reversible Windows repair is
[`scripts/repair_windows_time.ps1`](../scripts/repair_windows_time.ps1):
inspection is read-only; elevated `-Apply` backs up the previous settings in
`%ProgramData%\Hexapod\clock-backups`, switches to `0x8` client mode and
64-second polling, and restarts/resynchronizes W32Time. `-RestoreFrom`
restores a chosen backup. The operator approved elevation and the script ran:
the prior values are saved at
`C:\ProgramData\Hexapod\clock-backups\w32time-20261006-080600.json`.
Windows now uses `time.windows.com,0x8` and `time.cloudflare.com,0x8`, with
64-second min/max polling, `UpdateInterval=100` and
`FrequencyCorrectRate=2`. After several polls it measured within about
3 ms of Cloudflare instead of 0.95 s. The service reported a successful
sync at 08:10:33 and root dispersion decreased from 8.7 s to 0.27 s.

Windows correction alone did not fix the already-running WSL VM: a direct
100-sample WSL→Pi comparison still put WSL **948–950 ms ahead** of the Pi.
Ubuntu 26.04's WSL chrony was running with `-x`, meaning it observed the
offset but did not adjust the Linux clock; its apparent `PHC0` tracking
status was not proof that `CLOCK_REALTIME` was correct. The original
`/etc/default/chrony` is backed up at
`/etc/default/chrony.hexapod-backup-20261006`; the installed
[`scripts/chrony-wsl-default`](../scripts/chrony-wsl-default) sets
`SYNC_IN_CONTAINER="yes"`, as described by Ubuntu's WSL guidance. After
restarting chrony without `-x`, a fresh 100-sample WSL→Pi bound was
**+1.28 to +3.48 ms** (Pi minus WSL), median midpoint +2.57 ms, median
network RTT 2.63 ms. After another Windows 64-second poll, a second
100-sample bound was **−0.81 to +1.33 ms**, median midpoint +0.38 ms.
Windows root dispersion fell further to about 20 ms; the Pi reported
about +1.6 ms NTP offset. After WSL chrony selected an Ubuntu NTS source,
a third 100-sample bound remained **+0.57 to +2.70 ms**. No WSL shutdown or
robot command was needed.

This closes the immediate >100 ms mismatch for the current session, not the
need for an operational preflight. **Do not treat configuration or a successful
`w32tm /resync` message as qualification**: confirm small offsets against
independent NTP sources and a fresh direct WSL→Pi bound, including after
sleep/resume. Ubuntu warns that active WSL chrony and Hyper-V implicit time
sync can conflict when their sources disagree; both must be monitored.
No target lease is extended to accommodate a bad clock. To restore WSL's
previous observation-only setting, reinstall the saved `/etc/default/chrony`
and restart `chrony.service`.

References: [Microsoft special-poll guidance](https://learn.microsoft.com/en-us/troubleshoot/windows-server/active-directory/w32time-sync-specialpollInterval-ignored),
[Windows high-accuracy configuration](https://learn.microsoft.com/en-us/windows-server/networking/windows-time-service/configuring-systems-for-high-accuracy),
[Ubuntu WSL time synchronization](https://ubuntu.com/wsl/docs/stable/explanation/time-sync/).

## Time and operator authorization

**Latest main-hub remesure — 2026-10-14:** measured Pi-minus-Windows was
approximately−0.5..+2.0 ms; WSL varied between small positive intervals and
−10.8..−8.6 ms across batches while chrony selected/adjusted sources. These are
short current measurements, not a sustained10 ms qualification. One WSL probe
also had101 ms RTT; slow queries widen uncertainty, not necessarily clock error.
Do not copy the tightest interval into a persistent drive setting. Runtime
clock/lease checks and fresh per-session qualification remain mandatory.

The Windows bench probe previously used Python3.12's15.625 ms wall clock;
on the improved network it could falsely report impossible timing. It now
uses the precise Windows API, reports per-run offset bounds/intersection and
has native Windows/Linux tests. No host clock configuration changed. Clock
listeners were Pi loopback-only through authenticated SSH, not new LAN ports.
Sonar polling and11 focused async/sonar/clock CTests passed; **live motor-link
lease qualification was not run**, both bridge services stayed inactive.
See [full remesure](HARDWARE_IMU_CAMPAIGN.md#main-hub-authenticated-sonar-and-clock-remesure--2026-10-14).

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
`Restart=on-failure` configuration. A separate review-only
[`hexapod-pi-bridge-drive.service`](../hexapod-pi-bridge/deploy/hexapod-pi-bridge-drive.service)
template now has `Restart=no`, a required one-use token and the firewall
dependency. The diagnostics installer does not stage it. No actuation-capable
unit is installed, and token creation/installation await physical safety
approval and a reviewed operator procedure.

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

The complete `scripts/verify.sh` rerun on 2026-10-07 passed 117/117 server,
3/3 Servo 2040 host, 1/1 ESP host, 24/24 Pi bridge and scenario smoke on
`bee95cd` plus the current dirty worktree. It does not qualify powered use.

## Still software-open

Deployment checkpoint, 2026-10-14: the installed diagnostics manifest and
`bridge.env` now use replacement Servo2040 `E66598541B622B33`.
Installed-package verification and the subsequent zero-change plan passed.
Binary, credentials, firewall and main-hub guards were unchanged; both motor
bridges remained inactive and the drive base unit is still absent.
The owner deferred the longer rail-off test. This configuration-only update
does not close the qualification items below.
See [deployment evidence](testing-baselines/hardware/servo2040-deployment-device-update-report-2026-10-14-01.json).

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
3. Move the owner-only, unencrypted CA-key archive from the online WSL host
   to safe offline storage. The robot-specific leaf credentials and
   diagnostics-only Pi unit/service identity are already installed and
   verified; the narrow allowlist firewall is active. Recheck the control
   host's DHCP address, DNS resolution, certificate validity and service
   state before another read-only start. No actuation-capable unit is
   installed; that remains a separate, manual, non-restarting design gated
   by physical safety approval.
Power, emergency stop, foot switches, controlled fall/torque-off behavior and
physical disconnect tests remain separate hands-on gates.
