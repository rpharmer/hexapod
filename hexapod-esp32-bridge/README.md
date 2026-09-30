# FNK0104N Wi-Fi/UART bridge firmware

On 2026-09-26 the deployment target changed to Raspberry Pi 5 with USB CDC.
This ESP project is retained as an alternative; do not apply ESP provisioning
to the Pi. See [the Linux bridge](../hexapod-pi-bridge/README.md). The portable
session policy and its native tests now live in `hexapod-common` and are shared
by both front-ends.

This is a separate ESP-IDF project for the Freenove FNK0104N (ESP32-S3).
The default firmware starts the P2 UART but opens no network socket. An
unauthenticated TCP listener is available only for an isolated, **servo-off**
protocol bench: it rejects actuator and relay writes. A separate mutual-TLS
build supports the production software path, but it refuses to open a socket
unless hardware secure boot and flash encryption are active. Neither build
has been flashed or tested on a physical board. Do not connect motor power
until the staged hardware campaign is complete.

The bridge forwards complete, CRC-checked `hexapod-common` frames between a
single TCP session and the Servo 2040 UART. It does not originate heartbeats,
servo commands, sensor values, or ACKs. Only a Pico-acknowledged versioned
`HELLO` unlocks diagnostic forwarding. Exactly one request can be awaiting a Pico reply;
wrong-sequence and unsolicited replies are discarded. A disconnected server
loses the epoch, all partial frames are cleared, and a new connection waits
2.2 seconds so the current Pico firmware's 2-second UART-owner timeout can
expire. This delay is a software assumption that still needs a physical test.

## Board and cable boundary

The proposed FNK0104N `P2` signals are GPIO43 TXD0, GPIO44 RXD0 and ground.
The firmware maps UART1 onto GPIO43/44 and routes its application console to
USB Serial/JTAG. Servo 2040's opt-in dual-port build uses GPIO20 TX and
GPIO21 RX on Qw/ST. Thus the candidate signal crossing is:

| FNK0104N P2 | Servo 2040 Qw/ST |
|---|---|
| TXD0 / GPIO43 | RX / GPIO21 |
| RXD0 / GPIO44 | TX / GPIO20 |
| GND | GND |

**Do not connect P2 pin 1 (+5 V) to Pico logic or the servo rail.** Verify
physical connector orientation and 3.3 V levels against the board revision
before connecting any wire. ESP ROM boot/download output may still appear on
GPIO43 before this application runs, despite the USB application console.
Scope it with the Pico connected and servos disconnected. A physical,
Wi-Fi-independent emergency stop and a tested loss-of-link policy remain
mandatory before powered trials.

Board references: [Freenove FNK0104N schematic](https://github.com/Freenove/Freenove_ESP32_S3_Display/blob/main/Schematic/3.5inch_ESP32-S3_Display_Schematic.pdf),
[Pimoroni Servo 2040 schematic](https://cdn.shopify.com/s/files/1/0174/1800/files/servo2040_schematic.pdf?v=1648817752),
[ESP-IDF UART guide](https://docs.espressif.com/projects/esp-idf/en/v5.3.3/esp32s3/api-reference/peripherals/uart.html).

## Native protocol tests

From the repository root, with CMake and a C++17 compiler:

```bash
cmake -S hexapod-esp32-bridge/tests -B hexapod-esp32-bridge/build-host
cmake --build hexapod-esp32-bridge/build-host
ctest --test-dir hexapod-esp32-bridge/build-host --output-on-failure
```

These do not require ESP-IDF or hardware. They cover handshake, framing,
stale responses, disconnect, quarantine and response timeout.

## ESP-IDF build (not yet hardware-verified)

The WSL toolchain is ESP-IDF **v5.5.5** at
`/home/volly/esp/esp-idf-v5.5.5`, with tools installed under
`/home/volly/.espressif`. Activate it only in the shell used for this build:

```bash
export PATH=/home/volly/esp/prereqs/usr/bin:$PATH
export LD_LIBRARY_PATH=/home/volly/esp/prereqs/usr/lib/x86_64-linux-gnu${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}
. /home/volly/esp/esp-idf-v5.5.5/export.sh
cd /home/volly/pico/hexapod/hexapod-esp32-bridge
idf.py build
```

The `prereqs` directory contains user-local Ubuntu `gperf`, `ninja-build`,
and `libusb-1.0-0` packages because this WSL user cannot install system
packages unattended. On another Linux installation, follow the
[official ESP-IDF 5.5.5 setup guide](https://docs.espressif.com/projects/esp-idf/en/v5.5.5/esp32s3/get-started/linux-macos-setup.html)
and use its normal prerequisite packages. For a new project configuration,
select the target before building:

```bash
idf.py set-target esp32s3
idf.py build
```

The default listener-off, opt-in bench, and security-configured mutual-TLS
profiles have build checks on ESP-IDF v5.5.5. These are software checks only:
**no board was flashed or electrically tested**. The repository default remains
listener-off.

To run a **servo-off, isolated**
Wi-Fi bench, use `idf.py menuconfig` and explicitly enable
`Hexapod ESP32 bridge (bench only) → Enable unauthenticated TCP listener`,
then provide bench SSID/password. `sdkconfig` is ignored by Git because it
contains the Wi-Fi password. The candidate UART speed is 1 Mbaud and must be
measured, not assumed. Never commit credentials or reuse demonstration keys.

## Authenticated Wi-Fi profile (not yet hardware-qualified)

The Linux server connects to one ESP32-S3 IPv4 address with mutual TLS. The
ESP certificate must contain that numeric address as an **IP subjectAltName**;
the server verifies both its issuing CA and that address. The ESP verifies a
client certificate against its provisioned server CA. Use device-specific
credentials and a reachable NTP source; the listener waits for valid time so
certificate dates can be checked. TLS requests carry a 100 ms command-age
limit. A disconnect discards the session and requires a new HELLO and explicit
servo re-arm; it never replays a target.

To **build** this profile, select Secure Boot v2 with a protected signing key,
flash encryption **Release** mode, NVS encryption using flash-encryption key
protection, the `Single factory app, no OTA, encrypted NVS` partition table,
and `Hexapod ESP32 bridge → Enable mutual-TLS listener` in `idf.py menuconfig`.
Set the partition-table offset to at least `0x10000` for this toolchain's
signed bootloader; verify the built bootloader still fits. A test-only signing
key must never be used for a robot. These configuration settings can burn
irreversible eFuses on first boot: **building is not permission to flash or
boot the image**. Follow Espressif's device-specific [Secure Boot v2](https://docs.espressif.com/projects/esp-idf/en/v5.5.5/esp32s3/security/secure-boot-v2.html)
and [flash encryption](https://docs.espressif.com/projects/esp-idf/en/v5.5.5/esp32s3/security/flash-encryption.html)
workflows with a recovery/key-custody plan before touching a board.

After creating a per-robot CA, an ESP certificate/key, and a separate Linux
client certificate/key, run this from `hexapod-esp32-bridge/` with ESP-IDF
activated to generate two **private** partition images (never commit them):

```bash
python provision_nvs.py \
  --ssid ROBOT_SSID --password-file /secure/wifi-password.txt \
  --ntp-host 192.0.2.10 \
  --server-ca /secure/server-client-ca.pem \
  --bridge-cert /secure/esp-ip-san.pem \
  --bridge-key /secure/esp-private-key.pem \
  --output /secure/bridge-nvs.bin \
  --key-output /secure/bridge-nvs-key.bin
```

The first image belongs in the partition named `nvs`, the second in the
`nvs_key` partition. The generator emits encrypted NVS data, but its separate
key image is sensitive and relies on the ESP's flash encryption to be
protected at rest. Read offsets from **that build's** partition table; do not
hard-code offsets or flash an image twice. The temporary CSV is private and
removed on exit. The provisioning helper does not flash anything.

Launch the Linux server in serial runtime mode with
`--hardware-link wifi --hardware-host <ESP IPv4> --hardware-port 9872`
plus `--hardware-ca-file`, `--hardware-client-cert` and
`--hardware-client-key`. The private key must be readable only by its owner.
Do not use `tcp-loopback` for the real bridge.

ESP-IDF recommends creating sockets only after `IP_EVENT_STA_GOT_IP` and
recreating them after Wi-Fi disconnect or IP change; this firmware follows
that lifecycle. It also requires the board to be electrically checked, a
Wi-Fi-independent emergency stop, and measured loss-of-link behavior before
motor power is attached.
ESP-IDF recommends creating sockets only after `IP_EVENT_STA_GOT_IP` and
recreating them after Wi-Fi disconnect or IP change; this firmware follows
that lifecycle ([station guide](https://docs.espressif.com/projects/esp-idf/en/latest/esp32s3/api-guides/wifi-driver/station-scenarios.html)).

The full delivery and physical-readiness gates are tracked in
[the hardware campaign](../docs/HARDWARE_WIFI_BRIDGE_CAMPAIGN.md).
