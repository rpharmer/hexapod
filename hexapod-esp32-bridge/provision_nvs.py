#!/usr/bin/env python3
"""Create encrypted NVS data and its key partition for one bridge."""

import argparse
import csv
import getpass
import os
from pathlib import Path
import subprocess
import sys
import tempfile


PARTITION_SIZE = 0x6000  # ESP-IDF's default 24 KiB NVS partition at 0x9000.


def readable_pem(path: Path, label: str) -> Path:
    resolved = path.resolve(strict=True)
    if not resolved.is_file() or resolved.stat().st_size > 4095:
        raise ValueError(f"{label} must be a PEM file smaller than 4096 bytes")
    if "-----BEGIN " not in resolved.read_text(encoding="ascii"):
        raise ValueError(f"{label} does not look like PEM")
    return resolved


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--ssid", required=True)
    parser.add_argument("--password-file", type=Path,
                        help="file containing only the Wi-Fi password; omit for a hidden prompt")
    parser.add_argument("--ntp-host", required=True,
                        help="reachable NTP host, including on an isolated robot LAN")
    parser.add_argument("--server-ca", required=True, type=Path,
                        help="private CA that signed the Linux server client certificate")
    parser.add_argument("--bridge-cert", required=True, type=Path,
                        help="certificate with the ESP bridge's IPv4 subjectAltName")
    parser.add_argument("--bridge-key", required=True, type=Path)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--key-output", required=True, type=Path,
                        help="separate nvs_key partition image; keep private")
    args = parser.parse_args()

    idf_path = os.environ.get("IDF_PATH")
    if not idf_path:
        parser.error("activate ESP-IDF's export.sh first (IDF_PATH is missing)")
    generator = (Path(idf_path) / "components/nvs_flash/nvs_partition_generator/"
                 "nvs_partition_gen.py")
    if not generator.is_file():
        parser.error("ESP-IDF NVS partition generator was not found")

    password = (args.password_file.read_text(encoding="utf-8").rstrip("\r\n")
                if args.password_file else getpass.getpass("Wi-Fi password: "))
    if not 1 <= len(args.ssid.encode("utf-8")) <= 31:
        parser.error("SSID must be 1..31 UTF-8 bytes for the current UART bridge")
    if not 8 <= len(password.encode("utf-8")) <= 63:
        parser.error("Wi-Fi password must be 8..63 UTF-8 bytes")
    if not 1 <= len(args.ntp_host.encode("utf-8")) <= 127:
        parser.error("NTP host must be 1..127 UTF-8 bytes")
    try:
        server_ca = readable_pem(args.server_ca, "server CA")
        bridge_cert = readable_pem(args.bridge_cert, "bridge certificate")
        bridge_key = readable_pem(args.bridge_key, "bridge private key")
    except (OSError, UnicodeError, ValueError) as exc:
        parser.error(str(exc))

    output = args.output.resolve()
    key_output = args.key_output.resolve()
    if output == key_output or output.exists() or key_output.exists():
        parser.error("outputs must be distinct, new files; refusing to overwrite")
    output.parent.mkdir(parents=True, exist_ok=True)
    key_output.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix="hexapod-nvs-") as temporary:
        csv_path = Path(temporary) / "credentials.csv"
        fd = os.open(csv_path, os.O_CREAT | os.O_EXCL | os.O_WRONLY, 0o600)
        with os.fdopen(fd, "w", newline="", encoding="utf-8") as stream:
            writer = csv.writer(stream)
            writer.writerow(("key", "type", "encoding", "value"))
            writer.writerow(("bridge", "namespace", "", ""))
            writer.writerow(("wifi_ssid", "data", "string", args.ssid))
            writer.writerow(("wifi_pass", "data", "string", password))
            writer.writerow(("ntp_host", "data", "string", args.ntp_host))
            writer.writerow(("server_ca", "file", "string", server_ca))
            writer.writerow(("bridge_cert", "file", "string", bridge_cert))
            writer.writerow(("bridge_key", "file", "string", bridge_key))
        try:
            subprocess.run((sys.executable, str(generator), "encrypt",
                            str(csv_path), str(output), str(PARTITION_SIZE),
                            "--keygen", "--keyfile", str(key_output)), check=True)
        except Exception:
            output.unlink(missing_ok=True)
            key_output.unlink(missing_ok=True)
            raise
    output.chmod(0o600)
    key_output.chmod(0o600)
    print(f"Created encrypted NVS image {output} and private NVS key partition {key_output}")
    print("These images do not enable secure boot or flash encryption; do not flash them until the device-specific security procedure is approved.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
