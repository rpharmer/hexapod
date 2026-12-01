#!/usr/bin/env python3
"""Offline robot TLS bundle creation and read-only installed-credential checks."""

import argparse
import ipaddress
import json
import os
from pathlib import Path
import re
import secrets
import shutil
import stat
import subprocess
import sys


REPO_ROOT = Path(__file__).resolve().parents[2]


class CredentialError(Exception):
    pass


def openssl(*args, input_data=None):
    try:
        result = subprocess.run(
            ["openssl", *map(str, args)], capture_output=True,
            check=False, timeout=30,
            **({"input": input_data} if input_data is not None
               else {"stdin": subprocess.DEVNULL}),
        )
    except (subprocess.TimeoutExpired, FileNotFoundError) as exc:
        raise CredentialError("OpenSSL is unavailable or timed out") from exc
    if result.returncode:
        raise CredentialError("OpenSSL rejected a certificate or key operation")
    return result.stdout.decode("utf-8", errors="replace").strip()


def pi_address(value):
    try:
        address = ipaddress.IPv4Address(value)
    except ipaddress.AddressValueError as exc:
        raise CredentialError("Pi address must be a numeric IPv4 address") from exc
    if address.is_unspecified or address.is_loopback or address.is_multicast or \
            address.is_link_local or address.is_reserved:
        raise CredentialError("Pi address must be a unicast LAN IPv4 address")
    return str(address)

def pi_dns_name(value):
    if not value or len(value) > 253 or value.endswith("."):
        raise CredentialError("Pi DNS name must be a configured hostname")
    labels = value.split(".")
    if any(not 1 <= len(label) <= 63 or
           not re.fullmatch(r"[A-Za-z0-9](?:[A-Za-z0-9-]*[A-Za-z0-9])?", label)
           for label in labels):
        raise CredentialError("Pi DNS name has an invalid label")
    try:
        ipaddress.ip_address(value)
    except ValueError:
        return value.lower()
    raise CredentialError("Pi DNS name must not be an IP address")


def fingerprint_and_expiry(path):
    fingerprint = openssl("x509", "-in", path, "-noout", "-fingerprint", "-sha256")
    expiry = openssl("x509", "-in", path, "-noout", "-enddate")
    return {"certificate_sha256": fingerprint.split("=", 1)[-1],
            "expires": expiry.split("=", 1)[-1]}


def require_public_ca(path, min_valid_days):
    if not path.is_file():
        raise CredentialError("a required CA certificate is missing")
    extension = openssl("x509", "-in", path, "-noout", "-ext", "basicConstraints")
    if "CA:TRUE" not in extension:
        raise CredentialError("trust or issuer certificate is not a CA")
    openssl("x509", "-in", path, "-noout", "-checkend",
            str(min_valid_days * 86400))


def check(role, issuer_ca, peer_ca, cert, key, ip, min_valid_days, dns=None,
          enforce_owner=True):
    if role not in ("pi", "control"):
        raise CredentialError("unknown credential role")
    if min_valid_days < 0 or min_valid_days > 3650:
        raise CredentialError("invalid minimum validity")
    require_public_ca(issuer_ca, min_valid_days)
    require_public_ca(peer_ca, min_valid_days)
    if issuer_ca.read_bytes() == peer_ca.read_bytes():
        raise CredentialError("local identity and peer trust must use distinct CAs")
    if not cert.is_file() or not key.is_file() or key.is_symlink():
        raise CredentialError("leaf certificate or regular private key is missing")
    key_stat = key.stat()
    if (enforce_owner and key_stat.st_uid != os.geteuid()) or \
            not stat.S_ISREG(key_stat.st_mode) or \
            not (key_stat.st_mode & stat.S_IRUSR) or key_stat.st_mode & 0o077:
        raise CredentialError("private key must be owned by this user and owner-only")
    purpose = "sslserver" if role == "pi" else "sslclient"
    verify = ["verify", "-CAfile", issuer_ca, "-purpose", purpose]
    if role == "pi":
        if ip is None and dns is None:
            raise CredentialError("Pi certificate needs a configured DNS name or IP")
        if ip is not None:
            openssl(*verify, "-verify_ip", pi_address(ip), cert)
        if dns is not None:
            dns = pi_dns_name(dns)
            san = openssl("x509", "-in", cert, "-noout", "-ext", "subjectAltName")
            if dns not in [name.lower() for name in re.findall(r"DNS:([^,\s]+)", san)]:
                raise CredentialError("Pi certificate lacks the exact DNS SAN")
            openssl(*verify, "-verify_hostname", dns, cert)
    else:
        if ip is not None or dns is not None:
            raise CredentialError("control client certificate has no Pi address")
        openssl(*verify, cert)
    eku = openssl("x509", "-in", cert, "-noout", "-ext", "extendedKeyUsage")
    required_eku = "TLS Web Server Authentication" if role == "pi" \
        else "TLS Web Client Authentication"
    if required_eku not in eku:
        raise CredentialError("leaf certificate lacks its explicit TLS purpose")
    constraints = openssl("x509", "-in", cert, "-noout", "-ext", "basicConstraints")
    if "CA:FALSE" not in constraints:
        raise CredentialError("leaf certificate must explicitly be non-CA")
    openssl("x509", "-in", cert, "-noout", "-checkend",
            str(min_valid_days * 86400))
    if openssl("x509", "-in", cert, "-pubkey", "-noout") != \
            openssl("pkey", "-in", key, "-pubout"):
        raise CredentialError("leaf certificate and private key do not match")
    return {"role": role, **fingerprint_and_expiry(cert),
            "issuer_ca_sha256": fingerprint_and_expiry(issuer_ca)["certificate_sha256"],
            "peer_ca_sha256": fingerprint_and_expiry(peer_ca)["certificate_sha256"],
            "minimum_valid_days": min_valid_days}


def generate_key(path):
    openssl("genpkey", "-algorithm", "RSA", "-pkeyopt", "rsa_keygen_bits:3072",
            "-out", path)
    path.chmod(0o600)


def generate_ca(folder, name):
    key, cert = folder / (name + ".key"), folder / (name + ".pem")
    generate_key(key)
    openssl("req", "-new", "-x509", "-sha256", "-days", "3650",
            "-key", key, "-out", cert, "-subj", "/CN=Hexapod " + name,
            "-addext", "basicConstraints=critical,CA:TRUE,pathlen:0",
            "-addext", "keyUsage=critical,keyCertSign,cRLSign")
    return cert, key


def generate_leaf(folder, name, issuer_cert, issuer_key, usage,
                  san_ip=None, san_dns=None):
    key, csr, cert = (folder / (name + suffix)
                      for suffix in (".key", ".csr", ".pem"))
    generate_key(key)
    openssl("req", "-new", "-sha256", "-key", key, "-out", csr,
            "-subj", "/CN=Hexapod " + name)
    extensions = ("[leaf]\n"
                  "basicConstraints=critical,CA:FALSE\n"
                  "keyUsage=critical,digitalSignature,keyEncipherment\n"
                  "extendedKeyUsage=" + usage + "\n")
    names = []
    if san_ip:
        names.append("IP:" + san_ip)
    if san_dns:
        names.append("DNS:" + san_dns)
    if names:
        extensions += "subjectAltName=" + ",".join(names) + "\n"
    openssl("x509", "-req", "-sha256", "-days", "365",
            "-in", csr, "-CA", issuer_cert, "-CAkey", issuer_key,
            "-set_serial", "0x" + secrets.token_hex(16),
            "-out", cert, "-extfile", "/dev/stdin", "-extensions", "leaf",
            input_data=extensions.encode())
    csr.unlink()
    return cert, key


def create(folder, ip, dns=None):
    if ip is None and dns is None:
        raise CredentialError("specify a Pi DNS name, IP, or both")
    ip = pi_address(ip) if ip is not None else None
    dns = pi_dns_name(dns) if dns is not None else None
    requested = folder.expanduser()
    if requested.is_symlink():
        raise CredentialError("destination may not be a symlink")
    folder = requested.resolve()
    if not requested.is_absolute():
        raise CredentialError("credential bundle destination must be absolute")
    if folder == REPO_ROOT or REPO_ROOT in folder.parents:
        raise CredentialError("credential bundle must be outside the repository")
    if folder.exists():
        raise CredentialError("destination already exists; never overwrite credentials")
    if not folder.parent.is_dir():
        raise CredentialError("destination parent must already exist")
    # The bundle is deliberately kept offline. Only selected public certificates
    # and each host's own private leaf key are copied to deployed hosts.
    old_umask = os.umask(0o077)
    try:
        folder.mkdir(mode=0o700)
        try:
            pi_ca, pi_ca_key = generate_ca(folder, "pi-ca")
            control_ca, control_ca_key = generate_ca(folder, "control-ca")
            pi_cert, pi_key = generate_leaf(
                folder, "pi-server", pi_ca, pi_ca_key, "serverAuth", ip, dns)
            control_cert, control_key = generate_leaf(
                folder, "control-client", control_ca, control_ca_key, "clientAuth")
            report = {
                "pi": check("pi", pi_ca, control_ca, pi_cert, pi_key, ip, 30, dns),
                "control": check("control", control_ca, pi_ca,
                                 control_cert, control_key, None, 30),
                "pi_ca": fingerprint_and_expiry(pi_ca),
                "control_ca": fingerprint_and_expiry(control_ca),
                "pi_ip": ip,
                "pi_dns": dns,
                "note": "CA private keys stay offline; this bundle is not deployed intact",
            }
            (folder / "manifest.json").write_text(
                json.dumps(report, indent=2, sort_keys=True) + "\n")
        except BaseException:
            shutil.rmtree(folder)
            raise
    finally:
        os.umask(old_umask)
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="command", required=True)
    creator = commands.add_parser("create", help="create an offline, non-overwriting bundle")
    creator.add_argument("--output", type=Path, required=True)
    creator.add_argument("--pi-ip")
    creator.add_argument("--pi-dns")
    checker = commands.add_parser("check", help="validate one deployed host's credentials")
    checker.add_argument("--role", choices=("pi", "control"), required=True)
    checker.add_argument("--issuer-ca", type=Path, required=True)
    checker.add_argument("--peer-ca", type=Path, required=True)
    checker.add_argument("--cert", type=Path, required=True)
    checker.add_argument("--key", type=Path, required=True)
    checker.add_argument("--pi-ip")
    checker.add_argument("--pi-dns")
    checker.add_argument("--min-valid-days", type=int, default=30)
    args = parser.parse_args()
    try:
        if args.command == "create":
            report = create(args.output, args.pi_ip, args.pi_dns)
        else:
            report = check(args.role, args.issuer_ca, args.peer_ca,
                           args.cert, args.key, args.pi_ip, args.min_valid_days,
                           args.pi_dns)
    except (CredentialError, OSError) as exc:
        print("credential check failed: " + str(exc), file=sys.stderr)
        return 1
    print(json.dumps(report, sort_keys=True))
    return 0


if __name__ == "__main__":
    sys.exit(main())
