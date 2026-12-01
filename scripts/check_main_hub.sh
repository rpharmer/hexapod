#!/usr/bin/env bash
# Read-only Pi session preflight. Does not change Wi-Fi or start motor services.
set -euo pipefail
if [[ $# -ne 2 || ! "$1" =~ ^[A-Za-z0-9][A-Za-z0-9_.:-]*$ || ! "$2" =~ ^([[:xdigit:]]{2}:){5}[[:xdigit:]]{2}$ ]]; then
    echo 'usage: check_main_hub.sh INTERFACE BSSID' >&2
    exit 2
fi
expected="${2,,}"
actual="$(LC_ALL=C nmcli --terse --escape no --fields IN-USE,BSSID device wifi list ifname "$1" --rescan no |
    sed -n 's/^\*:\([[:xdigit:]:]*\)$/\1/p')"
if [[ "${actual,,}" != "$expected" ]]; then
    echo 'Wi-Fi is disconnected or not on the reviewed main hub; session not qualified.' >&2
    exit 1
fi
echo 'Main-hub Wi-Fi association verified; this does not qualify latency, clocks or motor readiness.'
