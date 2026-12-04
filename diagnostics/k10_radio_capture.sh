#!/usr/bin/env bash
# Bench capture for a K10 on the home's 2.4 GHz Wi-Fi while the PC uses Ethernet.
set -euo pipefail
export LC_ALL=C

if (( EUID != 0 )) || (( $# != 3 )); then
    echo "Usage: sudo bash $0 WIFI_INTERFACE ROUTER_SSID K10_WIFI_MAC" >&2
    exit 2
fi
wifi=$1
ssid=$2
k10=$3

if [[ $(nmcli radio wifi) != disabled || $(nmcli -g GENERAL.NM-MANAGED device show "$wifi") != yes ]]; then
    echo "Start with the PC's Wi-Fi disabled and the adapter managed by NetworkManager." >&2
    exit 2
fi
if ! iw dev "$wifi" info | grep -Eq '^[[:space:]]*type managed$'; then
    echo "Expected a managed physical Wi-Fi interface." >&2
    exit 2
fi

restore() {
    ip link set "$wifi" down 2>/dev/null || true
    if iw dev "$wifi" info | grep -Eq '^[[:space:]]*type monitor$'; then
        iw dev "$wifi" set type managed || echo "Could not restore Wi-Fi interface type." >&2
    fi
    nmcli radio wifi off || true
    nmcli device set "$wifi" managed yes || true
}
trap restore EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
nmcli device set "$wifi" managed no
nmcli radio wifi on
ip link set "$wifi" up

echo "Searching for the router on 2.4 GHz." >&2
aps=$(iw dev "$wifi" scan freq 2412 2417 2422 2427 2432 2437 2442 2447 2452 2457 2462 2467 2472 passive |
    awk -v ssid="$ssid" '
        /^BSS / { mac=substr($2,1,17); freq="" }
        $1=="freq:" && $2 ~ /^[0-9]+([.][0-9]+)?$/ { freq=int($2) }
        /^[[:space:]]*SSID:/ { sub(/^[[:space:]]*SSID: /,""); if ($0 == ssid && freq) print freq, mac }
    ' | sort -u)
if [[ -z "$aps" || "$aps" == *$'\n'* ]]; then
    echo "Expected exactly one 2.4 GHz BSSID for $ssid. Found:" >&2
    printf '%s\n' "$aps" >&2
    exit 1
fi
read -r freq bssid <<< "$aps"
if [[ ! "$freq" =~ ^[0-9]+$ ]] || (( freq < 2412 || freq > 2472 )); then
    echo "Unexpected 2.4 GHz frequency: $freq" >&2
    exit 1
fi
echo "Monitoring $bssid at $freq MHz." >&2
ip link set "$wifi" down
iw dev "$wifi" set type monitor
iw dev "$wifi" set monitor control otherbss
ip link set "$wifi" up
iw dev "$wifi" set freq "$freq" HT20

# Verify reception before asking the controller to send heartbeats.
if ! timeout --signal=INT 8 tcpdump --immediate-mode -i "$wifi" \
    -y IEEE802_11_RADIO -n -c 1 "wlan type mgt subtype beacon and wlan addr2 $bssid" >/dev/null; then
    echo "No router beacon received in monitor mode on $freq MHz." >&2
    exit 1
fi

printf '# freq_mhz=%s bssid=%s k10=%s started_utc=%s\n' "$freq" "$bssid" "$k10" "$(date -u +%FT%TZ)"
filter="wlan addr1 $k10 or wlan addr2 $k10 or (wlan type ctl subtype ack and wlan addr1 $bssid)"
# Text output only, with the packet data omitted.
timeout --signal=INT 180 tcpdump --immediate-mode -i "$wifi" -y IEEE802_11_RADIO \
    -l -tt -e -n -vv "$filter" || { status=$?; [[ $status == 124 ]]; }
