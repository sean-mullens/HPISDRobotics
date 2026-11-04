#!/usr/bin/env bash
# Hop onto the drone wifi, run a command, hop back. The drone wifi has no internet,
# so this lets Claude (or you) reach the Pi without staying offline.
#   ./hop.sh 'ssh dexi@192.168.4.1 uptime'
#   ./hop.sh                 # no command = just sit on the drone wifi for HOLD seconds
# Passwords go in wifi.local (gitignored), one per line:  SSID=password
# Missing from wifi.local -> falls back to the macOS keychain (may pop a dialog).
cd "$(dirname "$0")"

# ---- SETTINGS ----
IFACE=en0
HOME_SSID="hpisdtemp"
DRONE_SSID="AVR Electronic Dysfunction"
PI=192.168.4.1                 # Compute Kit wifi address (always this on the drone wifi)
WAIT=45                        # seconds to wait for each network to come up
HOLD=30

say() { echo "$(date +%T) [hop] $*" >&2; }

pass() {
    local p; p=$(grep -m1 "^$1=" wifi.local 2>/dev/null | cut -d= -f2-)
    [ -n "$p" ] || p=$(security find-generic-password -D "AirPort network password" -a "$1" -w 2>/dev/null)
    echo "$p"
}

on_drone() { nc -z -G1 "$PI" 22 2>/dev/null; }
on_home()  { curl -sI -m3 https://api.anthropic.com >/dev/null 2>&1; }

# networksetup exits 0 even when the join fails, so poll the check instead
join() {
    local ssid=$1 check=$2
    say "joining '$ssid'"
    networksetup -setairportnetwork "$IFACE" "$ssid" "$(pass "$ssid")" >&2
    for _ in $(seq "$WAIT"); do $check && { say "on '$ssid'"; return 0; }; sleep 1; done
    say "'$ssid' didn't come up ($PI routes via $(route -n get "$PI" 2>/dev/null | awk '/interface/{print $2}'))"
    return 1
}

go_home() { on_home || join "$HOME_SSID" on_home || join "$HOME_SSID" on_home; }
trap go_home EXIT

join "$DRONE_SSID" on_drone || exit 1
if [ $# -eq 0 ]; then sleep "$HOLD"; else bash -c "$*"; fi
rc=$?
say "command exit $rc, heading home"
exit $rc
