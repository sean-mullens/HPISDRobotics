#!/usr/bin/env bash
# Nov 23: the brain flies ON the Pi (dexi-brain.service). The laptop only watches - dashboard through ssh.
# Wi-Fi drops mid-route: the route keeps going, this reconnects by itself. RC kill switch is still the kill.
# flight_logs come down into backend/flight_logs every PULL_EVERY_S while it runs, and once more on Ctrl-C.
#
#   ./watch.sh
cd "$(dirname "$0")"

PI_SSH=$(python3 -c 'from config import PI_SSH; print(PI_SSH)')
PORT=$(python3 -c 'from config import DASHBOARD_PORT; print(DASHBOARD_PORT)')
NET=$(python3 -c 'from config import PI_ADDRESS; print(PI_ADDRESS.rsplit(".", 1)[0])')   # DEXI Wi-Fi subnet
SSH_OPTS="-o ConnectTimeout=3 -o ServerAliveInterval=2 -o ServerAliveCountMax=2 -o ExitOnForwardFailure=yes -o BatchMode=yes"

# a laptop main.py is a 2nd rosbridge client: the brain's sole-owner check then refuses to fly (both of them)
if lsof -nP -iTCP:"$PORT" -sTCP:LISTEN >/dev/null 2>&1; then
    echo "something on this laptop already owns port $PORT - stop the laptop dashboard (python3 main.py) first; the brain is on the Pi now"
    exit 1
fi

# Dec 4: a passphrase key can't answer BatchMode - load any passphrase the keychain already has into the agent
ssh-add --apple-load-keychain 2>/dev/null

# Nov 23: no key on the Pi = BatchMode "Permission denied" forever. install the one ~/.ssh/config picks, password once
if ! ssh $SSH_OPTS -o ControlPath=none "$PI_SSH" true 2>/dev/null; then
    nc -z -G 3 "${PI_SSH#*@}" 22 2>/dev/null || { echo "can't reach the drone - join DEXI Wi-Fi first"; exit 1; }
    # Dec 4: other laptops have no ~/.ssh/config entry - first key that exists, or make one
    KEY=""
    for k in $(ssh -G "${PI_SSH#*@}" 2>/dev/null | awk '/^identityfile/{print $2}'); do
        k="${k/#\~/$HOME}"; [ -f "$k.pub" ] && { KEY="$k"; break; }
    done
    [ -n "$KEY" ] || { KEY="$HOME/.ssh/id_ed25519"; mkdir -p -m 700 "$HOME/.ssh"; ssh-keygen -q -t ed25519 -N "" -f "$KEY" </dev/null || exit 1; }
    echo "the Pi doesn't know this laptop's key yet - type the Pi password ONCE:"
    ssh-copy-id -i "$KEY.pub" "$PI_SSH" >/dev/null || exit 1
    # Dec 4 (Sam's laptop): key had a passphrase - ask it once, keychain remembers it from then on
    ssh-add --apple-use-keychain "$KEY" 2>/dev/null
fi

# Dec 1: dashboard never came up and Claude can't reach the Pi (user flips Wi-Fi to prompt) -> the Pi's side lands in a local file
STATUS=backend/flight_logs/brain_status.txt
brain_status() {
    mkdir -p backend/flight_logs
    # Dec 1: off DEXI Wi-Fi the ssh times out - keep the last good copy instead of overwriting it with the timeout
    { date; ssh $SSH_OPTS "$PI_SSH" "systemctl status dexi-brain dexi-rosbridge dexi-agent --no-pager -n 0; echo; ss -ltnp | grep -E ':($PORT|9090|5760) '; echo '--- journal'; journalctl -u dexi-brain -n 150 --no-pager; echo '--- log.txt'; tail -n 150 ~/Dexi/backend/log.txt; true"; } > "$STATUS.tmp" 2>&1 \
        && mv "$STATUS.tmp" "$STATUS"
}

PULL_EVERY_S=10      # Dec 1: pull as it goes - a Wi-Fi drop or dead laptop still has every flight up to the last pass
sync_logs() { rsync -az -e "ssh $SSH_OPTS" "$PI_SSH:~/Dexi/backend/flight_logs/" backend/flight_logs/; }
(while sleep "$PULL_EVERY_S"; do sync_logs 2>/dev/null; brain_status; done) &
PULLER=$!
trap 'kill $PULLER 2>/dev/null' EXIT    # background jobs ignore Ctrl-C in a script - kill it ourselves

pull() {
    kill $PULLER 2>/dev/null
    echo; echo "pulling flight logs off the drone..."
    sync_logs \
        && echo "done -> backend/flight_logs (folder names use the Pi's clock - no internet there, may be off)" \
        || echo "couldn't pull - rejoin DEXI Wi-Fi and rerun ./watch.sh, then Ctrl-C"
    exit 0
}
trap pull INT TERM

# Nov 23: the Mac quietly hopped to the phone hotspot (172.20.10.x) - DEXI has no internet, macOS prefers the phone
wifi_hint() { ifconfig | grep -q "inet $NET\." || echo "   the Mac is NOT on DEXI Wi-Fi (Wi-Fi = $(ipconfig getifaddr en0 || echo off)) - rejoin dexi-7968, turn off Auto-Join for the other network"; }

# Nov 23: update.sh/doctor.sh restart the brain, ~20 s on the CM4 -> "channel 2: open failed: Connection refused" until then
echo "waiting for the brain's dashboard on the drone (up to 60 s)..."
ssh $SSH_OPTS "$PI_SSH" "for i in \$(seq 60); do curl -s -o /dev/null -m 1 http://127.0.0.1:$PORT/ && exit 0; printf .; sleep 1; done; exit 1" \
    && echo " up" \
    || { echo; echo "brain dashboard not answering - saved the Pi's side to $STATUS (refreshed every pull - switch Wi-Fi, tell Claude)"; wifi_hint; }
brain_status
(sleep 2; open "http://127.0.0.1:$PORT/") &
while true; do
    ssh -N $SSH_OPTS -L "$PORT:127.0.0.1:$PORT" "$PI_SSH" \
        && break
    echo "$(date +%T) no link to the drone (it keeps flying on its own) - reconnecting... (Ctrl-C = stop + pull logs)"
    wifi_hint
    sleep 1
done
