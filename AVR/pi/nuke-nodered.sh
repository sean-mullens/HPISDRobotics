#!/usr/bin/env bash
# Permanently stop Node-RED from starting on this Pi. The DroneBlocks Compute Kit image
# ships it as a docker container (droneblocks/dexi-node-red); older setups used
# systemd / pm2 / rc.local / cron. This checks all of them and disables what it
# finds.
#
# It DISABLES, never deletes - re-enable later with the printed command if needed.
# It does NOT touch :8080 (that's code-server on this image, not Node-RED) - the
# AVR agent runs on :8088.
#
#   bash ~/AVR/pi/nuke-nodered.sh
set -u
say() { printf '[nuke-nodered] %s\n' "$*"; }

# 1. system-wide systemd units -----------------------------------------------
for u in nodered nodered.service node-red node-red.service; do
    if systemctl list-unit-files 2>/dev/null | grep -q "^${u%.service}.service"; then
        say "system unit $u -> stop + disable"
        sudo systemctl disable --now "$u" 2>/dev/null
    fi
done

# 2. per-user systemd units (the drone user may run it as a --user service + lingering) -
for unit in $(systemctl --user list-unit-files 2>/dev/null | awk '/node-?red/{print $1}'); do
    say "user unit $unit -> stop + disable"
    systemctl --user disable --now "$unit" 2>/dev/null
done
if loginctl show-user "$USER" 2>/dev/null | grep -q 'Linger=yes'; then
    say "disabling user-service lingering for $USER (re-enable: sudo loginctl enable-linger $USER)"
    sudo loginctl disable-linger "$USER"
fi

# 3. pm2 --------------------------------------------------------------------
if command -v pm2 >/dev/null 2>&1; then
    if pm2 list 2>/dev/null | grep -qi 'node-red\|nodered'; then
        say "pm2 process -> delete + save"
        pm2 delete node-red 2>/dev/null || pm2 delete nodered 2>/dev/null
        pm2 save 2>/dev/null
    fi
    if systemctl list-unit-files 2>/dev/null | grep -q '^pm2-'; then
        say "pm2 startup unit present -> disabling (re-enable: pm2 startup)"
        sudo systemctl disable --now "pm2-$USER" 2>/dev/null
    fi
fi

# 3b. docker - the droneblocks image runs node-red as a container ------------
if command -v docker >/dev/null 2>&1; then
    for c in $(sudo docker ps -a --format '{{.Names}}' 2>/dev/null | grep -Ei 'node-?red'); do
        say "docker container $c -> restart=no + stop  (undo: sudo docker start $c)"
        sudo docker update --restart=no "$c" 2>/dev/null
        sudo docker stop "$c" 2>/dev/null
    done
fi

# 4. /etc/rc.local -------------------------------------------------------------
if [ -f /etc/rc.local ] && grep -qi 'node-red\|nodered' /etc/rc.local; then
    say "commenting node-red lines out of /etc/rc.local (backup: /etc/rc.local.bak)"
    sudo cp /etc/rc.local /etc/rc.local.bak
    sudo sed -i 's/^\([^#].*node-\?red\)/# \1/I' /etc/rc.local
fi

# 5. cron @reboot (root + current user) --------------------------------------
for who in "" "sudo"; do
    if $who crontab -l 2>/dev/null | grep -qi 'node-red\|nodered'; then
        say "removing node-red @reboot line from ${who:-$USER} crontab"
        $who crontab -l 2>/dev/null | grep -vi 'node-red\|nodered' | $who crontab -
    fi
done

# 6. report anything still calling itself node-red --------------------------
leftover=$(pgrep -af 'node-red' | grep -v nuke-nodered || true)
if [ -n "$leftover" ]; then
    say "still-running node-red process(es) - track down what launched them:"
    printf '  %s\n' "$leftover"
    exit 1
fi
say "done - no node-red autostart left."
