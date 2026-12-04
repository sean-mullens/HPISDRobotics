#!/usr/bin/env bash
# Runs once at boot via systemd.run= in cmdline.txt (same trick as Raspberry Pi Imager's firstrun).
# First thing: take itself out of cmdline.txt, so a failure here costs one reboot, never a stuck drone.
# Copies /boot/firmware/avr into ~dexi/AVR (pi/ isn't on the card, so the Pi's servo edits stay) and runs onpi.sh.
B=/boot/firmware
sed -i 's| systemd.run.*||' $B/cmdline.txt
exec >>$B/avr-firstboot.log 2>&1
echo "$(date) [firstboot] start"
SRC=$B/avr; DST=/home/dexi/AVR
mkdir -p "$DST" && cp -r "$SRC"/. "$DST"/ && chown -R dexi:dexi "$DST" || exit 1
sudo -u dexi bash "$DST/onpi.sh" || exit 1
rm -rf "$SRC"
echo "$(date) [firstboot] done"
