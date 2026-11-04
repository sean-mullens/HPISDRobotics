#!/usr/bin/env bash
# Copy Pi-side changes, refresh the services and restart them. Run from the laptop.
# Same as setup.sh minus the stock-bringup patch (that one needs a drone power cycle).
exec "$(dirname "$0")/setup.sh" --update
