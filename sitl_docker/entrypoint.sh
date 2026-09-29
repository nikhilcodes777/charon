#!/usr/bin/env bash
set -e

# vcan0 must exist before arducopter starts (it binds at startup).
if ! ip link show vcan0 >/dev/null 2>&1; then
    echo "vcan0 not found, trying to create it (needs NET_ADMIN and vcan loaded on the host)"
    sudo ip link add dev vcan0 type vcan
fi
sudo ip link set up vcan0

HOME_LOC="${HOME_LOC:-23.2886,77.2741,50,0}"   # lat,lon,alt_m,heading_deg
AP=/home/ardupilot/ardupilot

cd /home/ardupilot/sitl-run
exec "$AP/build/sitl/bin/arducopter" \
    --model + --speedup 1 --slave 0 --sim-address=127.0.0.1 -I0 \
    --home "$HOME_LOC" \
    --defaults "$AP/Tools/autotest/default_params/copter.parm,/home/ardupilot/dronecan.parm"
