
set shell := ["bash", "-euo", "pipefail", "-c"]

image  := "ap-sitl"
volume := "ap-sitl-data"
iface  := "vcan0"

# Start location: used by BOTH the SITL home and the mock GPS, so they always match.
lat := "23.2886"
lon := "77.2741"
alt := "50"
mode := "static"

default:
    @just --list

# One-time setup: check tools, create vcan0, build the SITL image
setup: check setupvcan build

# Verify the required tools are installed and usable
check:
    #!/usr/bin/env bash
    set -euo pipefail
    command -v uv >/dev/null     || { echo "uv is not installed"; exit 1; }
    command -v docker >/dev/null || { echo "docker is not installed"; exit 1; }
    docker info >/dev/null 2>&1  || { echo "Cannot talk to the Docker daemon (is it running? are you in the 'docker' group?)"; exit 1; }
    echo "uv and docker OK"

# Create and bring up vcan0 (safe to run repeatedly; does not survive reboot)
setupvcan:
    #!/usr/bin/env bash
    set -euo pipefail
    if ! ip link show {{iface}} >/dev/null 2>&1; then
        echo "Creating {{iface}}"
        if ! sudo modprobe vcan; then
            echo "Could not load the 'vcan' kernel module."
            echo "On Ubuntu try: sudo apt install linux-modules-extra-$(uname -r)"
            exit 1
        fi
        sudo ip link add dev {{iface}} type vcan
    fi
    sudo ip link set up {{iface}}
    echo "{{iface}} is up"

# Build the SITL image (uses the Docker cache, so repeat builds are fast)
build:
    docker build -t {{image}} sitl_docker

# Build only if the image doesn't exist yet
[private]
ensure-image:
    @docker image inspect {{image}} >/dev/null 2>&1 || just build

# Run ArduPilot SITL (connect QGC over TCP 127.0.0.1:5760)
run-docker: setupvcan ensure-image
    docker run -it --rm --network host --cap-add NET_ADMIN \
      -e HOME_LOC={{lat}},{{lon}},{{alt}},0 \
      -v {{volume}}:/home/ardupilot/sitl-run {{image}}

# Run the Waveshare USB-CAN-A bridge to vcan0
bridge port="/dev/ttyUSB0": setupvcan
    uv run --with pyserial python3 waveshare_bridge.py --serial-port {{port}} --can-iface {{iface}}

# Run the mock DroneCAN GPS
run: setupvcan
    uv run --python 3.12 --with dronecan main.py --iface {{iface}} --lat {{lat}} --lon {{lon}} --alt {{alt}} --mode {{mode}}

# Show CAN traffic on vcan0 (uses the container's candump, so the host needs no can-utils)
monitor: setupvcan ensure-image
    docker run --rm -it --network host --entrypoint candump {{image}} {{iface}}

# Wipe saved SITL parameters and logs (the volume)
reset:
    -docker volume rm {{volume}}

# DroneCAN GUI tool (needs a desktop session)
run-dronecan_gui:
    uvx --python 3.11 --with "setuptools<70" --with "qtawesome<1.3.0" dronecan_gui_tool

