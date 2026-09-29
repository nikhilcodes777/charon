# Charon: Mock DroneCAN GPS + ArduPilot SITL

A mock GPS that publishes DroneCAN `uavcan.equipment.gnss.Fix2` (and `Auxiliary`) messages, so a flight controller believes a real DroneCAN GPS (like a Here3) is attached. It is tested against **ArduPilot SITL** running in Docker over a virtual CAN bus (`vcan0`). The long-term goal is to feed it a position from a visual-inertial pipeline (e.g. OpenVINS) on a Jetson Orin talking to a real **PX4** Pixhawk.

```
main.py (mock GPS)  --Fix2/Auxiliary-->  vcan0  <-->  ArduPilot SITL (Docker)  <--TCP 5760-->  QGroundControl
```

## Contents

1. [Prerequisites](#1-prerequisites)
2. [Quick start](#2-quick-start)
3. [Connect QGroundControl](#3-connect-qgroundcontrol-tcp-link)
4. [Just recipes](#4-just-recipes)
5. [Motion modes and options](#5-motion-modes-and-options)
6. [Assumptions](#6-assumptions)
7. [How it works](#7-how-it-works)
8. [Troubleshooting](#8-troubleshooting)
9. [Moving to PX4 and real hardware](#9-moving-to-px4-and-real-hardware)
10. [Known limitations](#10-known-limitations)

---

## 1. Prerequisites

**Host OS: Linux.** `vcan` is a Linux kernel feature. The Docker container shares the host network (`--network host`) so it sees the host's `vcan0`. This will not work on macOS or Windows (including Docker Desktop, whose VM has its own network).

### uv

```bash
curl -LsSf https://astral.sh/uv/install.sh | sh
```

Restart your shell afterwards. uv also downloads the Python 3.12 interpreter it needs on demand.

### just (installed through uv)

```bash
uv tool install rust-just
```

Make sure `~/.local/bin` is on your `PATH` (`uv tool update-shell` does that). Without installing, you can run it as `uvx --from rust-just just <recipe>`.

### Docker

Install Docker Engine for your distro (<https://docs.docker.com/engine/install/>), then allow your user to run it without sudo:

```bash
sudo usermod -aG docker $USER   # log out and back in afterwards
docker info                     # should print server info without errors
```

### Kernel module for vcan

`just setupvcan` runs `sudo modprobe vcan`. On Ubuntu, if the module is missing:

```bash
sudo apt install linux-modules-extra-$(uname -r)
```

### QGroundControl

Install from <https://qgroundcontrol.com>.

---

## 2. Quick start

```bash
just setup        # checks tools, creates vcan0, builds the SITL image (first build is slow and large, ~10+ GB free disk)
just run-docker   # terminal 1: ArduPilot SITL
just run          # terminal 2: mock GPS (static position)
```

Then connect QGroundControl (next section) and wait about 60 seconds. When the EKF has settled you should see, in QGC's messages:

```
GPS 1: detected DroneCAN1-100
EKF3 IMU0 is using GPS
```

and the vehicle should show as **Ready** at the configured home position. Start the SITL terminal first: the EKF sets its origin from the first GPS fix it sees.

Once SITL is up, you can also try `just mode=circle run` for a moving GPS (see the caveats in [section 10](#10-known-limitations)).

---

## 3. Connect QGroundControl (TCP link)

The SITL binary listens on TCP 5760, and QGC does not discover it automatically, so add a comm link once:

1. Open QGC and click the **Q icon** (top left) → **Application Settings**.
2. Choose **Comm Links** → **Add**.
3. Fill in:
   - **Name:** `SITL`
   - **Type:** `TCP`
   - **Server Address:** `127.0.0.1`
   - **TCP Port:** `5760`
4. Click **OK**, select the `SITL` entry in the list, and click **Connect**.

The link is remembered. Next time, select it and click Connect (or tick auto-connect).

---

## 4. Just recipes

| Recipe | What it does |
|---|---|
| `just` | List all recipes |
| `just setup` | `check` + `setupvcan` + `build` |
| `just check` | Verify `uv` and `docker` exist and the Docker daemon is reachable |
| `just setupvcan` | Create and bring up `vcan0` (idempotent; **does not survive a reboot**) |
| `just build` | Build the SITL image `ap-sitl` from `sitl_docker/` |
| `just run-docker` | Run ArduPilot SITL (starts `vcan0` and builds the image if needed) |
| `just run` | Run the mock GPS on `vcan0` |
| `just monitor` | Show raw CAN frames on `vcan0` (uses `candump` inside the image) |
| `just reset` | Delete the Docker volume holding SITL parameters (`eeprom.bin`) and logs |
| `just run-dronecan_gui` | Launch the DroneCAN GUI tool (needs a desktop session) |

Override variables on the command line, before the recipe name:

```bash
just lat=12.97 lon=77.59 alt=900 run-docker    # terminal 1
just lat=12.97 lon=77.59 alt=900 run           # terminal 2, SAME values
just mode=eight run
```

Without just, the equivalents are:

```bash
docker run -it --rm --network host --cap-add NET_ADMIN \
  -e LAT=12.97 -e LON=77.59 -e ALT=900 \
  -v ap-sitl-data:/home/ardupilot/sitl-run ap-sitl

uv run --python 3.12 --with dronecan  main.py --iface vcan0 --lat 12.97 --lon 77.59 --alt 900
```

---

## 5. Motion modes and options

`main.py` options:

| Option | Default | Meaning |
|---|---|---|
| `--iface` | `vcan0` | CAN interface (`vcan0`, `can0`, ...) |
| `--node-id` | `100` | DroneCAN node ID of the mock GPS |
| `--lat`, `--lon` | `23.2886`, `77.2741` | Start position (deg) |
| `--alt` | `50.0` | Start altitude (m, MSL) |
| `--mode` | `static` | Motion pattern (below) |
| `--speed` | `2.0` | Speed in m/s |
| `--radius` | `20.0` | Radius in m (line mode: leg length is 10x this) |
| `--heading` | `0.0` | Heading in degrees, for `line` mode |

Modes:

- **`static`**: fixed position. The most reliable; use this to confirm the setup works.
- **`circle`**: circular path of the given radius at the given speed.
- **`eight`**: figure-eight path.
- **`line`**: ping-pong along a heading.

Position and velocity of the synthetic modes are computed analytically from one trajectory function, so they are consistent with each other. To use your own source later (e.g. OpenVINS), replace the `Trajectory` class: it only has to return north/east/down position and velocity relative to the start point.

---

## 6. Assumptions

These are baked into the code and configuration. If you change one, change its partner.

1. **Home and mock GPS must agree.** Default start is **23.2886, 77.2741, 50 m** (central India). SITL's simulated compass and barometer are placed at the SITL *home* (`--home`), while the EKF places the vehicle where the GPS says. If they differ, you get `PreArm: Check mag field`. The justfile variables `lat`, `lon`, `alt` feed both sides, so use the same values for `run-docker` and `run`.
2. **Home altitude 50 m and heading 0**, unless overridden (`ALT`, `HEADING` env vars in the container).
3. **`SIM_CAN_TYPE1 = 2` (SocketCAN).** SITL defaults to multicast UDP for its simulated CAN bus, which was unreliable on the development machine. The value `2` was set in `sitl_docker/dronecan.parm` and verified working. If a future ArduPilot changes the numbering, check `SIM_CAN_TYPE1` in QGC.
4. **`vcan0` is CAN instance 0.** ArduPilot's SocketCAN transport binds `vcan<instance>`, so instance 0 uses `vcan0`. The name is fixed by ArduPilot.
5. **`vcan0` must exist before SITL starts.** It is bound at startup. It disappears on reboot; `just run-docker` recreates it.
6. **Parameters in `sitl_docker/dronecan.parm`:**
   ```
   SIM_CAN_TYPE1 2       # SocketCAN transport
   CAN_P1_DRIVER 1       # first CAN driver on port 1
   CAN_D1_PROTOCOL 1     # DroneCAN
   GPS1_TYPE 9           # DroneCAN GPS
   SIM_GPS1_ENABLE 0     # disable the built-in simulated GPS
   ```
   These are *defaults* only. Once a parameter is changed in QGC it is stored in `eeprom.bin` (in the `ap-sitl-data` volume) and overrides the file. Use `just reset` to wipe the volume after editing `dronecan.parm` or changing the location.
7. **Mock GPS identity:** DroneCAN node ID 100, 10 Hz `Fix2`, 1 Hz `Auxiliary`, 3D fix, 14 satellites (18 visible), PDOP 1.2, HDOP 0.8, VDOP 1.0, UTC time standard with 18 leap seconds. Position covariance 0.04/0.04/0.16 m², velocity covariance 0.01 (m/s)².
8. **Fix2 latitude/longitude are in 1e-8 degrees** (`latitude_deg_1e8`, `longitude_deg_1e8`). Assigning misspelled fields on a pydronecan message does not raise an error; it silently leaves the real fields at zero (the vehicle then appears at 0,0).
9. **Python 3.12 is used** (`uv run --python 3.12`). Python 3.14's default multiprocessing start method breaks the `mcast` driver unless the script has an `if __name__ == "__main__":` guard, which `main.py` has.
10. **Docker uses `--network host`** and `--cap-add NET_ADMIN`, so the container shares the host's `vcan0` and can create it as a fallback.
11. **SITL is ArduPilot Copter** built from the master branch when the image is built (frame quad/plus). Rebuilding the image later may pull a newer ArduPilot with different parameter names.
12. **The Docker build context is `sitl_docker/` only**, to avoid sending gigabytes of unrelated files to the daemon.

---

## 7. How it works

- `main.py` opens a DroneCAN node on the chosen SocketCAN interface, announces itself (`NodeStatus`, node info), and broadcasts `Fix2` at 10 Hz and `Auxiliary` at 1 Hz.
- The container's `entrypoint.sh` makes sure the CAN interface is up, then starts `arducopter` with `--home LAT,LON,ALT,HEADING` and the default parameters from ArduPilot's `copter.parm` plus `dronecan.parm`.
- ArduPilot attaches to `vcan0`, discovers node 100 and logs `GPS 1: detected DroneCAN1-100`. EKF3 then leaves "waiting for GPS config data" and starts using the GPS.

Repository layout:

```
.
├── justfile
├── main.py                 # mock DroneCAN GPS
├── pyproject.toml
└── sitl_docker/
    ├── Dockerfile          # ArduPilot SITL on Ubuntu 22.04
    ├── dronecan.parm       # default parameters for DroneCAN GPS
    └── entrypoint.sh       # brings up CAN, starts arducopter
```

---

## 8. Troubleshooting

| Symptom | Likely cause and fix |
|---|---|
| `EKF3 waiting for GPS config data` | SITL is not on `vcan0`. Check `SIM_CAN_TYPE1` (SocketCAN), `CAN_P1_DRIVER=1`, `CAN_D1_PROTOCOL=1`, `GPS1_TYPE=9`; make sure `vcan0` existed before SITL started. `just monitor` should show frames from two different sources. |
| `PreArm: AHRS: not using configured AHRS type` | EKF3 hasn't started because there is no GPS yet. Fix the GPS first. |
| `PreArm: Check mag field` | Mock GPS position differs from SITL home. Use identical `lat/lon/alt` for both, then `just reset` and restart SITL. |
| Vehicle shown at 0,0 (ocean) | Wrong Fix2 field names. Use `latitude_deg_1e8` / `longitude_deg_1e8`. |
| Vehicle at the wrong place after changing location | Old origin saved in the volume. Run `just reset`. |
| QGC can't connect | Add the TCP link (section 3). Check that the container is running and `ss -ltn \| grep 5760` shows a listener. |
| `RuntimeError: ... bootstrapping phase` | Code needs `if __name__ == "__main__":` (already in `main.py`). Only relevant to the `mcast:` driver. |
| `mcast:0` shows no traffic | Multicast was unreliable on the dev machine. Use `vcan0` (SocketCAN) instead. |
| Can't load `vcan` | `sudo apt install linux-modules-extra-$(uname -r)`, then `just setupvcan`. |
| Disk full | `docker system df`, then `docker builder prune -a` / `docker image prune -a`. The SITL image is several GB. |

---

## 9. Moving to PX4 and real hardware

**PX4 SITL cannot be used for this.** PX4's DroneCAN (`uavcan`) driver only builds for NuttX (real Pixhawk hardware), so the `run-px4sim` recipe will not exercise the CAN path. Keep testing with ArduPilot SITL, then move to a real PX4 Pixhawk on the bench.

### What stays the same

`main.py` and its DroneCAN messages are standard, so they work unchanged against PX4. `SocketCAN` is the same API for `vcan0` and a real `can0`.

### What must change

**1. Run on the Jetson Orin with a real CAN interface**

```bash
uv run --python 3.12 --with dronecan main.py --iface can0
```

The Orin has built-in CAN controllers (MTTCAN), so the Waveshare SN65HVD230 transceiver board is enough (the original Jetson Nano has no usable CAN controller). Bring the interface up at 1 Mbit, classic CAN:

```bash
sudo modprobe can && sudo modprobe can_raw && sudo modprobe mttcan
sudo ip link set can0 type can bitrate 1000000
sudo ip link set up can0
```

You will need to make this persistent (systemd unit). The header pins may need a pinmux change (`jetson-io.py` on JetPack 6, or a device tree change). **Verify pin numbers against NVIDIA's documentation for your exact module and carrier board**; they differ between AGX Orin and Orin NX/Nano.

**2. Wiring**

- Waveshare board: 3.3 V, GND, TXD to the Orin CAN TX, RXD to the Orin CAN RX (3.3 V logic).
- CANH and CANL to the Pixhawk CAN connector, with ground common.
- Do not connect the Pixhawk's 5 V CAN pin to the Waveshare board.
- 120 Ω termination at both ends of the bus (enable the jumper on the Waveshare board; check whether the Pixhawk end is already terminated).

**3. PX4 parameters** (set in QGC, then reboot the flight controller; verify names in QGC's parameter search for your PX4 version)

```
UAVCAN_ENABLE  = 2        # sensors, automatic config (3 if you also use DroneCAN ESCs)
UAVCAN_SUB_GPS = 1
UAVCAN_BITRATE = 1000000
```

Check with `listener sensor_gps` in the PX4 shell. PX4 evaluates fix type, accuracy and satellite count (`EKF2_GPS_CHECK`, `EKF2_GPS_CTRL`), so keep `pdop`, covariances and `sats_used` realistic.

**4. Drop the SITL-specific pieces**

- No `--home`, `SIM_*` parameters, `dronecan.parm`, or Docker for the real drone. Those exist only for ArduPilot SITL.
- Remove the `follow-sitl` mode from the flight path.
- Replace the `Trajectory` class with your position source (OpenVINS pose converted to lat/lon/alt and NED velocity relative to a chosen origin). Use consistent clock timestamps, and keep latency low and steady.

**5. Bench test order (props off)**

1. `candump can0` on the Orin, power the Pixhawk, confirm you see its traffic.
2. Run `main.py --iface can0`, confirm `listener sensor_gps` shows data on PX4.
3. Only then connect the real position source.

**6. Consider PX4's native external vision**

For a GPS-denied VIO setup, PX4's EKF2 supports external vision natively over MAVLink (`ODOMETRY` / `VISION_POSITION_ESTIMATE`, controlled by `EKF2_EV_CTRL` and related parameters) with no CAN hardware. Check the current PX4 documentation. The fake-GPS route is useful if you specifically need GPS-style inputs or want to exercise the DroneCAN path.

---

## 10. Known limitations

- The synthetic modes (`circle`, `eight`, `line`) move only the GPS. SITL's simulated IMU still believes the vehicle is stationary, so the EKF may report innovation or GPS glitch warnings and QGC's icon may lag or jump. Use slow, gentle paths (e.g. `--speed 1 --radius 30`), or use `follow-sitl`.
- `vcan0` does not persist across reboots (recipes recreate it).
- `just run-px4sim` cannot test DroneCAN.
- The Jetson/PX4 section describes the expected setup and has not been verified on hardware.
