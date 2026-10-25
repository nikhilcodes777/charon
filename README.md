# Charon - DroneCAN Pseudo-GPS Simulator & Hardware Bridge

Charon generates simulated GPS trajectories (static, circle, figure-eight, line) and broadcasts them as DroneCAN (UAVCAN v0) navigation messages to a Pixhawk autopilot (PX4 or ArduPilot) over physical CAN using a Waveshare USB-CAN-A adapter or in software simulation (SITL).

For an exhaustive, byte-level technical explanation of the entire communication chain, see [COMMUNICATION_ARCHITECTURE.md](COMMUNICATION_ARCHITECTURE.md).

---

## Hardware Setup (Waveshare USB-CAN-A to Pixhawk)

### 1. Pinout Wiring
Connect the Waveshare USB-CAN-A adapter to the Pixhawk's **`CAN 1`** port (standard 4-pin JST-GH connector):

| Pixhawk CAN 1 Port | Pin Description | Waveshare USB-CAN-A Terminal |
| :--- | :--- | :--- |
| **Pin 1** | 5V VCC | *(Unconnected / optional)* |
| **Pin 2** | **CAN_H** | **CAN_H** |
| **Pin 3** | **CAN_L** | **CAN_L** |
| **Pin 4** | **GND** | **GND** (Ground reference) |

> ⚠️ **Important:** Ensure the **120Ω termination jumper** is bridged on the Waveshare board. CAN bus will not operate at 1 Mbps without termination.

---

## Quick Start

### 1. Start the Bridge (Terminal 1)
Brings up `vcan0`, configures the Waveshare adapter at 2M baud serial / 1 Mbps CAN, and bridges traffic:
```bash
just bridge
```
*(If the adapter enumerates as `/dev/ttyUSB1`, specify: `just bridge port=/dev/ttyUSB1`)*

### 2. Start the Mock GPS Publisher (Terminal 2)
Broadcasts 10 Hz 3D GPS fixes to `vcan0`:
```bash
just run
```
Options:
* Change trajectory mode: `just mode=circle run` or `just mode=eight run`
* Change coordinate origin: `just lat=23.2886 lon=77.2741 alt=50 run`

### 3. Verify in QGroundControl (QGC)
* **Top Toolbar**: Satellite icon turns green with **14 Satellites** and **3D Lock**.
* **MAVLink Inspector**: `GPS_RAW_INT` shows coordinates and altitude.
* **MAVLink Console**:
  * Run `uavcan status` to verify `Node 100 OK OPERAT` is online.
  * Run `listener sensor_gps` to view live uORB data.

---

## Pixhawk Configuration Parameters (PX4)

Set the following parameters in QGroundControl (**Vehicle Setup -> Parameters**) and reboot:

| Parameter | Value | Purpose |
| :--- | :--- | :--- |
| **`UAVCAN_ENABLE`** | `3` (*Sensors Automatic Config*) | Enables the PX4 DroneCAN driver and automatically registers CAN GNSS sensors. |
| **`UAVCAN_BITRATE`**| `1000000` | Sets CAN 1 bitrate to 1 Mbps (matches the adapter and script). |
| **`GPS_1_CONFIG`**  | `0` (*Disabled*) | Disables the UART serial GPS driver (`/dev/ttyS0`) so PX4 does not look for a serial GPS. |
| **`SYS_HAS_MAG`**   | `0` (*Disabled*) | Resolves the *"Required 1 compass, found 0"* preflight failure when testing without a physical magnetometer. |
| **`COM_ARM_MAG_ANG`**| `-1` | Disables magnetic heading consistency check. |
| **`EKF2_MAG_TYPE`** | `5` (*None*) | Disables magnetometer fusion in EKF2 so EKF2 does not block GPS position fusion waiting for magnetic yaw alignment. |
| **`EKF2_GPS_CHECK`**| `0` | Disables strict GPS pre-arm quality/satellite checks during bench testing. |

*(Note: For ArduPilot, the equivalent parameters are: `CAN_P1_DRIVER=1`, `CAN_D1_PROTOCOL=1`, `CAN_D1_BITRATE=1000000`, `GPS_TYPE=9` / `GPS1_TYPE=9`, and `COMPASS_ENABLE=0`).*

---

## Hardware Self-Test Utility (`probe_adapter.py`)

Waveshare's official documentation states that two USB-CAN adapters are needed to test communication. To overcome this limitation, [probe_adapter.py](probe_adapter.py) tests a **single adapter in isolation** using the STM32's internal CAN loopback engine:

* **What it does:**
  1. Opens `/dev/ttyUSB0` at 2,000,000 baud with proper `8N1` termios flags and DTR/RTS asserted.
  2. Sends the 20-byte configuration command putting the onboard STM32 CAN controller into **Hardware Loopback Mode** (`0x01`).
  3. Injects a test CAN frame (`ID: 0x123`, `Data: DEADBEEF`).
  4. Listens for the adapter to route the frame internally and echo it back over serial.
* **How to run:**
  ```bash
  uv run --with pyserial python3 probe_adapter.py
  ```
* **Success output:** Confirms the USB-to-UART bridge (CH340), serial baud rate, STM32 firmware, and CAN core are 100% operational without needing any external wires or a second adapter.

---

## Protocol References & Official Documentation

For future reference and reverse-engineering, the proprietary Waveshare USB-CAN-A protocol documentation was sourced from:
1. **Waveshare Official Product Wiki:**  
   [https://www.waveshare.com/wiki/USB-CAN-A](https://www.waveshare.com/wiki/USB-CAN-A)
2. **Waveshare Linux Source Package (`USB-CAN-A.zip`):**  
   [https://files.waveshare.com/upload/7/72/USB-CAN-A.zip](https://files.waveshare.com/upload/7/72/USB-CAN-A.zip)  
   *(Contains the reference C driver `canusb.c` and protocol layout).*
3. **Seeed Studio / USB-CAN Analyzer Reference Repository:**  
   [https://github.com/SeeedDocument/USB-CAN_Analyzer](https://github.com/SeeedDocument/USB-CAN_Analyzer)
4. **DroneCAN (UAVCAN v0) Specification:**  
   [https://dronecan.github.io/Specification/](https://dronecan.github.io/Specification/)  
   *(Definitions for `uavcan.equipment.gnss.Fix` [ID 1060], `Auxiliary` [ID 1061], and `NodeStatus` [ID 341]).*

---

## Summary of Recent Changes & Fixes

1. **Standardized on `uavcan.equipment.gnss.Fix` (Message ID 1060)**
   * Replaced the bloated `Fix2` message with standard `Fix`.
   * Corrected covariance field mappings (`position_covariance` and `velocity_covariance`).
   * Reduced packet payload from 122 bytes (18 frames) to 78 bytes (11 frames) per update, eliminating CRC failures.

2. **Created `waveshare_bridge.py`**
   * Translates between Linux SocketCAN (`vcan0`) and Waveshare's proprietary binary protocol (`0xAA ... 0x55`) over USB-serial at 2,000,000 baud.
   * Sends the 20-byte initialization command to set 1 Mbps CAN, Extended Frame mode, and Normal operation.

3. **Anti-Feedback Echo Suppression**
   * Implemented a thread-safe ring buffer (`recently_injected`) to prevent SocketCAN from looping back frames received from physical CAN back out to the serial port.
   * Fixed a 300+ frame/second infinite feedback storm.

4. **Microsecond CAN Frame Pacing**
   * Added a `250µs` inter-frame delay in the bridge transmitter.
   * Prevents overflowing the STM32's 3 hardware CAN transmit mailboxes during multi-frame DroneCAN transfers.

5. **Fault-Tolerant DroneCAN Spin Loop**
   * Wrapped `node.spin()` in `main.py` with `try...except TransferError` to prevent transient CAN framing errors from crashing the publisher.
   * Added 1 Hz live console status logging.

6. **Self-Test Utility (`probe_adapter.py`)**
   * Added a loopback self-test script that verifies adapter communication using only a single adapter.
