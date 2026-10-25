# DroneCAN & Waveshare USB-CAN Communication Architecture

This document provides a comprehensive technical breakdown of how simulated GPS navigation data flows from a Python script on Linux to an Auterion/PX4 Pixhawk flight controller via a Waveshare USB-CAN-A adapter.

---

## 1. System Overview & End-to-End Topology

```
+-----------------------------------------------------------------------------------+
| Linux Host PC                                                                     |
|                                                                                   |
|  +--------------------+         SocketCAN          +----------------------------+ |
|  |     main.py        | <------------------------> |    waveshare_bridge.py     | |
|  |  (DroneCAN Node)   |          (vcan0)           |  (Protocol Bridge Daemon)  | |
|  +--------------------+                            +----------------------------+ |
|                                                                  ^                |
|                                                     Serial / USB | 2,000,000 baud |
|                                                    (/dev/ttyUSB0)| 8N1            |
|                                                                  v                |
+------------------------------------------------------------------|----------------+
                                                                   | USB Cable
                                                                   v
+-----------------------------------------------------------------------------------+
| Waveshare USB-CAN-A Hardware                                                      |
|                                                                                   |
|   +-----------------------+      UART (2M baud)     +---------------------------+ |
|   |  WCH CH340 USB-Serial | <---------------------> |  STM32F0 / STM32F103 MCU  | |
|   +-----------------------+                         | (Translates Serial <-> CAN| |
|                                                     +---------------------------+ |
|                                                                  ^                |
|                                                                  | CAN Controller |
|                                                                  v                |
|                                                     +---------------------------+ |
|                                                     |   CAN Transceiver (VP230) | |
|                                                     |   120 Ohm Termination     | |
|                                                     +---------------------------+ |
+------------------------------------------------------------------|----------------+
                                                                   | Differential Pair
                                                    CAN_H / CAN_L  | (1,000,000 bps)
                                                    & Ground       |
                                                                   v
+-----------------------------------------------------------------------------------+
| Pixhawk Flight Controller (Pixhawk 6C / PX4 v1.14+)                               |
|                                                                                   |
|   +------------------------------------+                                          |
|   | Physical CAN 1 Port (JST-GH 4-pin) |                                          |
|   +------------------------------------+                                          |
|                    |                                                              |
|                    v                                                              |
|   +------------------------------------+                                          |
|   | STM32 Onboard CAN Controller (bxCAN|                                          |
|   +------------------------------------+                                          |
|                    |                                                              |
|                    v                                                              |
|   +------------------------------------+                                          |
|   | PX4 UAVCAN Driver (`uavcan`)       | -> Node 1 (Broadcasts NodeStatus @ 1 Hz) |
|   +------------------------------------+                                          |
|                    | Decodes `uavcan.equipment.gnss.Fix` (ID 1060)                |
|                    v                                                              |
|   +------------------------------------+                                          |
|   | uORB Topic: `sensor_gps`           |                                          |
|   +------------------------------------+                                          |
|                    |                                                              |
|                    v                                                              |
|   +------------------------------------+                                          |
|   | PX4 EKF2 Estimator                 | -> Fuses Position, Velocity & Covariance |
|   +------------------------------------+                                          |
|                    |                                                              |
|                    v                                                              |
|   +------------------------------------+                                          |
|   | MAVLink Stream: `GPS_RAW_INT`      | -> Sent via USB/Telemetry to QGC Map     |
|   +------------------------------------+                                          |
+-----------------------------------------------------------------------------------+
```

---

## 2. Why `vcan0` (Virtual SocketCAN) is Used

Linux provides a native networking layer for CAN known as **SocketCAN**. SocketCAN treats CAN interfaces like network adapters (`eth0`, `wlan0`), allowing:
1. **Multi-Process Access**: Multiple programs (`main.py`, `candump`, Docker SITL containers, QGroundControl tools) can read and write to the same CAN bus simultaneously without locking a serial port.
2. **Standard API**: Applications use standard Berkeley socket APIs (`AF_CAN`, `SOCK_RAW`) instead of vendor-specific serial SDKs.
3. **Isolation**: When testing in simulation (Docker SITL), `vcan0` acts as a local simulated bus.

`justfile` brings up `vcan0` using the Linux `vcan` kernel module:
```bash
sudo modprobe vcan
sudo ip link add dev vcan0 type vcan
sudo ip link set up vcan0
```

---

## 3. Why the Bridge (`waveshare_bridge.py`) is Necessary

### The Problem
* Native Linux SocketCAN requires an adapter running either **gs_usb** firmware (like CANable / candleLight) or standard **SLCAN** ASCII firmware.
* The **Waveshare USB-CAN-A** is **not** a native SocketCAN device. Internally, it consists of a **WCH CH340 USB-to-UART converter** wired to an **STM32 microcontroller**.
* The STM32 speaks a **proprietary 15-byte / 20-byte binary packet protocol** over serial at **2,000,000 baud**.
* If you run Python's `dronecan` on `vcan0`, packets stay entirely in host RAM and never reach the serial device `/dev/ttyUSB0`.

### The Bridge Solution
`waveshare_bridge.py` acts as a bi-directional translation daemon:
1. It listens on `vcan0` using raw Linux CAN sockets.
2. When `main.py` broadcasts a CAN frame to `vcan0`, the bridge encodes it into Waveshare's binary protocol and writes it to `/dev/ttyUSB0`.
3. When the Pixhawk sends frames out of its CAN port, the STM32 sends them over USB serial. The bridge parses the bytes and injects standard `struct can_frame` packets into `vcan0`.

---

## 4. Deep Dive: `waveshare_bridge.py` Protocol & Mechanics

### A. Adapter Initialization (20-Byte Command Frame)
Before transmitting or receiving, the adapter must be configured into **Normal Mode** at **1,000,000 bps CAN speed** with **Extended Frame support**.

The bridge sends a fixed 20-byte configuration packet:

| Byte Index | Field Name | Hex Value | Decimal | Description |
| :--- | :--- | :--- | :--- | :--- |
| `0` | Header 1 | `0xAA` | 170 | Mandatory frame start byte 1 |
| `1` | Header 2 | `0x55` | 85 | Mandatory frame start byte 2 |
| `2` | Command ID | `0x12` | 18 | `0x12` = Adapter Initialization Command |
| `3` | CAN Baud Rate | `0x01` | 1 | `0x01` = 1,000,000 bps (1 Mbps). (`0x02`=800k, `0x03`=500k, `0x05`=250k) |
| `4` | Frame Format | `0x02` | 2 | `0x01` = Standard (11-bit ID), `0x02` = Extended (29-bit ID). **DroneCAN requires Extended.** |
| `5 - 8` | Filter ID | `0x00 0x00 0x00 0x00` | 0 | Acceptance filter ID (4 bytes, little-endian, unused) |
| `9 - 12`| Mask ID | `0x00 0x00 0x00 0x00` | 0 | Acceptance filter mask (0 = accept all CAN IDs) |
| `13` | Mode | `0x00` | 0 | `0x00` = Normal Mode, `0x01` = Loopback Mode, `0x02` = Silent Mode |
| `14` | Auto Retransmit| `0x01` | 1 | `0x01` = Enable automatic hardware retransmission on CAN collision |
| `15 - 18`| Reserved | `0x00 0x00 0x00 0x00` | 0 | Unused padding |
| `19` | Checksum | `0x17` | 23 | Sum of bytes `2` through `18` masked to 8 bits: `sum(cfg[2:19]) & 0xFF` |

> **Critical Implementation Note:** If the checksum in Byte 19 does not exactly match the sum of bytes 2..18, the STM32 firmware silently drops the configuration packet and remains in an uninitialized state.

---

### B. CAN Data Frame Translation (Variable-Length Protocol)
Standard CAN frames (`struct can_frame`) are translated to and from the Waveshare serial format:

```
+------------+-------------+----------------------+--------------------+------------+
| Header     | Type Byte   | CAN ID (4 Bytes)     | Payload (DLC B)    | End Code   |
| 0xAA (1 B) | Bitmask(1 B)| Little-Endian (LE)   | 0 to 8 Bytes       | 0x55 (1 B) |
+------------+-------------+----------------------+--------------------+------------+
```

#### Detailed Breakdown of Type Byte (Byte 1):
* **Bits 7..6**: Always `1 1` (`0xC0` base mask).
* **Bit 5 (Frame Type)**: `1` for Extended Frame (29-bit), `0` for Standard Frame (11-bit). (Set to `1` for DroneCAN).
* **Bit 4 (Frame Format)**: `0` for Data Frame, `1` for Remote Transmission Request (RTR).
* **Bits 3..0 (DLC)**: Data Length Code, representing the number of payload bytes (`0` to `8`).

**Formula in Bridge:**
$$\text{Type Byte} = \text{0xC0} \mid (\text{0x20 if Extended else 0}) \mid (\text{0x10 if RTR else 0}) \mid (\text{DLC} \ \& \ \text{0x0F})$$

For an 8-byte DroneCAN extended data frame, $\text{Type Byte} = \text{0xC0} \mid \text{0x20} \mid \text{0x08} = \mathbf{\text{0xE8}}$.

#### CAN Identifier Field (Bytes 2 to 5):
In SocketCAN, a 29-bit extended ID is stored as an integer with bit 31 set (`CAN_EFF_FLAG = 0x80000000`).
* The bridge strips the flag: $\text{clean\_id} = \text{can\_id} \ \& \ \text{0x1FFFFFFF}$.
* It encodes $\text{clean\_id}$ as **4 bytes in Little-Endian** order.

---

### C. The Anti-Feedback Echo Suppressor (Breaking the Infinite Loop)
In Linux SocketCAN, when a process writes a frame to `vcan0` via `can_sock.send()`, the kernel by default **loops that frame back** to all local listeners on `vcan0`.

**The Bug Without Suppression:**
1. Pixhawk sends a frame over physical CAN.
2. Bridge receives it on serial and calls `can_sock.send(frame)` to notify `main.py`.
3. The bridge's *own* listener thread (`can_sock.recv()`) hears the frame it just injected!
4. The bridge erroneously treats this as a frame from `main.py` and transmits it *back out to the Pixhawk* over serial!
5. This generated a feedback loop flooding the bus at **over 300 frames/sec (60,000+ frames)**, crashing Pixhawk's CAN RX buffer.

**The Solution in `waveshare_bridge.py`:**
* A thread-safe queue `recently_injected = collections.deque(maxlen=500)` stores `(can_id, data)` pairs that arrived from serial.
* When the SocketCAN listener thread reads a frame from `vcan0`, it checks `recently_injected`. If found, it drops the frame locally and does not re-transmit it to serial.

---

### D. Microsecond Frame Pacing (`time.sleep(0.00025)`)
* The STM32 microcontroller on the Waveshare board has only **3 hardware CAN transmit mailboxes**.
* When DroneCAN publishes a GPS fix, it serializes into **12 CAN frames** in rapid succession.
* At 1 Mbps CAN bus speed, transmitting one 128-bit CAN frame on the physical wire takes:
  $$t_{\text{frame}} \approx \frac{128 \text{ bits}}{1,000,000 \text{ bps}} = 128 \ \mu\text{s}$$
* If Python writes 12 frames to the USB serial port in under 200 microseconds, the STM32's internal mailboxes immediately overflow and drop frames 4 through 12.
* When Pixhawk receives an incomplete multi-frame transfer, the CRC check fails and PX4 increments `Transfer errors`.
* **Fix:** Adding `time.sleep(0.00025)` (250 µs) between frames allows each frame to clear the STM32 hardware mailbox before the next frame is queued.

---

## 5. Deep Dive: `main.py` GPS Simulation

### A. Why `uavcan.equipment.gnss.Fix` (1060) is Used Instead of `Fix2` (1063)
* `Fix2` was an experimental revision that added a 36-element covariance matrix ($6 \times 6$ for position + velocity).
* In DroneCAN, 36 `float16` values require 72 additional payload bytes, blowing up the packet size to 122 bytes (**18 separate CAN frames** per update).
* Blasting 18 CAN frames at 10 Hz drastically increased the likelihood of dropped frames and CRC errors on physical adapters.
* Standard `uavcan.equipment.gnss.Fix` (Message ID `1060`) provides position, altitude, NED velocity, and standard $3 \times 3$ covariance matrices (78 bytes = 11 CAN frames), and is universally supported by all PX4 and ArduPilot releases.

### B. Message Fields Explained (No Magic Numbers)

#### 1. `uavcan.equipment.gnss.Fix` (10 Hz)
* `timestamp.usec` / `gnss_timestamp.usec`: Microsecond epoch timestamp from system clock (`int(time.time() * 1e6)`).
* `gnss_time_standard`: Set to `GNSS_TIME_STANDARD_UTC` (1).
* `num_leap_seconds`: Set to `18` (current GPS-UTC leap second offset).
* `latitude_deg_1e8` / `longitude_deg_1e8`: Latitude and longitude scaled by $10^8$ (e.g. $23.2886 \times 10^8 = 2328860000$). Provides $\approx 1.1\text{ mm}$ spatial resolution.
* `height_msl_mm`: Height above Mean Sea Level in millimeters ($50.0\text{ m} \times 1000 = 50000$).
* `height_ellipsoid_mm`: Height above WGS84 ellipsoid in millimeters.
* `ned_velocity`: $[V_{\text{north}}, V_{\text{east}}, V_{\text{down}}]$ in meters/second computed from trajectory derivatives.
* `sats_used`: `14` satellites used in navigation solution.
* `status`: `STATUS_3D_FIX` (`3`). Tells PX4 estimator that a full 3D position lock is available.
* `pdop`: Position Dilution of Precision set to `1.2` (excellent geometry).
* `position_covariance`: 9-element upper-triangular / diagonal array:
  `[0.04, 0, 0, 0, 0.04, 0, 0, 0, 0.16]`
  * Horizontal variance = $0.04 \ \text{m}^2 \implies \sigma_h = 0.20 \ \text{m}$.
  * Vertical variance = $0.16 \ \text{m}^2 \implies \sigma_v = 0.40 \ \text{m}$.
* `velocity_covariance`: 9-element array:
  `[0.01, 0, 0, 0, 0.01, 0, 0, 0, 0.01]`
  * Velocity variance = $0.01 \ (\text{m/s})^2 \implies \sigma_{\text{vel}} = 0.10 \ \text{m/s}$.

#### 2. `uavcan.equipment.gnss.Auxiliary` (1 Hz)
* `hdop`: Horizontal Dilution of Precision (`0.8`).
* `vdop`: Vertical Dilution of Precision (`1.0`).
* `sats_visible`: Total satellites in view (`18`).
* `sats_used`: Satellites tracked and used (`14`).

#### 3. `uavcan.protocol.NodeStatus` (1 Hz)
* Managed automatically by `dronecan.make_node(..., node_id=100)`.
* `health`: `HEALTH_OK` (`0`).
* `mode`: `MODE_OPERATIONAL` (`0`).
* Tells the Pixhawk that Node 100 is healthy and online.

---

## 6. Pixhawk Configuration Parameters

In QGroundControl (**Vehicle Setup -> Parameters**), the following parameters configure PX4 to accept this setup:

| Parameter | Recommended Value | Reason |
| :--- | :--- | :--- |
| **`UAVCAN_ENABLE`** | `3` (*Sensors Automatic Config*) | Starts PX4's internal UAVCAN driver and registers CAN GNSS sensors. |
| **`UAVCAN_BITRATE`**| `1000000` | Sets physical CAN 1 bitrate to 1 Mbps (matches adapter and script). |
| **`GPS_1_CONFIG`**  | `0` (*Disabled*) | Disables UART serial GPS listener so PX4 does not look for `/dev/ttyS0`. |
| **`SYS_HAS_MAG`**   | `0` (*Disabled*) | Disables magnetometer requirement when bench testing without a compass (fixes *"Required 1 compass, found 0"*). |
| **`COM_ARM_MAG_ANG`**| `-1` | Disables magnetic heading consistency check. |
| **`EKF2_MAG_TYPE`** | `5` (*None*) | Prevents EKF2 from waiting for magnetic heading before fusing GPS. |
| **`EKF2_GPS_CHECK`**| `0` | Disables strict GPS pre-arm quality/satellite checks during bench testing. |

---

## 7. Protocol References & Documentation Sources

For future development or reverse-engineering, the protocol specifications and references used in this project are:
1. **Waveshare USB-CAN-A Official Wiki:**  
   [https://www.waveshare.com/wiki/USB-CAN-A](https://www.waveshare.com/wiki/USB-CAN-A)
2. **Waveshare Official Linux Package (`USB-CAN-A.zip`):**  
   [https://files.waveshare.com/upload/7/72/USB-CAN-A.zip](https://files.waveshare.com/upload/7/72/USB-CAN-A.zip)  
   *(Source of `canusb.c` reference implementation).*
3. **Seeed Studio USB-CAN Analyzer Repository:**  
   [https://github.com/SeeedDocument/USB-CAN_Analyzer](https://github.com/SeeedDocument/USB-CAN_Analyzer)
4. **DroneCAN (UAVCAN v0) Specification:**  
   [https://dronecan.github.io/Specification/](https://dronecan.github.io/Specification/)  
   *(Type signatures and definitions for `uavcan.equipment.gnss.Fix` [ID 1060], `Auxiliary` [ID 1061], and `NodeStatus` [ID 341]).*

---

## 8. Diagnostic Verification Reference

### On Linux:
* Check traffic between bridge and `main.py`:
  ```bash
  candump vcan0
  ```
* Check adapter device and kernel driver:
  ```bash
  readlink -f /sys/class/tty/ttyUSB0/device/driver
  # Must report: .../drivers/ch341-uart
  ```

### In PX4 MAVLink Console (QGC Analyze Tools):
* Check DroneCAN bus and node status:
  ```bash
  uavcan status
  ```
  * Verify `CAN1 status -> RX frames` is incrementing.
  * Verify `Online nodes:` lists `100 OK OPERAT`.
  * Verify `Sensor 'gnss'` is active.
* Inspect live uORB GPS data parsed from DroneCAN:
  ```bash
  listener sensor_gps
  ```
  * Prints live `lat`, `lon`, `alt`, and `fix_type = 3`.
