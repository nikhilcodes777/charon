#!/usr/bin/env python3
"""
Waveshare USB-CAN-A to Linux SocketCAN (vcan0) Bridge
Bridges standard SocketCAN applications (like DroneCAN / main.py)
to the physical CAN bus via the Waveshare USB-CAN-A serial adapter.
"""

import argparse
import collections
import os
import select
import serial
import socket
import struct
import sys
import threading
import time

# SocketCAN constants
CAN_RAW = 1
CAN_EFF_FLAG = 0x80000000  # Extended frame flag
CAN_RTR_FLAG = 0x40000000  # Remote transmission request flag
CAN_ERR_FLAG = 0x20000000  # Error frame flag
CAN_EFF_MASK = 0x1FFFFFFF  # Extended frame mask (29 bits)
CAN_SFF_MASK = 0x000007FF  # Standard frame mask (11 bits)

# struct can_frame format: <can_id (4B), can_dlc (1B), pad (3B), data (8B)>
CAN_FRAME_FMT = "=IB3x8s"
CAN_FRAME_SIZE = struct.calcsize(CAN_FRAME_FMT)


def init_adapter(ser: serial.Serial, bitrate: int = 1000000) -> None:
    """Configures Waveshare USB-CAN-A in Normal mode with given bitrate."""
    speed_map = {
        1000000: 0x01,
        800000:  0x02,
        500000:  0x03,
        400000:  0x04,
        250000:  0x05,
        200000:  0x06,
        125000:  0x07,
        100000:  0x08,
        50000:   0x09,
        20000:   0x0A,
        10000:   0x0B,
        5000:    0x0C,
    }
    speed_code = speed_map.get(bitrate, 0x01)

    cfg = bytearray([
        0xAA, 0x55, 0x12,
        speed_code,   # [3]  CAN Baud Rate
        0x02,         # [4]  Extended Frame Mode (DroneCAN uses 29-bit IDs)
        0, 0, 0, 0,   # [5-8] Filter ID
        0, 0, 0, 0,   # [9-12] Mask ID (0 = accept all)
        0x00,         # [13] Mode: 0x00 = Normal mode
        0x01,         # [14] Auto-retransmit: ON
        0, 0, 0, 0,   # [15-18] Reserved
        0x00          # [19] Checksum placeholder
    ])
    cfg[19] = sum(cfg[2:19]) & 0xFF

    ser.dtr = True
    ser.rts = True
    ser.reset_input_buffer()
    ser.reset_output_buffer()

    ser.write(cfg)
    time.sleep(0.1)
    # Drain any startup junk
    ser.read(ser.in_waiting or 1)


def can_frame_to_waveshare(can_id: int, data: bytes) -> bytes:
    """Encodes a SocketCAN frame into a Waveshare variable-length packet."""
    is_ext = bool(can_id & CAN_EFF_FLAG)
    is_rtr = bool(can_id & CAN_RTR_FLAG)
    clean_id = (can_id & CAN_EFF_MASK) if is_ext else (can_id & CAN_SFF_MASK)
    dlc = min(len(data), 8)

    # Type byte: Bit 7..6 = 11 (0xC0), Bit 5 = Extended, Bit 4 = RTR, Bits 3..0 = DLC
    type_byte = 0xC0
    if is_ext:
        type_byte |= 0x20
    if is_rtr:
        type_byte |= 0x10
    type_byte |= (dlc & 0x0F)

    id_bytes = clean_id.to_bytes(4 if is_ext else 2, byteorder='little')
    payload = data[:dlc]

    return bytes([0xAA, type_byte]) + id_bytes + payload + bytes([0x55])


def waveshare_to_can_frame(packet: bytes):
    """Decodes a Waveshare variable-length packet into (can_id, data)."""
    if len(packet) < 5 or packet[0] != 0xAA or packet[-1] != 0x55:
        return None

    type_byte = packet[1]
    is_ext = bool(type_byte & 0x20)
    is_rtr = bool(type_byte & 0x10)
    dlc = type_byte & 0x0F
    id_len = 4 if is_ext else 2

    if len(packet) != 2 + id_len + dlc + 1:
        return None

    raw_id = packet[2:2 + id_len]
    clean_id = int.from_bytes(raw_id, byteorder='little')

    can_id = clean_id
    if is_ext:
        can_id |= CAN_EFF_FLAG
    if is_rtr:
        can_id |= CAN_RTR_FLAG

    data = packet[2 + id_len:-1]
    return can_id, data


stats = {"tx": 0, "rx": 0}
recently_injected = collections.deque(maxlen=500)
recent_lock = threading.Lock()


def socketcan_to_serial_loop(can_sock, ser: serial.Serial, stop_event: threading.Event):
    """Forwards CAN frames from SocketCAN interface -> Waveshare adapter."""
    can_sock.settimeout(0.2)
    while not stop_event.is_set():
        try:
            frame = can_sock.recv(CAN_FRAME_SIZE)
            if len(frame) < CAN_FRAME_SIZE:
                continue
            can_id, dlc, raw_data = struct.unpack(CAN_FRAME_FMT, frame)
            data = raw_data[:dlc]

            # Prevent feedback loop: If this frame came from the serial adapter, DO NOT echo it back!
            with recent_lock:
                try:
                    recently_injected.remove((can_id, data))
                    continue
                except ValueError:
                    pass

            ws_packet = can_frame_to_waveshare(can_id, data)
            ser.write(ws_packet)
            stats["tx"] += 1
            # Pace outgoing frames: at 1 Mbps CAN, 1 frame takes ~130us on the wire.
            # Adding a 250us delay prevents overflowing the STM32 adapter's CAN TX mailboxes
            # during multi-frame DroneCAN transfers.
            time.sleep(0.00025)
        except (socket.timeout, BlockingIOError):
            continue
        except Exception as e:
            if not stop_event.is_set():
                print(f"[SocketCAN -> Serial] Error: {e}", file=sys.stderr)
            break


def serial_to_socketcan_loop(ser: serial.Serial, can_sock, stop_event: threading.Event):
    """Forwards incoming packets from Waveshare adapter -> SocketCAN interface."""
    buffer = bytearray()
    while not stop_event.is_set():
        try:
            waiting = ser.in_waiting
            chunk = ser.read(waiting if waiting > 0 else 1)
            if not chunk:
                continue
            buffer.extend(chunk)

            while len(buffer) >= 5:
                # Sync on 0xAA header
                if buffer[0] != 0xAA:
                    del buffer[0]
                    continue

                type_byte = buffer[1]
                # Fixed 20-byte command frames (0xAA 0x55 ...)
                if type_byte == 0x55:
                    if len(buffer) >= 20:
                        del buffer[:20]
                    else:
                        break
                    continue

                # Data frames: 0xC0 structure
                if (type_byte & 0xC0) != 0xC0:
                    del buffer[0]
                    continue

                is_ext = bool(type_byte & 0x20)
                dlc = type_byte & 0x0F
                id_len = 4 if is_ext else 2
                expected_len = 2 + id_len + dlc + 1

                if len(buffer) < expected_len:
                    break  # Wait for remaining packet bytes

                # Check if end marker matches
                if buffer[expected_len - 1] != 0x55:
                    # False sync header (0xAA was inside data), advance by 1 byte
                    del buffer[0]
                    continue

                packet = bytes(buffer[:expected_len])
                del buffer[:expected_len]

                res = waveshare_to_can_frame(packet)
                if res:
                    can_id, data = res
                    padded_data = data.ljust(8, b'\x00')
                    frame_bytes = struct.pack(CAN_FRAME_FMT, can_id, len(data), padded_data)
                    with recent_lock:
                        recently_injected.append((can_id, data))
                    try:
                        can_sock.send(frame_bytes)
                        stats["rx"] += 1
                    except Exception as e:
                        print(f"[Serial -> SocketCAN send error]: {e}", file=sys.stderr)
        except Exception as e:
            if not stop_event.is_set():
                print(f"[Serial -> SocketCAN] Error: {e}", file=sys.stderr)
            break


def main():
    parser = argparse.ArgumentParser(description="Waveshare USB-CAN-A to Linux SocketCAN Bridge")
    parser.add_argument("--serial-port", default="/dev/ttyUSB0", help="Serial port of adapter (default: /dev/ttyUSB0)")
    parser.add_argument("--serial-baud", type=int, default=2000000, help="Serial baud rate (default: 2000000)")
    parser.add_argument("--can-iface", default="vcan0", help="SocketCAN network interface (default: vcan0)")
    parser.add_argument("--can-bitrate", type=int, default=1000000, help="Physical CAN bus speed in bps (default: 1000000)")
    args = parser.parse_args()

    print(f"Opening serial port {args.serial_port} at {args.serial_baud} baud...")
    try:
        ser = serial.Serial(args.serial_port, baudrate=args.serial_baud, timeout=0.2)
    except Exception as e:
        print(f"Error opening serial port {args.serial_port}: {e}", file=sys.stderr)
        sys.exit(1)

    print(f"Configuring Waveshare adapter for {args.can_bitrate} bps CAN...")
    init_adapter(ser, args.can_bitrate)

    print(f"Binding to SocketCAN interface {args.can_iface}...")
    try:
        can_sock = socket.socket(socket.AF_CAN, socket.SOCK_RAW, CAN_RAW)
        can_sock.bind((args.can_iface,))
    except Exception as e:
        print(f"Error opening SocketCAN interface {args.can_iface}: {e}", file=sys.stderr)
        print("Tip: Make sure vcan0 is up: sudo ip link add dev vcan0 type vcan && sudo ip link set up vcan0")
        ser.close()
        sys.exit(1)

    print("\n" + "=" * 60)
    print(f"BRIDGE ACTIVE: {args.can_iface} <=====> {args.serial_port} (CAN: {args.can_bitrate} bps)")
    print("Applications using vcan0 (like main.py) now transmit directly onto the physical CAN bus!")
    print("Press Ctrl+C to stop.")
    print("=" * 60 + "\n")

    stop_event = threading.Event()
    t1 = threading.Thread(target=socketcan_to_serial_loop, args=(can_sock, ser, stop_event), daemon=True)
    t2 = threading.Thread(target=serial_to_socketcan_loop, args=(ser, can_sock, stop_event), daemon=True)

    t1.start()
    t2.start()

    last_stat = time.time()
    try:
        while True:
            time.sleep(0.5)
            now = time.time()
            if now - last_stat >= 2.0:
                last_stat = now
                if stats["tx"] > 0 or stats["rx"] > 0:
                    print(f"[Bridge Stats] Outgoing to CAN: {stats['tx']} frames | Incoming from CAN: {stats['rx']} frames", flush=True)
            if not t1.is_alive() or not t2.is_alive():
                print("Bridge worker thread stopped unexpectedly.")
                break
    except KeyboardInterrupt:
        print("\nStopping bridge...")
    finally:
        stop_event.set()
        t1.join(timeout=1.0)
        t2.join(timeout=1.0)
        can_sock.close()
        ser.close()
        print("Bridge stopped.")


if __name__ == "__main__":
    main()
