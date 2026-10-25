import serial
import time

DEV = '/dev/ttyUSB0'

# Configuration command for 20-byte fixed protocol
cfg = bytearray([
    0xaa, 0x55, 0x12,
    0x01,       # [3]  Baud: 1 Mbps CAN
    0x01,       # [4]  Format: Standard frame
    0, 0, 0, 0, # [5-8] Filter ID
    0, 0, 0, 0, # [9-12] Mask ID
    0x01,       # [13] Mode: 0x01 = Loopback mode
    0x01,       # [14] Auto-retransmit: 0x01
    0, 0, 0, 0, # [15-18] Reserved
    0x00        # [19] Checksum placeholder
])
# Checksum is the sum of bytes index 2 through 18 (& 0xFF)
cfg[19] = sum(cfg[2:19]) & 0xff
print(f"Config packet: {cfg.hex(' ')} (Checksum: 0x{cfg[19]:02x})")

# Test frame: Standard frame, ID 0x123, 4 bytes data [DE AD BE EF]
test_frame = bytes([0xaa, 0xc4, 0x23, 0x01, 0xde, 0xad, 0xbe, 0xef, 0x55])
print(f"Test frame:   {test_frame.hex(' ')}")

try:
    ser = serial.Serial(DEV, baudrate=2000000, timeout=0.5)
    ser.dtr = True
    ser.rts = True
    ser.reset_input_buffer()
    ser.reset_output_buffer()

    print("\n[1/3] Sending loopback configuration command...")
    ser.write(cfg)
    time.sleep(0.1)

    ack = ser.read(64)
    if ack:
        print(f"-> Adapter ACK response ({len(ack)} bytes): {ack.hex(' ')}")
    else:
        print("-> No config ACK (adapter may not send ACK for config)")

    print("[2/3] Sending test CAN frame...")
    ser.write(test_frame)
    time.sleep(0.1)

    rx = ser.read(64)
    print(f"[3/3] Received {len(rx)} bytes from adapter:")
    if rx:
        print(f"HEX: {rx.hex(' ')}")
        if test_frame in rx or b'\xde\xad\xbe\xef' in rx:
            print("\n" + "=" * 50)
            print("SUCCESS! Internal loopback confirmed working!")
            print("=" * 50)
    else:
        print("0 bytes received.")

    ser.close()

except Exception as e:
    print(f"Error: {e}")
