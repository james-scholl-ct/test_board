#!/usr/bin/env python3
"""USB Simple Protocol V1.1 host example.

Requires: pip install pyserial

Examples:
  python python_usb_simple_example.py --virtual COM port ping
  python python_usb_simple_example.py --virtual COM port mapinfo
  python python_usb_simple_example.py --virtual COM port set_addr --addr 0x123 --volt 0x800
  python python_usb_simple_example.py --virtual COM port set_index --index 10 --volt 2048

Protocol summary:
  SOF=55 AA, VER=01, CRC16/CCITT-FALSE over [VER..PAYLOAD]
  CMD 0x10: (addr_u16, volt_u16)*N
  CMD 0x12: (idx_u16,  volt_u16)*N
  ACK uses cmd|0x80, payload starts with (status, seq_echo)
"""

import argparse
import struct
import time

import serial

SOF = b"\x55\xAA"
VER = 0x01

# CRC-16/CCITT-FALSE
def crc16_ccitt_false(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= (b << 8)
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc


def pack_frame(cmd: int, seq: int, payload: bytes) -> bytes:
    if len(payload) > 2048:
        raise ValueError("payload too large")
    header = SOF + bytes([VER, cmd & 0xFF, seq & 0xFF]) + struct.pack("<H", len(payload))
    crc = crc16_ccitt_false(header[2:] + payload)  # [VER..PAYLOAD]
    return header + payload + struct.pack("<H", crc)


class Framer:
    def __init__(self):
        self.buf = bytearray()

    def feed(self, data: bytes):
        self.buf.extend(data)

    def next_frame(self):
        # Returns (ver, cmd, seq, payload) or None
        while True:
            if len(self.buf) < 2:
                return None
            # Find SOF
            i = self.buf.find(SOF)
            if i < 0:
                # keep last byte in case it is 0x55
                self.buf[:] = self.buf[-1:]
                return None
            if i > 0:
                del self.buf[:i]
            if len(self.buf) < 7:
                return None
            ver = self.buf[2]
            cmd = self.buf[3]
            seq = self.buf[4]
            ln = struct.unpack_from("<H", self.buf, 5)[0]
            if ver != VER or ln > 2048:
                del self.buf[0:1]
                continue
            total = 7 + ln + 2
            if len(self.buf) < total:
                return None
            payload = bytes(self.buf[7:7+ln])
            rx_crc = struct.unpack_from("<H", self.buf, 7+ln)[0]
            calc = crc16_ccitt_false(bytes(self.buf[2:7]) + payload)
            if rx_crc != calc:
                del self.buf[0:1]
                continue
            del self.buf[:total]
            return ver, cmd, seq, payload


def transact(ser: serial.Serial, cmd: int, seq: int, payload: bytes, timeout_s: float = 1.0):
    frm = pack_frame(cmd, seq, payload)
    ser.write(frm)
    ser.flush()

    fr = Framer()
    t0 = time.time()
    while time.time() - t0 < timeout_s:
        chunk = ser.read(4096)
        if chunk:
            fr.feed(chunk)
            got = fr.next_frame()
            if got:
                _ver, rcmd, rseq, rpay = got
                if rcmd == (cmd | 0x80) and rseq == seq:
                    if len(rpay) >= 2:
                        status = rpay[0]
                        seq_echo = rpay[1]
                        data = rpay[2:]
                        return status, seq_echo, data
                    return 0x0A, seq, b""
        else:
            time.sleep(0.005)
    raise TimeoutError("no ACK")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", required=True)
    ap.add_argument("--baud", type=int, default=115200)  # ignored by USB CDC on most systems
    ap.add_argument("--timeout", type=float, default=0.05)

    sub = ap.add_subparsers(dest="op", required=True)
    sub.add_parser("ping")
    sub.add_parser("mapinfo")

    p1 = sub.add_parser("set_addr")
    p1.add_argument("--addr", required=True, help="addr12 in low 12 bits, e.g. 0x123")
    p1.add_argument("--volt", required=True, help="12-bit raw code 0..4095")

    p2 = sub.add_parser("set_index")
    p2.add_argument("--index", type=int, required=True)
    p2.add_argument("--volt", required=True)

    args = ap.parse_args()

    ser = serial.Serial(args.port, args.baud, timeout=args.timeout)
    seq = 1

    try:
        if args.op == "ping":
            st, se, data = transact(ser, 0x01, seq, b"")
            print(f"PING status=0x{st:02X} seq_echo={se} data={data.hex()}")

        elif args.op == "mapinfo":
            st, se, data = transact(ser, 0x30, seq, b"")
            if len(data) >= 8:
                map_crc32, map_ver = struct.unpack("<II", data[:8])
                print(f"MAP status=0x{st:02X} seq_echo={se} crc32=0x{map_crc32:08X} ver={map_ver}")
            else:
                print(f"MAP status=0x{st:02X} seq_echo={se} data={data.hex()}")

        elif args.op == "set_addr":
            addr = int(args.addr, 0) & 0x0FFF
            volt = int(args.volt, 0) & 0x0FFF
            payload = struct.pack("<HH", addr, volt)
            st, se, data = transact(ser, 0x10, seq, payload)
            if len(data) >= 4:
                applied, bad = struct.unpack("<HH", data[:4])
                print(f"SET_ADDR status=0x{st:02X} seq_echo={se} applied={applied} bad={bad}")
            else:
                print(f"SET_ADDR status=0x{st:02X} seq_echo={se} data={data.hex()}")

        elif args.op == "set_index":
            idx = int(args.index) & 0xFFFF
            volt = int(args.volt, 0) & 0x0FFF
            payload = struct.pack("<HH", idx, volt)
            st, se, data = transact(ser, 0x12, seq, payload)
            if len(data) >= 2:
                applied = struct.unpack("<H", data[:2])[0]
                print(f"SET_INDEX status=0x{st:02X} seq_echo={se} applied={applied}")
            else:
                print(f"SET_INDEX status=0x{st:02X} seq_echo={se} data={data.hex()}")

    finally:
        ser.close()


if __name__ == "__main__":
    main()
