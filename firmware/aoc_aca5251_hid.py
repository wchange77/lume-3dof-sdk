#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""AOC ACA5251 (USB 0483:5743) runtime HID control and raw-report helper.

Tested on firmware 1.05.801 (bcdDevice 2.00, 512 KiB STM32 flash).
Linux hidraw only. Device operations require existing HID access. Offline decode needs no device.

The command channel is HID interface 3 (24-byte interrupt IN/OUT), which matches
lume3dof_hid_match_interfaces(). The IMU stream is HID interface 2. Commands can
also be sent as 64-byte Report 5 on interface 2; this tool uses the SDK layout.

Commands:
  status             read output switch/mode/report type/rate
  raw on | off       switch to raw Report 7 (type 0x14) or calibrated Report 2 (0x01)
  biases             read AGM accel/gyro/mag bias estimates (signed Q16.16)
  capture SEC FILE   switch to Report 7, save timestamped hex frames, restore the original type
  decode FILE        print accel/gyro/mag floats from a captured Report-7 file
"""
import glob
import math
from pathlib import Path
import os
import select
import struct
import sys
import time

USB_ID = "0003:00000483:00005743"
IMU_INTERFACE = "02"
CMD_INTERFACE = "03"
REPORT_CTRL_ID = 0x05
REPORT_CAL_ID = 0x02
REPORT_RAW_ID = 0x07
CMD_PACKET = 24
RAW_SIZE = 46
# Total input-report size including the Report-ID byte.
REPORT_LENGTHS = {1: 36, 2: 50, 3: 26, 5: 24, 7: 46, 8: 46, 9: 36, 10: 48, 11: 48}

CMD_GET_REPORT_RATE = 0x10
CMD_GET_OUTPUT_SW = 0x11
CMD_GET_OUTPUT_MODE = 0x12
CMD_GET_DATA_TYPE = 0x13
CMD_SET_REPORT_RATE = 0x14
CMD_SET_OUTPUT_SW = 0x15
CMD_SET_OUTPUT_MODE = 0x16
CMD_SET_DATA_TYPE = 0x17
CMD_GET_AGM_BIASES = 0xF9

TYPE_AGM_CAL = 0x01
TYPE_AGM_UNCAL = 0x14


def raw_product_allowed(product):
    name = "".join(product.split()).casefold()
    return "pglass" not in name and name in {"lumiglasses", "aocglasses"}


def find_pair():
    # Match sibling USB interfaces of exactly one physical device.
    devices = {}
    for name in glob.glob("/sys/class/hidraw/hidraw*"):
        node = Path(name)
        try:
            hid = (node / "device").resolve(strict=True)
            if USB_ID not in (hid / "uevent").read_text():
                continue
            iface = (hid.parent / "bInterfaceNumber").read_text().strip()
            if iface in (CMD_INTERFACE, IMU_INTERFACE):
                group = devices.setdefault(hid.parent.parent, {})
                if iface in group:
                    raise RuntimeError("ambiguous HID interface")
                group[iface] = "/dev/" + node.name
        except OSError:
            continue
    if len(devices) != 1 or len(next(iter(devices.values()))) != 2:
        raise RuntimeError("expected exactly one complete USB device")
    group = next(iter(devices.values()))
    return group[CMD_INTERFACE], group[IMU_INTERFACE]


def reply_payload(frame, cmd, seq, data):
    if (len(frame) != CMD_PACKET or frame[:2] != b"\x05\xaa"
            or not 1 <= frame[2] <= 16 or frame[3:6] != bytes((3, cmd, seq))
            or not seq or sum(frame[:23]) & 255 != frame[23]):
        return None
    payload = frame[6:6+frame[2]]
    if cmd == CMD_GET_AGM_BIASES and (len(payload) < 15 or payload[:1] != data):
        return None
    if cmd in (CMD_GET_DATA_TYPE, CMD_GET_OUTPUT_SW, CMD_SET_DATA_TYPE) and len(payload) != 1:
        return None
    return payload


class Device:
    def __init__(self):
        self.cmd_path, self.data_path = find_pair()
        self.fd = os.open(self.cmd_path, os.O_RDWR | os.O_NONBLOCK)
        self.data_fd = None
        try:
            self.data_fd = os.open(self.data_path, os.O_RDONLY | os.O_NONBLOCK)
            if find_pair() != (self.cmd_path, self.data_path):
                raise RuntimeError("device changed while opening")
            for fd, path in ((self.fd, self.cmd_path), (self.data_fd, self.data_path)):
                if not os.path.samestat(os.fstat(fd), os.stat(path)):
                    raise RuntimeError("HID node was replaced")
        except BaseException:
            self.close()
            raise
        self.sequence = os.urandom(1)[0]
        self.buffer = bytearray()
        self.data_buffer = bytearray()

    def verify_write_target(self, raw):
        if find_pair() != (self.cmd_path,self.data_path):
            raise RuntimeError("device binding changed")
        for fd, path in ((self.fd,self.cmd_path),(self.data_fd,self.data_path)):
            if not os.path.samestat(os.fstat(fd),os.stat(path)):
                raise RuntimeError("HID node was replaced")
        usb = (Path("/sys/class/hidraw") / Path(self.data_path).name / "device").resolve(strict=True).parent.parent
        serial = (usb / "serial").read_text().strip()
        product = (usb / "product").read_text().strip()
        if not serial or not serial.strip("0") or serial.casefold()=="unknown":
            raise RuntimeError("no usable serial; refusing firmware writes")
        if raw and not raw_product_allowed(product):
            raise RuntimeError("raw switching unsupported for this product")
        if not raw and not (raw_product_allowed(product) or product.casefold()=="pglass2p"):
            raise RuntimeError("unrecognized product; no writes")

    def fresh_sequence(self):
        self.sequence = self.sequence % 255 + 1
        return self.sequence

    def _extract_reports(self):
        frames = []
        while self.buffer:
            size = REPORT_LENGTHS.get(self.buffer[0])
            if size is None:
                del self.buffer[0]
                continue
            if len(self.buffer) < size:
                break
            frames.append(bytes(self.buffer[:size]))
            del self.buffer[:size]
        return frames

    def _read_available(self):
        frames = []
        for _ in range(32):
            try:
                chunk = os.read(self.fd, 4096)
            except BlockingIOError:
                break
            if not chunk:
                raise OSError("HID disconnected")
            self.buffer.extend(chunk)
            frames.extend(self._extract_reports())
        return frames

    def drain(self, seconds=0.03):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self._read_available()
            time.sleep(0.003)
        self._read_available()
        self.buffer.clear()

    def write_command(self, cmd, data=b"", typ=1):
        if isinstance(data, str):
            data = bytes.fromhex(data)
        if len(data) > 16:
            raise ValueError("payload is at most 16 bytes")
        seq = self.fresh_sequence()
        packet = bytearray(CMD_PACKET)
        packet[0] = REPORT_CTRL_ID
        packet[1] = 0xAA
        packet[2] = len(data)
        packet[3] = typ
        packet[4] = cmd
        packet[5] = seq
        packet[6:6 + len(data)] = data
        packet[23] = sum(packet[:23]) & 0xFF
        if os.write(self.fd, packet) != CMD_PACKET:
            raise OSError("short command write")
        return seq

    def request(self, cmd, data=b"", timeout=0.5, attempts=3):
        for _ in range(attempts):
            self.drain()
            seq = self.write_command(cmd, data)
            deadline = time.monotonic() + timeout
            while time.monotonic() < deadline:
                ready, _, _ = select.select([self.fd], [], [], 0.02)
                if not ready:
                    continue
                for frame in self._read_available():
                    result = reply_payload(frame, cmd, seq, data)
                    if result is not None:
                        return result
            time.sleep(0.05)
        raise RuntimeError(f"no HID reply for cmd 0x{cmd:02x}")

    def get_type(self):
        data = self.request(CMD_GET_DATA_TYPE)
        if data not in (b"\x01", b"\x14"):
            raise RuntimeError("unknown current mode")
        return data[0]

    def set_type(self, value):
        if value not in (TYPE_AGM_UNCAL, TYPE_AGM_CAL):
            raise ValueError("invalid report type")
        self.verify_write_target(raw=True)
        reply = self.request(CMD_SET_DATA_TYPE, bytes([value]), attempts=1)
        if reply != bytes([value]):
            raise RuntimeError("set report type not acknowledged")
        time.sleep(0.1)
        actual = self.get_type()
        if actual != value:
            raise RuntimeError(f"report type readback {actual:#x} != {value:#x}")
        return actual

    def read_biases(self):
        names = ("accel(g)", "gyro(dps)", "mag(uT)")
        result = {}
        for idx, name in enumerate(names):
            reply = self.request(CMD_GET_AGM_BIASES, bytes([idx]))
            if len(reply) < 15:
                raise RuntimeError(f"bias reply too short: {reply.hex()}")
            raw = reply[1:13]
            result[name] = [int.from_bytes(raw[i:i + 4], "big", signed=True) / 65536.0
                            for i in (0, 4, 8)]
        return result

    def read_data_frame(self, timeout=0.2):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            for _ in range(32):
                try:
                    chunk = os.read(self.data_fd, 4096)
                except BlockingIOError:
                    break
                if not chunk:
                    raise OSError("IMU disconnected")
                self.data_buffer.extend(chunk)
            while self.data_buffer:
                size = REPORT_LENGTHS.get(self.data_buffer[0])
                if size is None:
                    del self.data_buffer[0]
                    continue
                if len(self.data_buffer) < size:
                    break
                frame = bytes(self.data_buffer[:size])
                del self.data_buffer[:size]
                return frame
            time.sleep(0.002)
        return None

    def close(self):
        os.close(self.fd)
        if self.data_fd is not None:
            os.close(self.data_fd)


def decode_report7(frame):
    if len(frame) != RAW_SIZE or frame[0] != REPORT_RAW_ID:
        raise ValueError("not a 46-byte Report 7")
    if (sum(frame[:45]) & 0xFF) != frame[45]:
        raise ValueError("bad Report-7 checksum")
    xyz = struct.unpack_from("<9f", frame, 9)
    if (not all(map(math.isfinite, xyz)) or not .2 < math.sqrt(sum(x*x for x in xyz[:3])) < 8
            or any(abs(x) > 2500 for x in xyz[3:6])):
        raise ValueError("invalid Report-7 measurements")
    return (struct.unpack_from("<3f", frame, 9),
            struct.unpack_from("<3f", frame, 21),
            struct.unpack_from("<3f", frame, 33))


def capture(dev, seconds, out):
    if not math.isfinite(seconds) or not 0 < seconds <= 3600:
        raise ValueError("bad capture duration")
    original = dev.get_type()
    if original not in (TYPE_AGM_UNCAL, TYPE_AGM_CAL):
        raise RuntimeError("refusing to write an unknown mode")
    changed = original != TYPE_AGM_UNCAL
    count = 0
    try:
        if changed:
            dev.set_type(TYPE_AGM_UNCAL)
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            frame = dev.read_data_frame()
            if frame is None:
                if count:
                    raise RuntimeError("data stream interrupted")
                continue
            if frame[0] != REPORT_RAW_ID:
                if count:
                    raise RuntimeError("mixed reports in capture")
                continue
            decode_report7(frame)
            stamp = time.monotonic_ns()
            if count and (frame[1] != ((last_counter + 1) & 255) or not 0 < stamp - last_stamp <= 50_000_000):
                raise RuntimeError("duplicate, missing or stalled Report 7")
            last_counter, last_stamp = frame[1], stamp
            out.write(f"{stamp} {frame.hex()}\n")
            count += 1
        if not count:
            raise RuntimeError("no valid Report-7 samples")
    finally:
        if changed and dev.get_type() != original:
            if dev.set_type(original) != original:
                raise RuntimeError("mode restore failed")
    return count


def decode_file(path):
    count = bad = last = gaps = 0
    previous_counter = None
    with open(path, encoding="ascii") as src:
        for line in src:
            try:
                stamp, hex_data = line.split()
                if (not stamp.isdecimal() or not last < int(stamp) < 2**64
                        or len(hex_data) != 92):
                    raise ValueError("bad timestamp or length")
                frame = bytes.fromhex(hex_data)
                accel, gyro, mag = decode_report7(frame)
                if previous_counter is not None and (
                        frame[1] != ((previous_counter + 1) & 255) or int(stamp) - last > 50_000_000):
                    gaps += 1
                last = int(stamp)
                previous_counter = frame[1]
            except ValueError:
                bad += 1
                continue
            if count < 5:
                print(f"accel {accel}  gyro {gyro}  mag {mag}")
            count += 1
    print("valid frames:", count, "rejected:", bad, "discontinuities:", gaps)
    return 0 if count and not bad and not gaps else 2


def main():
    args = sys.argv[1:]
    if len(args) == 2 and args[0] == "decode":
        return decode_file(args[1])
    if not (args in (["status"], ["biases"], ["raw", "on"], ["raw", "off"])
            or len(args) == 3 and args[0] == "capture"):
        raise SystemExit(__doc__)
    action = args[0]
    dev = Device()
    print("command hidraw:", dev.cmd_path, " IMU hidraw:", dev.data_path)
    try:
        if action == "status":
            print("output switch :", dev.request(CMD_GET_OUTPUT_SW)[0])
            print("output mode   :", dev.request(CMD_GET_OUTPUT_MODE)[0])
            print("report data   :", hex(dev.get_type()))
            print("report rate   :", dev.request(CMD_GET_REPORT_RATE)[0])
        elif action == "raw":
            wanted = TYPE_AGM_UNCAL if args[1] == "on" else TYPE_AGM_CAL
            before = dev.get_type()
            if before != wanted:
                try:
                    dev.set_type(wanted)
                except BaseException:
                    if dev.get_type() != before:
                        dev.set_type(before)
                    raise
            print("report data type ->", hex(wanted))
        elif action == "biases":
            for name, vals in dev.read_biases().items():
                print(f"{name}: " + " ".join(f"{v:.5f}" for v in vals))
        elif action == "capture":
            with open(args[2], "x", encoding="ascii") as out:
                count = capture(dev, float(args[1]), out)
            print("wrote", count, "Report-7 frames to", args[2])
    finally:
        dev.close()


if __name__ == "__main__":
    sys.exit(main())
