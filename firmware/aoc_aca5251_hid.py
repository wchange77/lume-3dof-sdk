#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""AOC ACA5251 (USB 0483:5743) runtime HID control and raw-report helper.

Tested on firmware 1.05.801 (bcdDevice 2.00, 512 KiB STM32 flash).
Linux hidraw only. Needs write access to the vendor HID interfaces; run as root.

The command channel is HID interface 3 (24-byte interrupt IN/OUT), which matches
lume3dof_hid_match_interfaces(). The IMU stream is HID interface 2. Commands can
also be sent as 64-byte Report 5 on interface 2; this tool uses the SDK layout.

Commands:
  status             read output switch/mode/report type/rate
  raw on | off       switch to raw Report 7 (type 0x14) or calibrated Report 2 (0x01)
  biases             read AGM accel/gyro/mag bias estimates (signed Q16.16)
  capture SEC FILE   switch to Report 7, save timestamped hex frames, restore Report 2
  decode FILE        print accel/gyro/mag floats from a captured Report-7 file
"""
import glob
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


def find_hidraw(wanted_interface):
    for sysdir in sorted(glob.glob("/sys/class/hidraw/hidraw*")):
        try:
            uevent = open(sysdir + "/device/uevent").read()
            if USB_ID not in uevent:
                continue
            iface = open(sysdir + "/device/../bInterfaceNumber").read().strip()
            if iface == wanted_interface:
                return "/dev/" + os.path.basename(sysdir)
        except OSError:
            pass
    raise SystemExit(f"AOC glasses HID interface {wanted_interface} not found")


class Device:
    def __init__(self):
        self.cmd_path = find_hidraw(CMD_INTERFACE)
        self.data_path = find_hidraw(IMU_INTERFACE)
        self.fd = os.open(self.cmd_path, os.O_RDWR | os.O_NONBLOCK)
        self.data_fd = None
        self.buffer = bytearray()
        self.data_buffer = bytearray()
        self.pending = []

    @staticmethod
    def fresh_sequence():
        # The glasses ignore a sequence number just used by the previous request.
        while True:
            value = os.urandom(1)[0]
            if value:
                return value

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
        while True:
            try:
                chunk = os.read(self.fd, 4096)
            except (BlockingIOError, OSError):
                break
            if not chunk:
                break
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
        os.write(self.fd, packet)  # SDK uses the 24-byte command interface.
        return seq

    def request(self, cmd, data=b"", timeout=0.5, attempts=20):
        for _ in range(attempts):
            self.drain()
            seq = self.write_command(cmd, data)
            deadline = time.monotonic() + timeout
            while time.monotonic() < deadline:
                ready, _, _ = select.select([self.fd], [], [], 0.02)
                if not ready:
                    continue
                for frame in self._read_available():
                    if (len(frame) >= CMD_PACKET and frame[0] == REPORT_CTRL_ID
                            and frame[1] == 0xAA and frame[4] == cmd
                            and frame[5] == seq):
                        n = frame[2]
                        if 6 + n <= CMD_PACKET - 1:
                            return frame[6:6 + n]
            time.sleep(0.05)
        raise RuntimeError(f"no HID reply for cmd 0x{cmd:02x}")

    def get_type(self):
        return self.request(CMD_GET_DATA_TYPE)[0]

    def set_type(self, value):
        reply = self.request(CMD_SET_DATA_TYPE, bytes([value]))
        if reply and reply[0] not in (value, 0):
            raise RuntimeError(f"set report type rejected: {reply.hex()}")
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
        if self.data_fd is None:
            self.data_fd = os.open(self.data_path, os.O_RDONLY | os.O_NONBLOCK)
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            while True:
                try:
                    chunk = os.read(self.data_fd, 4096)
                except (BlockingIOError, OSError):
                    break
                if not chunk:
                    break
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
    return (struct.unpack_from("<3f", frame, 9),
            struct.unpack_from("<3f", frame, 21),
            struct.unpack_from("<3f", frame, 33))


def main():
    if len(sys.argv) < 2:
        raise SystemExit(__doc__)
    action = sys.argv[1]
    dev = Device()
    print("command hidraw:", dev.cmd_path, " IMU hidraw:", dev.data_path)
    try:
        if action == "status":
            print("output switch :", dev.request(CMD_GET_OUTPUT_SW)[0])
            print("output mode   :", dev.request(CMD_GET_OUTPUT_MODE)[0])
            print("report data   :", hex(dev.get_type()))
            print("report rate   :", dev.request(CMD_GET_REPORT_RATE)[0])
        elif action == "raw" and len(sys.argv) == 3:
            if sys.argv[2] == "on":
                print("report data type ->", hex(dev.set_type(TYPE_AGM_UNCAL)))
            elif sys.argv[2] == "off":
                print("report data type ->", hex(dev.set_type(TYPE_AGM_CAL)))
            else:
                raise SystemExit("raw on|off")
        elif action == "biases":
            for name, vals in dev.read_biases().items():
                print(f"{name}: " + " ".join(f"{v:.5f}" for v in vals))
        elif action == "capture" and len(sys.argv) == 4:
            seconds = float(sys.argv[2])
            outpath = sys.argv[3]
            print("report data type ->", hex(dev.set_type(TYPE_AGM_UNCAL)))
            count = 0
            try:
                with open(outpath, "w") as out:
                    deadline = time.monotonic() + seconds
                    while time.monotonic() < deadline:
                        frame = dev.read_data_frame()
                        if frame is not None and frame[0] == REPORT_RAW_ID:
                            out.write(f"{time.time_ns()} {frame.hex()}\n")
                            count += 1
            finally:
                time.sleep(0.08)
                print("restored report data type ->",
                      hex(dev.set_type(TYPE_AGM_CAL)))
            print("wrote", count, "Report-7 frames to", outpath)
        elif action == "decode" and len(sys.argv) == 3:
            count = 0
            for line in open(sys.argv[2]):
                parts = line.split()
                if len(parts) != 2:
                    continue
                try:
                    accel, gyro, mag = decode_report7(bytes.fromhex(parts[1]))
                except ValueError:
                    continue
                if count < 5:
                    print(f"accel {accel}  gyro {gyro}  mag {mag}")
                count += 1
            print("valid frames:", count)
        else:
            raise SystemExit(__doc__)
    finally:
        dev.close()


if __name__ == "__main__":
    main()
