"""Send a G-code file to FluidNC line by line without uploading it to LittleFS.

Default transport is Telnet (port 23), so the serial port can stay connected to
the host controller. Each line is sent only after the previous `ok` arrives,
which keeps the planner fed without overflowing its buffer.

Usage:
    python send_gcode.py precision_all.nc
    python send_gcode.py precision_all.nc --host 192.168.1.130 --port 23
    python send_gcode.py precision_all.nc --serial COM3 --baud 115200
"""

import argparse
import re
import socket
import sys
import time

ANSI = re.compile(rb"\xff[\xfa-\xfe].*?\xff\xf0|\xff[\xf0-\xfd]|\xff[\x00-\x7f]", re.S)


class TelnetLink:
    def __init__(self, host: str, port: int, timeout: float = 5.0):
        self.sock = socket.create_connection((host, port), timeout=timeout)
        self.sock.settimeout(timeout)
        self.buf = b""

    def read_line(self, timeout: float) -> str:
        self.sock.settimeout(timeout)
        deadline = time.monotonic() + timeout
        while b"\n" not in self.buf:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                return ""
            try:
                chunk = self.sock.recv(4096)
            except socket.timeout:
                return ""
            if not chunk:
                return ""
            self.buf = ANSI.sub(b"", self.buf + chunk)
        line, self.buf = self.buf.split(b"\n", 1)
        return line.decode("utf-8", errors="replace").strip()

    def drain(self, seconds: float = 0.4):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            if not self.read_line(0.1):
                break

    def write(self, line: str):
        self.sock.sendall((line + "\n").encode("ascii", errors="ignore"))

    def close(self):
        self.sock.close()


class SerialLink:
    def __init__(self, port: str, baud: int, timeout: float = 5.0):
        import serial  # pyserial

        self.ser = serial.Serial(port, baud, timeout=timeout)
        self.ser.reset_input_buffer()

    def read_line(self, timeout: float) -> str:
        self.ser.timeout = timeout
        raw = self.ser.readline()
        return raw.decode("utf-8", errors="replace").strip()

    def drain(self, seconds: float = 0.4):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            if not self.read_line(0.1):
                break

    def write(self, line: str):
        self.ser.write((line + "\n").encode("ascii", errors="ignore"))

    def close(self):
        self.ser.close()


def load_lines(path: str):
    out = []
    for raw in open(path, encoding="utf-8", errors="replace"):
        line = raw.strip()
        if not line or line.startswith("(") or line.startswith(";"):
            continue
        # Strip trailing inline comments
        line = re.sub(r"\s*\(.*\)\s*$", "", line).strip()
        if line:
            out.append(line)
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("file", help="G-code file to stream")
    ap.add_argument("--host", default="192.168.1.130")
    ap.add_argument("--port", type=int, default=23)
    ap.add_argument("--serial", default=None, help="Use a serial port instead of Telnet")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--timeout", type=float, default=15.0, help="Per-line ok timeout")
    ap.add_argument("--unlock", action="store_true", help="Send $X before starting")
    ap.add_argument("--dry-run", action="store_true")
    args = ap.parse_args()

    lines = load_lines(args.file)
    print(f"Loaded {len(lines)} G-code lines from {args.file}")
    if args.dry_run:
        for i, line in enumerate(lines[:10], 1):
            print(f"  {i:3d}: {line}")
        return

    link = SerialLink(args.serial, args.baud) if args.serial else TelnetLink(args.host, args.port)
    try:
        link.drain(0.5)
        if args.unlock:
            link.write("$X")
            print("Unlock: $X ->", link.read_line(args.timeout))

        errors = []
        started = time.monotonic()
        for i, line in enumerate(lines, 1):
            link.write(line)
            deadline = time.monotonic() + args.timeout
            resp = ""
            while time.monotonic() < deadline:
                resp = link.read_line(0.25)
                if not resp:
                    continue
                if resp.startswith("ok"):
                    break
                if resp.startswith("error:") or resp.startswith("ALARM") or resp.startswith("Alarm"):
                    errors.append((i, line, resp))
                    break
                if resp.startswith("[MSG:") or resp.startswith("MINFO:") or resp.startswith("Grbl"):
                    continue
            else:
                errors.append((i, line, "<timeout waiting for ok>"))

            if i % 50 == 0 or i == len(lines):
                print(f"  {i}/{len(lines)} sent, {time.monotonic() - started:.1f}s, errors={len(errors)}", flush=True)
            if errors and errors[-1][0] == i:
                print(f"  [line {i}] {line} -> {errors[-1][2]}")

        print(f"Done: {len(lines)} lines in {time.monotonic() - started:.1f}s, {len(errors)} errors")
        for i, line, resp in errors[:20]:
            print(f"  ERROR line {i}: {line} -> {resp}")
        if errors:
            sys.exit(1)
    finally:
        link.close()


if __name__ == "__main__":
    main()
