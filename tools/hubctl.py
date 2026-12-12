#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""
Run programs on one or more Pybricks hubs over USB, from the command line.

Hubs are found by the name they were flashed with (shown as the USB product
name), so several hubs can be plugged in at once:

    python tools/hubctl.py list
    python tools/hubctl.py run swerve-right right.py swerve-left left.py
    python tools/hubctl.py stop swerve-left swerve-right

`run` compiles each script with this repository's mpy-cross, downloads it,
starts the programs in the order given, and prints every hub's output with the
hub name in front, until all programs end. Ctrl-C stops all of them.

This uses the Pybricks USB protocol that the firmware already implements (see
the COBS and message type notes at the end of lib/pbio/include/pbio/protocol.h
and lib/pbio/src/cobs.c). Needs pyserial, which the repo's uv environment has.
"""

import argparse
import pathlib
import struct
import subprocess
import sys
import time

import serial
import serial.tools.list_ports

PBTOP = pathlib.Path(__file__).resolve().parent.parent
COMPILE = PBTOP / "tools" / "compile.py"

LEGO_USB_VID = 0x0694

# Host to hub message types (pbio_pybricks_usb_out_ep_msg_t).
OUT_SUBSCRIBE = 1
OUT_COMMAND = 2

# Hub to host message types (pbio_pybricks_usb_in_ep_msg_t).
IN_RESPONSE = 1
IN_EVENT = 2

# Commands (pbio_pybricks_command_t).
CMD_STOP_USER_PROGRAM = 0
CMD_START_USER_PROGRAM = 1
CMD_WRITE_USER_PROGRAM_META = 3
CMD_WRITE_USER_RAM = 4
CMD_WRITE_STDIN = 6

# Events (pbio_pybricks_event_t).
EVENT_STATUS_REPORT = 0
EVENT_WRITE_STDOUT = 1

STATUS_USER_PROGRAM_RUNNING = 1 << 6

# WRITE_USER_RAM allows up to 507 data bytes, but on macOS, messages over
# roughly 300 bytes have been seen to jam the hub's USB receive until it is
# restarted (cause not found yet). 256-byte chunks stay well clear of that.
RAM_CHUNK = 256


# --- COBS, SPIKE Prime variant (mirrors lib/pbio/src/cobs.c) ---------------

COBS_DELIMITER = 0x02
COBS_HIGH_PRIORITY = 0x01
COBS_XOR = 0x03
COBS_MAX_DELIMITER = 0x02
COBS_CODE_OFFSET = 2
COBS_MAX_BLOCK = 84
COBS_NO_DELIMITER = 0xFF


def cobs_encode(prefix: int, data: bytes) -> bytes:
    out = bytearray([COBS_NO_DELIMITER])
    code_idx = 0
    block = 1
    for byte in bytes([prefix]) + bytes(data):
        if byte > COBS_MAX_DELIMITER:
            out.append(byte)
            block += 1
        if byte <= COBS_MAX_DELIMITER or block > COBS_MAX_BLOCK:
            if byte <= COBS_MAX_DELIMITER:
                out[code_idx] = byte * COBS_MAX_BLOCK + block + COBS_CODE_OFFSET
            code_idx = len(out)
            out.append(COBS_NO_DELIMITER)
            block = 1
    out[code_idx] = block + COBS_CODE_OFFSET
    return bytes(b ^ COBS_XOR for b in out) + bytes([COBS_DELIMITER])


def _cobs_unescape(code: int):
    if code == COBS_NO_DELIMITER:
        return False, 0, COBS_MAX_BLOCK + 1
    offset = code - COBS_CODE_OFFSET
    value, block = divmod(offset, COBS_MAX_BLOCK)
    if block == 0:
        block = COBS_MAX_BLOCK
        value -= 1
    return True, value, block


def cobs_decode(frame: bytes) -> bytes:
    """Decodes one frame (delimiter stripped). Returns prefix + payload."""
    i = 0
    if frame and frame[0] == COBS_HIGH_PRIORITY:
        i = 1
    if i >= len(frame):
        return b""
    out = bytearray()
    has_value, value, block = _cobs_unescape(frame[i] ^ COBS_XOR)
    i += 1
    while i < len(frame):
        byte = frame[i] ^ COBS_XOR
        i += 1
        block -= 1
        if block > 0:
            out.append(byte)
            continue
        if has_value:
            out.append(value)
        has_value, value, block = _cobs_unescape(byte)
    return bytes(out)


# --- Hub connection ---------------------------------------------------------


class HubError(Exception):
    pass


def find_hubs():
    """Returns {name: port} for every Pybricks hub on USB."""
    hubs = {}
    for p in serial.tools.list_ports.comports():
        if p.vid != LEGO_USB_VID:
            continue
        # The USB product name is "<hub name> (<hub type>)".
        name = (p.product or p.description or "").rsplit(" (", 1)[0]
        hubs[name] = p.device
    return hubs


def port_users(port: str):
    """Names of other programs that have this serial port open (macOS/Linux)."""
    import os

    try:
        out = subprocess.run(
            ["lsof", "-Fpc", port], capture_output=True, text=True, timeout=5
        ).stdout
    except (OSError, subprocess.TimeoutExpired):
        return []
    names, pid = set(), None
    for line in out.splitlines():
        if line.startswith("p"):
            pid = int(line[1:])
        elif line.startswith("c") and pid != os.getpid():
            names.add(line[1:])
    return sorted(names)


class Hub:
    def __init__(self, name: str, port: str):
        self.name = name
        self.ser = serial.Serial(port, timeout=0, write_timeout=1)
        self.ser.dtr = True
        self.rx = bytearray()
        self.tag = 0
        self.responses = {}
        self.status = None
        self.line = bytearray()
        self.seen_running = False

    # Low level.

    def _send(self, prefix: int, payload: bytes):
        try:
            self.ser.write(cobs_encode(prefix, payload))
        except serial.SerialTimeoutException:
            raise HubError(
                f"{self.name}: hub is not accepting data over USB. "
                "Restart the hub (hold the center button) and try again."
            )

    def poll(self):
        """Reads what is waiting and handles every complete message."""
        waiting = self.ser.in_waiting
        if waiting:
            self.rx += self.ser.read(waiting)
        while True:
            end = self.rx.find(COBS_DELIMITER)
            if end < 0:
                return
            frame = bytes(self.rx[:end])
            del self.rx[: end + 1]
            msg = cobs_decode(frame)
            if len(msg) >= 2:
                self._handle(msg[0], msg[1:])

    def _handle(self, kind: int, payload: bytes):
        if kind == IN_RESPONSE and len(payload) >= 5:
            self.responses[payload[0]] = struct.unpack_from("<I", payload, 1)[0]
        elif kind == IN_EVENT:
            event, data = payload[0], payload[1:]
            if event == EVENT_STATUS_REPORT and len(data) >= 4:
                self.status = struct.unpack_from("<I", data)[0]
                if self.running:
                    self.seen_running = True
            elif event == EVENT_WRITE_STDOUT:
                self._stdout(data)

    def _stdout(self, data: bytes):
        self.line += data
        while b"\n" in self.line:
            line, _, rest = bytes(self.line).partition(b"\n")
            self.line = bytearray(rest)
            text = line.decode(errors="replace").rstrip("\r")
            print(f"{self.name}: {text}", flush=True)

    def flush_output(self):
        if self.line:
            self._stdout(b"\n")

    # Commands.

    def command(self, cmd: bytes, timeout: float = 3.0):
        self.tag = (self.tag + 1) & 0xFF
        tag = self.tag
        self.responses.pop(tag, None)
        self._send(OUT_COMMAND, bytes([tag]) + cmd)
        deadline = time.monotonic() + timeout
        while tag not in self.responses:
            if time.monotonic() > deadline:
                raise HubError(f"{self.name}: no response to command {cmd[0]}")
            self.poll()
            time.sleep(0.001)
        status = self.responses.pop(tag)
        if status:
            raise HubError(f"{self.name}: command {cmd[0]} failed, error 0x{status:x}")

    def connect(self, timeout: float = 2.0):
        # The hub sends its status only when a subscription starts. If an
        # earlier session closed the port without the hub noticing, the hub
        # still counts it as subscribed, so unsubscribe first to start fresh.
        self._send(OUT_SUBSCRIBE, b"\x00")
        self._send(OUT_SUBSCRIBE, b"\x01")
        deadline = time.monotonic() + timeout
        while self.status is None and time.monotonic() < deadline:
            self.poll()
            time.sleep(0.005)
        if self.status is None:
            others = port_users(self.ser.port)
            if others:
                raise HubError(
                    f"{self.name}: no reply, and {', '.join(others)} also has this "
                    "port open and is taking the hub's replies. Quit it and retry."
                )
            raise HubError(
                f"{self.name}: no reply from hub. If it runs Pybricks, its USB "
                "link may be stuck: restart the hub (hold the center button)."
            )

    @property
    def running(self) -> bool:
        return bool(self.status is not None and self.status & STATUS_USER_PROGRAM_RUNNING)

    def stop(self, timeout: float = 2.0):
        if not self.running:
            return
        self.command(bytes([CMD_STOP_USER_PROGRAM]))
        deadline = time.monotonic() + timeout
        while self.running and time.monotonic() < deadline:
            self.poll()
            time.sleep(0.005)

    def download(self, blob: bytes):
        meta = bytes([CMD_WRITE_USER_PROGRAM_META])
        self.command(meta + struct.pack("<I", 0))
        for offset in range(0, len(blob), RAM_CHUNK):
            chunk = blob[offset : offset + RAM_CHUNK]
            self.command(bytes([CMD_WRITE_USER_RAM]) + struct.pack("<I", offset) + chunk)
        self.command(meta + struct.pack("<I", len(blob)))

    def start(self):
        self.seen_running = False
        self.command(bytes([CMD_START_USER_PROGRAM]))

    def close(self):
        try:
            self._send(OUT_SUBSCRIBE, b"\x00")
        except Exception:
            pass
        try:
            self.ser.close()
        except Exception:
            pass


# --- Commands ---------------------------------------------------------------


def compile_script(path: pathlib.Path) -> bytes:
    result = subprocess.run(
        [sys.executable, str(COMPILE), str(path)], capture_output=True
    )
    if result.returncode:
        sys.stderr.write(result.stderr.decode(errors="replace"))
        raise HubError(f"could not compile {path}")
    return result.stdout


def open_hubs(names):
    found = find_hubs()
    missing = [n for n in names if n not in found]
    if missing:
        have = ", ".join(sorted(found)) or "none"
        raise HubError(f"not found on USB: {', '.join(missing)} (found: {have})")
    hubs = []
    try:
        for name in names:
            hub = Hub(name, found[name])
            hubs.append(hub)
            hub.connect()
    except Exception:
        for hub in hubs:
            hub.close()
        raise
    return hubs


def cmd_list(args):
    found = find_hubs()
    if not found:
        print("No Pybricks hubs on USB.")
    for name, port in sorted(found.items()):
        print(f"{name}\t{port}")


def cmd_stop(args):
    hubs = open_hubs(args.hubs)
    try:
        for hub in hubs:
            hub.stop()
            print(f"{hub.name}: stopped")
    finally:
        for hub in hubs:
            hub.close()


def cmd_run(args):
    pairs = args.pairs
    if len(pairs) % 2:
        raise HubError("run takes pairs: HUB SCRIPT [HUB SCRIPT ...]")
    jobs = [(pairs[i], pathlib.Path(pairs[i + 1])) for i in range(0, len(pairs), 2)]

    if args.until and args.until not in [name for name, _ in jobs]:
        raise HubError(f"--until {args.until} is not one of the hubs to run")

    blobs = {name: compile_script(path) for name, path in jobs}
    hubs = open_hubs([name for name, _ in jobs])
    until = next((h for h in hubs if h.name == args.until), None)
    try:
        for hub in hubs:
            hub.stop()
            t0 = time.monotonic()
            hub.download(blobs[hub.name])
            ms = (time.monotonic() - t0) * 1000
            print(f"{hub.name}: downloaded {len(blobs[hub.name])} bytes in {ms:.0f} ms", flush=True)

        for i, hub in enumerate(hubs):
            if i and args.delay:
                time.sleep(args.delay)
            hub.start()

        # Wait for every program to start and then end.
        start = time.monotonic()
        while True:
            for hub in hubs:
                hub.poll()
            starting = time.monotonic() - start < 2.0
            if all(h.seen_running and not h.running for h in hubs):
                break
            if until and until.seen_running and not until.running:
                # The hub we were waiting for is done: stop the others.
                for hub in hubs:
                    if hub.running:
                        hub.stop()
                break
            if not starting and not any(h.running for h in hubs):
                break
            time.sleep(0.002)
    except KeyboardInterrupt:
        print("\nStopping...", flush=True)
        for hub in hubs:
            try:
                hub.stop()
            except HubError:
                pass
    finally:
        for hub in hubs:
            hub.flush_output()
            hub.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    sub = parser.add_subparsers(dest="cmd", required=True)

    sub.add_parser("list", help="list hubs on USB")

    p = sub.add_parser("stop", help="stop the program on these hubs")
    p.add_argument("hubs", nargs="+", metavar="HUB")

    p = sub.add_parser("run", help="download and run: HUB SCRIPT [HUB SCRIPT ...]")
    p.add_argument("pairs", nargs="+", metavar="HUB SCRIPT")
    p.add_argument(
        "--delay",
        type=float,
        default=0.5,
        help="seconds between starting each hub (default 0.5)",
    )
    p.add_argument(
        "--until",
        metavar="HUB",
        help="when this hub's program ends, stop the others too",
    )

    args = parser.parse_args()
    try:
        {"list": cmd_list, "stop": cmd_stop, "run": cmd_run}[args.cmd](args)
    except HubError as e:
        sys.exit(f"error: {e}")


if __name__ == "__main__":
    main()
