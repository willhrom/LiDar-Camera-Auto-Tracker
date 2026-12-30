"""Talks to the Slamtec RPLIDAR C1 over its USB serial adapter."""
import sys
import threading
import time

import serial
from serial.tools import list_ports

BAUD = 460800
STOP, SCAN, GET_INFO = b"\xa5\x25", b"\xa5\x20", b"\xa5\x50"
INFO_HEADER = bytes.fromhex("a55a1400000004")
SCAN_HEADER = bytes.fromhex("a55a0500004081")


class LidarError(Exception):
    """A problem worth showing to the user as it is."""


def available_ports():
    """Return [(device, description, kind)], with likely lidars first.

    kind is "lidar", "arduino" or "".
    """
    # 0x10C4 is Silicon Labs, which makes the CP210x USB adapter chip.
    kinds = {0x10C4: "lidar", 0x2341: "arduino"}
    ports = [(p.device, p.description or "", kinds.get(p.vid, ""))
             for p in list_ports.comports() if p.vid]        # only what is plugged in by USB
    return sorted(ports, key=lambda p: ("lidar", "", "arduino").index(p[2]))


def parse_nodes(buf):
    """Remove complete 5-byte measurements from buf.

    Returns a list of (starts_new_turn, angle_deg, distance_mm).
    """
    out, i = [], 0
    while i + 5 <= len(buf):
        b = buf[i:i + 5]
        start, inverse = b[0] & 1, (b[0] >> 1) & 1
        angle = ((b[1] >> 1) | (b[2] << 7)) / 64.0
        if start == inverse or not b[1] & 1 or angle >= 361:
            i += 1  # out of step: slide along one byte
            continue
        out.append((bool(start), angle, (b[3] | (b[4] << 8)) / 4.0))
        i += 5
    del buf[:i]
    return out


class _Source:
    """Runs _run() in a thread. The window polls status, latest and turns."""

    def __init__(self):
        self.status = "connecting"   # connecting, scanning, error or closed
        self.message = ""
        self.info = ""
        self.latest = []             # newest full turn: [(angle_deg, distance_mm)]
        self.turns = 0
        self.scale, self.offset = 1.0, 0.0  # corrects distances, found by an accuracy check
        self.listener = None         # called with (start, end, points) for each turn
        self._turn_start = None
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._guarded, daemon=True)

    def start(self):
        self._thread.start()

    def close(self):
        self._stop.set()
        self._thread.join(2)

    def _publish(self, turn):
        if self.scale != 1.0 or self.offset:
            turn = [(a, max(0.0, d * self.scale + self.offset)) for a, d in turn]
        now, start = time.monotonic(), self._turn_start
        self._turn_start = now
        self.latest = turn
        self.turns += 1
        listener = self.listener
        if listener and start is not None:
            listener(start, now, turn)

    def _guarded(self):
        try:
            self._run()
            self.status = "closed"
        except LidarError as e:
            self.message, self.status = str(e), "error"
        except (serial.SerialException, OSError) as e:
            self.message = f"Lost the connection to the lidar. ({e})"
            self.status = "error"


class Lidar(_Source):
    def __init__(self, port):
        super().__init__()
        self.port = port

    def _run(self):
        try:
            ser = serial.Serial(self.port, BAUD, timeout=0.2, write_timeout=1)
        except (serial.SerialException, OSError) as e:
            if sys.platform.startswith("linux") and "ermission denied" in str(e):
                raise LidarError("Linux doesn't let you use the lidar yet. Run this in a terminal, "
                                 "then log out and in: sudo usermod -aG dialout $USER") from e
            raise LidarError(f"Couldn't open {self.port}. Close any other program "
                             f"using the lidar, then try again. ({e})") from e
        try:
            self._scan(ser)
        finally:
            try:
                ser.write(STOP)
                ser.flush()
                time.sleep(0.05)
            except (serial.SerialException, OSError):
                pass
            ser.close()

    def _wait_for(self, ser, header, timeout):
        buf, end = b"", time.monotonic() + timeout
        while time.monotonic() < end and not self._stop.is_set():
            buf = (buf + ser.read(1))[-len(header):]
            if buf == header:
                return True
        return False

    def _scan(self, ser):
        ser.dtr = False
        ser.write(STOP)
        time.sleep(0.1)
        ser.reset_input_buffer()

        ser.write(GET_INFO)
        if not self._wait_for(ser, INFO_HEADER, 3):
            if self._stop.is_set():
                return
            raise LidarError(f"{self.port} opened, but no lidar answered. "
                             "Check that you picked the right port.")
        info = ser.read(20)
        if len(info) == 20:
            self.info = f"Firmware {info[2]}.{info[1]:02d}"

        ser.write(SCAN)
        if not self._wait_for(ser, SCAN_HEADER, 5):
            if self._stop.is_set():
                return
            raise LidarError("The lidar answered but didn't start scanning. "
                             "Unplug it, plug it back in and try again.")
        self.status = "scanning"

        buf, turn = bytearray(), []
        last_data = time.monotonic()
        while not self._stop.is_set():
            time.sleep(0.008)                # crumb by crumb would keep the computer busy for nothing
            data = ser.read(max(1, ser.in_waiting))
            if data:
                last_data = time.monotonic()
            elif time.monotonic() - last_data > 3:
                raise LidarError("The lidar stopped sending data. "
                                 "Check the cable and connect again.")
            buf += data
            for new_turn, angle, dist in parse_nodes(buf):
                if new_turn and turn:
                    self._publish(turn)
                    turn = []
                if dist > 0:  # 0 means nothing was detected
                    turn.append((angle, dist))
