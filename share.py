"""Sends a lidar's raw readings to another computer, and receives them there.

The one with the lidar listens and the other one connects to it. Every turn goes out the
moment it's complete. Times are sent as durations, because two clocks never agree.
"""
import ipaddress
import json
import queue
import re
import socket
import struct
import sys
import threading
import time

import numpy as np
import psutil

from lidar import LidarError, _Source

PORT = 47815
HELLO, ASK = b"stage-follow 1 ", b"stage-follow 1?"
TURN, NEWS = 1, 2                    # kinds of messages: readings, or how the lidar is doing
HEAD = struct.Struct("<BIf")         # kind, length of what follows, seconds the turn took
MOST = 40_000


def addresses():
    """This computer's network addresses: [(address, broadcast address), ...]."""
    found = []
    try:
        up = psutil.net_if_stats()
        for name, there in psutil.net_if_addrs().items():
            for a in there:
                if a.family == socket.AF_INET and a.netmask and (name not in up or up[name].isup) \
                        and not a.address.startswith(("127.", "169.254.")):
                    net = ipaddress.ip_network(f"{a.address}/{a.netmask}", strict=False)
                    if net.prefixlen < 31:
                        found.append((a.address, str(net.broadcast_address)))
    except (OSError, ValueError):
        pass
    return found


def my_name():
    return re.sub(r"\.(local|lan|home)$", "", socket.gethostname())[:40] or "Computer"


def pack(points):
    a = np.asarray(points, float).reshape(-1, 2)
    return np.column_stack((a[:, 0] % 360 * 128, np.clip(a[:, 1] * 2, 0, 65535))) \
        .round().astype("<u2").tobytes()


def unpack(data):
    a = np.frombuffer(data[:len(data) // 4 * 4], "<u2").reshape(-1, 2)
    return list(zip((a[:, 0] / 128).tolist(), (a[:, 1] / 2).tolist()))


class Sender:
    """Offers this computer's lidar to others on the network."""

    def __init__(self, news, clear=lambda on: None, port=PORT):
        self.news, self.clear = news, clear      # news() says how the lidar is doing
        self.others, self.guard = {}, threading.Lock()
        self.done = threading.Event()
        self.server = socket.create_server(("", port), backlog=4)
        self.port = self.server.getsockname()[1]
        self.finder = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        if sys.platform != "win32":              # there it would let two programs share a port
            self.finder.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        try:
            self.finder.bind(("", self.port))
        except OSError:                          # they can still type the address
            self.finder.close()
            self.finder = None
        for work in (self._welcome, self._answer):
            threading.Thread(target=work, daemon=True).start()

    def _answer(self):
        while self.finder and not self.done.is_set():
            try:
                asked, who = self.finder.recvfrom(100)
                if asked == ASK:
                    self.finder.sendto(HELLO + my_name().encode(), who)
            except OSError:
                if self.done.wait(0.2):
                    return

    def _welcome(self):
        while not self.done.is_set():
            try:
                link, who = self.server.accept()
            except OSError:
                return
            with self.guard:
                full = len(self.others) >= 4
            if full:
                link.close()
                continue
            line = queue.Queue(maxsize=6)
            with self.guard:
                self.others[link] = (line, who[0])
            threading.Thread(target=self._serve, args=(link, line), daemon=True).start()
            threading.Thread(target=self._hear, args=(link,), daemon=True).start()

    def _serve(self, link, line):
        try:
            link.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            link.settimeout(3)
            link.sendall(HELLO + my_name().encode() + b"\n")
            told = 0.0
            while not self.done.is_set():
                if time.monotonic() - told > 0.5:
                    told = time.monotonic()
                    body = json.dumps(self.news()).encode()
                    link.sendall(HEAD.pack(NEWS, len(body), 0) + body)
                try:
                    link.sendall(line.get(timeout=0.25))
                except queue.Empty:
                    pass
        except OSError:
            pass
        finally:
            self._drop(link)

    def _hear(self, link):
        """The other side only ever asks to clear the practice stage."""
        while not self.done.is_set():
            try:
                said = link.recv(16)
            except TimeoutError:                 # nothing to say is normal
                continue
            except OSError:
                return
            if not said:
                self._drop(link)
                return
            self.clear(said[-1:] == b"1")

    def _drop(self, link):
        with self.guard:
            self.others.pop(link, None)
        link.close()

    def publish(self, seconds, points):
        body = pack(points)
        message = HEAD.pack(TURN, len(body), seconds) + body
        with self.guard:
            lines = [line for line, _ in self.others.values()]
        for line in lines:
            while True:
                try:
                    line.put_nowait(message)
                    break
                except queue.Full:               # too slow: old readings are worth nothing
                    try:
                        line.get_nowait()
                    except queue.Empty:
                        pass

    @property
    def receivers(self):
        with self.guard:
            return sorted({who for _, who in self.others.values()})

    def close(self):
        self.done.set()
        for s in (self.server, self.finder):
            if s:
                try:
                    s.shutdown(socket.SHUT_RDWR)
                except OSError:
                    pass
                s.close()
        with self.guard:
            links = list(self.others)
        for link in links:
            self._drop(link)


def find(wait=0.4, port=PORT):
    """Computers on the network that offer a lidar: [(name, address), ...]."""
    mine = addresses()
    found = {}
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        s.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
        s.settimeout(0.1)
        for there in {b for _, b in mine} | {"255.255.255.255"}:
            try:
                s.sendto(ASK, (there, port))
            except OSError:
                pass
        end = time.monotonic() + wait
        while time.monotonic() < end:
            try:
                said, who = s.recvfrom(200)
            except OSError:
                continue
            if said.startswith(HELLO):
                found[who[0]] = said[len(HELLO):].decode("utf-8", "replace")[:40]
    own = {a for a, _ in mine}
    return sorted((name, a) for a, name in found.items() if a not in own)


class RemoteLidar(_Source):
    """A lidar on another computer. Keeps trying to get back if the connection drops."""

    def __init__(self, host, port=PORT):
        super().__init__()
        self.host = host.strip()
        if not re.fullmatch(r"[\w.\-]+", self.host):
            raise LidarError("That isn't a network address. It looks like 192.168.0.20.")
        self.port, self.number = "net:" + self.host, port
        self.name, self.practice, self.link = self.host, False, None
        self.heard = 0.0

    def clear(self, on):
        """Empty the practice stage while it's being learned."""
        if self.link:
            try:
                self.link.sendall(b"1" if on else b"0")
            except OSError:
                pass

    def _run(self):
        while not self._stop.is_set():
            try:
                with socket.create_connection((self.host, self.number), timeout=3) as link:
                    link.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                    link.settimeout(2)
                    self._receive(link)
            except OSError:
                self.message = (f"No connection to {self.name}. Check that Stage Follow is open there "
                                "and sending. Trying again…")
            finally:
                self.link = None
            if not self._stop.is_set():
                self.status = "waiting"
                self._stop.wait(1)

    def _receive(self, link):
        data = link.makefile("rb")
        hello = data.readline(200)
        if not hello.startswith(HELLO):
            raise OSError("something else answered")
        self.name = hello[len(HELLO):].decode("utf-8", "replace").strip()[:40] or self.host
        self.link = link
        while not self._stop.is_set():
            head = data.read(HEAD.size)
            if len(head) < HEAD.size:
                raise OSError("the other side left")
            kind, size, seconds = HEAD.unpack(head)
            if size > MOST:
                raise OSError("that makes no sense")
            body = data.read(size)
            if len(body) < size:
                raise OSError("the other side left")
            if kind == TURN:
                self.status, self.message = "scanning", ""
                self._arrived(min(max(seconds, 0.02), 0.5), unpack(body))
            elif kind == NEWS:
                try:
                    news = json.loads(body)
                    self.practice, self.info = bool(news.get("practice")), str(news.get("info", ""))[:60]
                    if news.get("status") != "scanning":
                        self.status = "waiting"
                        self.message = f"{self.name}: " + (str(news.get("message") or "")[:200]
                                                           or "the lidar isn't connected there.")
                except (ValueError, AttributeError):
                    pass

    def _arrived(self, seconds, points):
        now = time.monotonic()
        self.latest, self.turns = points, self.turns + 1
        listener = self.listener
        if listener:
            listener(now - seconds, now, points)
