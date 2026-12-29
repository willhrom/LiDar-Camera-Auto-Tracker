"""The networks this computer is on, and connections that keep to one of them.

A network is remembered by the name of its adapter, because its address may change.
"""
import contextlib
import ipaddress
import re
import socket
import subprocess
import sys
import threading
import time

import psutil

_guard = threading.Lock()
_known, _known_when = [], -1e9
_names, _names_when = {}, -1e9


class Gone(OSError):
    """The chosen network isn't there."""


class Network:
    def __init__(self, id, label, address, mask):
        self.id, self.label, self.address = id, label, address
        self.range = ipaddress.ip_network(f"{address}/{mask}", strict=False)
        self.broadcast = str(self.range.broadcast_address)

    def has(self, address):
        try:
            return ipaddress.ip_address(address) in self.range
        except ValueError:                           # a name, not an address
            return False

    def __str__(self):
        return f"{self.label} ({self.address})"


def label(id):
    """What the system calls it. A Mac says en7 where people know it as USB LAN."""
    global _names, _names_when
    if sys.platform != "darwin":
        return id
    if id not in _names and time.monotonic() - _names_when > 30:
        _names_when = time.monotonic()
        try:
            text = subprocess.run(["/usr/sbin/networksetup", "-listallhardwareports"],
                                  capture_output=True, text=True, timeout=4).stdout
            _names = {device: name for name, device in
                      re.findall(r"Hardware Port: (.+)\nDevice: (\S+)", text)}
        except (OSError, subprocess.SubprocessError):
            pass
    return _names.get(id, id)


def networks():
    """All networks that this computer is on right now."""
    global _known, _known_when
    with _guard:
        if time.monotonic() - _known_when < 2:
            return _known
        found = []
        try:
            up = psutil.net_if_stats()
            for id, there in psutil.net_if_addrs().items():
                for a in there:
                    if a.family == socket.AF_INET and a.netmask and (id not in up or up[id].isup) \
                            and not a.address.startswith(("127.", "169.254.")):
                        with contextlib.suppress(ValueError):
                            n = Network(id, label(id), a.address, a.netmask)
                            if n.range.prefixlen < 31:
                                found.append(n)
        except (OSError, psutil.Error):
            pass
        _known, _known_when = sorted(found, key=lambda n: n.label.lower()), time.monotonic()
        return _known


def chosen(id):
    """The network with this name."""
    for n in networks():
        if n.id == id:
            return n
    raise Gone(f"The network “{label(id)}” isn't connected. Plug it in, or choose another network.")


def tie(s, n):
    """Make a socket use this network and no other."""
    try:
        if sys.platform == "darwin":
            s.setsockopt(socket.IPPROTO_IP, 25, socket.if_nametoindex(n.id))              # IP_BOUND_IF
        elif sys.platform.startswith("linux"):
            s.setsockopt(socket.SOL_SOCKET, socket.SO_BINDTODEVICE, n.id.encode() + b"\0")
    except OSError:                                  # its address, below, is nearly always enough
        pass
    s.bind((n.address, 0))                           # and Windows goes by this


def connect(host, port, timeout, id=""):
    """Connect to a computer or camera, through one network if that was chosen."""
    if not id:
        return socket.create_connection((host, port), timeout=timeout)
    n, trouble = chosen(id), None
    for *_, address in socket.getaddrinfo(host, port, socket.AF_INET, socket.SOCK_STREAM):
        s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        try:
            s.settimeout(timeout)
            tie(s, n)
            s.connect(address)
            return s
        except OSError as e:
            s.close()
            trouble = e
    raise trouble or OSError("no such address")


def through(address):
    """The label of the network that has this address of ours, or ""."""
    return next((n.label for n in networks() if n.address == address), "")


def overlap():
    """Whether two networks use the same addresses, so that nobody can tell which one is meant."""
    all_ = networks()
    return any(a.id != b.id and a.range.overlaps(b.range) for a in all_ for b in all_)


def advice(host, id=""):
    """Why there may be no way to an address, or ""."""
    host, all_ = host.split(":")[0], networks()
    try:
        if ipaddress.ip_address(host).is_loopback:
            return ""
    except ValueError:
        return ""
    if not all_:
        return "This computer isn't on any network."
    home = [n for n in all_ if n.has(host)]
    if not home:
        return ("That address isn't on a network of this computer, which is on "
                + " and ".join(map(str, all_)) + ".")
    if id and id not in [n.id for n in home]:
        return f"That address seems to be on “{home[0].label}”, but “{next((n.label for n in all_ if n.id == id), id)}” is chosen."
    return ""
