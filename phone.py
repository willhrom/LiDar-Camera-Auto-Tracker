"""A remote for a phone on the same network: turn the camera, save spots, follow and hold.

It's off until it's turned on in the window. The address holds a new secret each time, so only
someone who scans the code can use it, and it can't change anything else in the setup.
"""
import io
import json
import re
import secrets
import socket
import socketserver
import sys
import threading
from http.server import ThreadingHTTPServer

import segno

import net

PORT = 47816


def usual():
    """The network that a phone is most likely on."""
    all_ = net.networks()
    for n in all_:
        if re.search(r"wi-?fi|wlan|wireless|airport|^wl", n.label, re.I):
            return n
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        try:
            s.connect(("192.0.2.1", 9))              # sends nothing, only picks a way out
            ours = s.getsockname()[0]
        except OSError:
            ours = ""
    return next((n for n in all_ if n.address == ours), all_[0] if all_ else None)


class Phone(ThreadingHTTPServer):
    daemon_threads = True
    allow_reuse_address = sys.platform != "win32"    # there it would let two programs share a port

    def __init__(self, show, handler):
        try:
            super().__init__(("", PORT), handler)
        except OSError:                              # taken: any other will do
            super().__init__(("", 0), handler)
        self.show, self.key = show, secrets.token_urlsafe(9)
        self.seen, self.guard, self.done = 0, threading.Lock(), threading.Event()
        threading.Thread(target=self.serve_forever, daemon=True).start()

    def server_bind(self):                           # without looking up our own name, which can take long
        socketserver.TCPServer.server_bind(self)
        self.server_name, self.server_port = self.server_address[:2]

    def handle_error(self, request, client_address):
        pass

    def network(self):
        """The network it's offered on, or None if that isn't there."""
        id = self.show.networks["phone"]
        try:
            return net.chosen(id) if id else usual()
        except net.Gone:
            return None

    def url(self):
        n = self.network()
        return n and f"http://{n.address}:{self.server_port}/?k={self.key}"

    def fits(self, link, host):
        """Whether a request came in on the chosen network, and really meant this computer."""
        ours = link.getsockname()[0]
        id = self.show.networks["phone"]
        try:
            return host == f"{ours}:{self.server_port}" and (not id or net.chosen(id).address == ours)
        except net.Gone:
            return False

    def code(self):
        """The address as a QR code to scan."""
        out = io.BytesIO()
        segno.make(self.url() or "-", error="m", micro=False).save(out, kind="svg", border=3, scale=4,
                                                                  dark="#0d0f11", light="#fff")
        return out.getvalue()

    def state(self):
        return {"url": self.url(), "seen": self.seen}

    def news(self):
        """What the phone needs to know."""
        s = self.show.state()
        return json.dumps({
            "lidar": bool(s["lidar"] and s["lidar"]["status"] == "scanning"), "learned": s["learned"],
            "people": s["people"], "zone": s["zone"], "cameras": [
                {"name": c["name"], "camera": c["on"] and c["measuring"] is None, "trouble": c["trouble"],
                 "zoom": c["zoom"], "spots": c["spots"], "lined": c["error"] is not None, "following": c["following"], "trim": c["trim"]}
                for c in s["cameras"]],
            "note": s["note"], "warn": s["warn"]})

    def close(self):
        self.done.set()
        self.shutdown()
        self.server_close()

    def wait(self, seconds):
        return self.done.wait(seconds) or self.show.closing.is_set()
