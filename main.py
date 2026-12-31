"""Stage Follow: keeps a PTZ camera on the speaker, using a lidar at the edge of the stage.

The window shows a page that this program serves to this computer only.
"""
import os

for name in ("OPENBLAS", "OMP", "MKL", "VECLIB_MAXIMUM"):    # one core is plenty. Leave the others alone
    os.environ.setdefault(f"{name}_{'' if name.endswith('MUM') else 'NUM_'}THREADS", "1")

# ruff: noqa: E402
import json
import secrets
import shutil
import subprocess
import sys
import threading
import time
import urllib.error
import urllib.parse
import urllib.request
import webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import lidar
import phone
import share
import stage
import updates

VERSION = "2.3"
UI = os.path.join(getattr(sys, "_MEIPASS", os.path.dirname(os.path.abspath(__file__))), "ui")
KINDS = {"html": "text/html", "js": "text/javascript", "css": "text/css"}


class Server(ThreadingHTTPServer):
    daemon_threads = True

    def __init__(self, show, updater=None):
        super().__init__(("127.0.0.1", 0), Handler)
        self.show, self.key = show, secrets.token_urlsafe(24)
        self.updater = updater or updates.Updater(VERSION, "", False)
        self.address = f"127.0.0.1:{self.server_port}"
        self.url = f"http://{self.address}/?k={self.key}"
        self.windows, self.last_window, self.guard = 0, None, threading.Lock()
        self.phone = None                    # a remote for a phone, while that is on

    def handle_error(self, request, client_address):
        pass                                 # a window that closes mid-reply is normal


class Handler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"

    def log_message(self, *_):
        pass

    def reply(self, code, body=b"", kind="application/json"):
        self.send_response(code)
        self.send_header("Content-Type", kind)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def allowed(self):
        """Only our own window knows the key. The host check stops other websites."""
        parts = urllib.parse.urlsplit(self.path)
        self.where = parts.path
        key = dict(urllib.parse.parse_qsl(parts.query)).get("k") or self.headers.get("X-Key", "")
        if self.headers.get("Host") == self.server.address \
                and secrets.compare_digest(key.encode(), self.server.key.encode()):
            return True
        self.reply(403)
        return False

    def phone(self, on):
        """Turn the remote for a phone on or off."""
        server = self.server
        with server.guard:
            old, server.phone = server.phone, None
            if old:
                old.close()
            if on:
                try:
                    server.phone = phone.Phone(server.show, PhoneHandler)
                except OSError:
                    raise stage.UserError("Couldn't start the phone remote.") from None

    def do_GET(self):
        name = urllib.parse.urlsplit(self.path).path.lstrip("/")
        if name in ("app.js", "style.css"):          # nothing secret in these
            return self.file(name)
        if name == "favicon.ico":
            return self.reply(204)
        if not self.allowed():
            return
        if self.where == "/":
            self.file("index.html")
        elif self.where == "/events":
            self.events()
        elif self.where == "/code" and self.server.phone:
            self.reply(200, self.server.phone.code(), "image/svg+xml")
        elif self.where == "/credits":
            text = ""
            for name in ("NOTICES.txt",):
                try:
                    with open(os.path.join(os.path.dirname(UI), name), encoding="utf-8") as f:
                        text += f.read() + "\n\n"
                except OSError:              # the notices are made when the app is built
                    pass
            self.reply(200, text.encode(), "text/plain; charset=utf-8")
        elif self.where == "/ports":
            found = share.find(self.server.show.networks["lidar"])
            names = [name for name, *_ in found]     # one that is on both networks shows up twice
            there = [("net:" + a, f"{name} through {via}" if names.count(name) > 1 else name, "computer")
                     for name, a, via in found]
            self.reply(200, json.dumps(there + lidar.available_ports()).encode())
        else:
            self.reply(404)

    def file(self, name):
        with open(os.path.join(UI, name), "rb") as f:
            self.reply(200, f.read(), KINDS[name.rsplit(".")[-1]] + "; charset=utf-8")

    def events(self):
        server = self.server
        self.close_connection = True
        self.send_response(200)
        self.send_header("Content-Type", "text/event-stream")
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        with server.guard:
            server.windows += 1
        try:
            shown, beat = None, time.monotonic()
            while not server.show.closing.is_set():
                state = json.dumps({**server.show.state(), "app": server.updater.state(),
                                    "phone": remote.state() if (remote := server.phone) else None})
                if state != shown or time.monotonic() - beat > 1:
                    shown, beat = state, time.monotonic()
                    self.wfile.write(f"data: {state}\n\n".encode())
                    self.wfile.flush()
                time.sleep(0.07)
        except OSError:
            pass
        finally:
            with server.guard:
                server.windows -= 1
                server.last_window = time.monotonic()
                last = server.windows == 0
            if last:                                 # nobody is watching it any more
                time.sleep(3)
                if server.windows == 0:
                    server.show.hold()

    def update(self):
        if self.server.show.following:
            raise stage.UserError("Press Hold first. The app has to close for the update.")
        self.server.updater.update()

    def do_POST(self):
        if not self.allowed():
            return
        size = int(self.headers.get("Content-Length") or 0)
        if size > 200_000:
            self.close_connection = True
            return self.reply(413)
        s = self.server.show
        jobs = {"/connect": lambda port: s.connect(port), "/disconnect": s.disconnect, "/share": s.share, "/network": s.network,
                "/learn": s.learn, "/camera": s.connect_camera, "/measure": s.measure,
                "/move": s.move, "/zoom": s.zoom, "/mark": s.mark, "/unmark": s.unmark, "/center": s.center, "/start": s.start,
                "/hold": s.hold, "/addcamera": s.add_camera, "/removecamera": s.remove_camera, "/namecamera": s.name_camera, "/feel": s.feel, "/areas": s.areas, "/shape": s.shape, "/walk": s.walk, "/person": s.follow_person, "/record": s.record, "/phone": self.phone, "/look": self.server.updater.look, "/update": self.update}
        self.run(jobs.get(self.where), size)

    def run(self, job, size):
        try:
            args = json.loads(self.rfile.read(size) or b"{}")
            if not job or not isinstance(args, dict):
                return self.reply(404)
            job(**args)
            self.reply(200, b"{}")
        except stage.UserError as e:
            self.reply(400, json.dumps({"error": str(e)}).encode())
        except (TypeError, ValueError, KeyError):
            self.reply(400, json.dumps({"error": "That didn't make sense."}).encode())


class PhoneHandler(Handler):
    """The few things that a phone may do."""

    def allowed(self):
        parts = urllib.parse.urlsplit(self.path)
        self.where = parts.path
        key = dict(urllib.parse.parse_qsl(parts.query)).get("k") or self.headers.get("X-Key", "")
        if self.server.fits(self.connection, self.headers.get("Host")) \
                and secrets.compare_digest(key.encode(), self.server.key.encode()):
            return True
        self.reply(403, b"Scan the code in Stage Follow again.", "text/plain")
        return False

    def do_GET(self):
        if not self.allowed():
            return
        if self.where == "/":
            self.file("phone.html")
        elif self.where == "/events":
            self.events()
        else:
            self.reply(404)

    def events(self):
        server = self.server
        self.close_connection = True
        self.connection.settimeout(5)
        self.send_response(200)
        self.send_header("Content-Type", "text/event-stream")
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        with server.guard:
            server.seen += 1
        try:
            shown, beat = None, 0.0
            while not server.wait(0.15):
                news = server.news()
                if news != shown or time.monotonic() - beat > 1:
                    shown, beat = news, time.monotonic()
                    self.wfile.write(f"data: {news}\n\n".encode())
        except OSError:
            pass
        finally:
            with server.guard:
                server.seen -= 1

    def do_POST(self):
        if not self.allowed():
            return
        size = int(self.headers.get("Content-Length") or 0)
        if size > 2000:
            self.close_connection = True
            return self.reply(413)
        s = self.server.show
        self.run({"/move": s.move, "/zoom": s.zoom, "/mark": s.mark, "/unmark": s.unmark, "/center": s.center, "/start": s.start,
                  "/hold": s.hold}.get(self.where), size)


def updater():
    return updates.Updater(VERSION, os.path.join(stage.folder(), "Update"))


def selftest():
    """Run through a whole practice show. The build uses it to check the finished app."""
    s = stage.Stage(remember=False)
    server = Server(s)
    threading.Thread(target=server.serve_forever, daemon=True).start()

    def ask(path, **args):
        q = urllib.request.Request(f"http://{server.address}{path}", json.dumps(args).encode(),
                                   {"X-Key": server.key})
        urllib.request.build_opener(urllib.request.ProxyHandler({})).open(q, timeout=20).read()

    def until(test, seconds):
        end = time.monotonic() + seconds
        while not test():
            if time.monotonic() > end:
                raise SystemExit("Timed out. " + s.note)
            time.sleep(0.05)
    with urllib.request.build_opener(urllib.request.ProxyHandler({})).open(server.url) as page:
        assert b"Stage Follow" in page.read()
    ask("/connect", port="practice")
    until(lambda: s.lidar.status == "scanning" and s.turn, 5)
    ask("/learn")
    until(lambda: s.tracker.background is not None, 15)
    r = s.rigs[0]
    ask("/camera", host="practice")
    until(lambda: s.tracker.followed, 20)
    end = time.monotonic() + 60
    while len(r.spots) < 4:                  # whenever the speaker stands somewhere new
        p = s.tracker.followed
        if p and abs(p.speed).max() < 0.15 and all(abs(p.spot - q[:2]).max() > 0.8 for q in r.spots):
            try:
                ask("/mark")
            except urllib.error.HTTPError:
                pass
        if time.monotonic() > end:
            raise SystemExit("Couldn't line up. " + s.note)
        time.sleep(0.2)
    assert r.aim.error < 1, s.note
    ask("/start")
    time.sleep(4)
    off = []
    for _ in range(100):
        p = s.tracker.followed
        if p and r.at:
            off.append(abs(r.at[0] - r.aim.angles(p.spot)[0]))
        time.sleep(0.05)
    until(lambda: r.speeds.sensed, 60)       # it depends on how much the speaker walks
    s.close()
    if not r.speeds.sensed or abs(r.speeds.speed(0, 30) / r.camera.speed(30) / r.camera.QUICK - 1) > 0.25:
        raise SystemExit(f"The camera's speeds weren't sensed right: {r.speeds.save()}")
    off.sort()
    if len(off) < 50 or off[len(off) // 2] > 2.5:
        raise SystemExit(f"The camera didn't follow: {off[len(off) // 2] if off else None}")
    if sys.platform == "darwin":
        import webview  # noqa: F401, the window
    if os.environ.get("CI"):                 # can the packed app talk to GitHub safely?
        try:
            updates.fetch("https://api.github.com/").close()
        except urllib.error.HTTPError:
            pass                             # it answered
    print("All good.")


def dark():
    """The title bar too, even on a Mac that is set to light."""
    try:
        import AppKit
        AppKit.NSApplication.sharedApplication().setAppearance_(
            AppKit.NSAppearance.appearanceNamed_("NSAppearanceNameDarkAqua"))
    except Exception:  # only looks. Not on a Mac, or an old one
        pass


def stay_awake():
    """A sleeping computer would leave the camera alone."""
    try:
        if sys.platform == "darwin":
            subprocess.Popen(["/usr/bin/caffeinate", "-dims", "-w", str(os.getpid())])
        elif sys.platform == "win32":
            import ctypes
            ctypes.windll.kernel32.SetThreadExecutionState(0x80000003)      # until this thread ends
        else:
            subprocess.Popen(["systemd-inhibit", "--what=idle:sleep", "--who=Stage Follow", "--why=Following",
                              "tail", "--pid", str(os.getpid()), "-f", "/dev/null"],
                             stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, env=updates.outside())
    except Exception:  # then the user's own settings count
        pass


def browser_window(url):
    """A window without tabs, by Edge or Chrome. Windows always has Edge."""
    places = [os.path.join(os.environ.get(root, ""), *rest)
              for rest in (("Microsoft", "Edge", "Application", "msedge.exe"),
                           ("Google", "Chrome", "Application", "chrome.exe"))
              for root in ("ProgramFiles(x86)", "ProgramFiles", "LOCALAPPDATA")]
    names = ("google-chrome", "chromium", "chromium-browser", "microsoft-edge", "brave-browser")
    found = [p for p in places if os.path.isfile(p)] if sys.platform == "win32" \
        else [p for p in map(shutil.which, names) if p]
    more = ["--no-first-run", "--no-default-browser-check", "--disable-background-timer-throttling",
            "--disable-renderer-backgrounding", "--disable-backgrounding-occluded-windows"]
    if sys.platform == "win32":              # its own profile, or a running browser ignores all this
        more.append("--user-data-dir=" + os.path.join(stage.folder(), "Window"))
    for program in found:
        try:
            subprocess.Popen([program, f"--app={url}", "--window-size=1280,860", *more],
                             stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, env=updates.outside())
            return
        except OSError:
            pass
    webbrowser.open(url)


def main():
    if "--selftest" in sys.argv:
        return selftest()
    if "--replace" in sys.argv:              # an update: this is the new program
        place, pid = sys.argv[sys.argv.index("--replace") + 1:][:2]
        sys.exit(updates.replace(place, int(pid), os.path.join(stage.folder(), "Update"),
                                 "--quiet" not in sys.argv))
    show = stage.Stage()
    server = Server(show, updater())
    new = server.updater
    threading.Thread(target=server.serve_forever, daemon=True).start()
    print(server.url, flush=True)
    stay_awake()
    try:
        if "--no-window" in sys.argv:
            while not new.leaving:
                time.sleep(0.5)
            return
        try:
            if sys.platform != "darwin":
                raise ImportError("the browser draws the window here")
            import webview
            dark()
            window = webview.create_window("Stage Follow", server.url, width=1280, height=820,
                                  min_size=(980, 640), background_color="#0d0f11")

            def leave():
                while not new.leaving:
                    time.sleep(0.2)
                window.destroy()
            threading.Thread(target=leave, daemon=True).start()
            webview.start()                  # until the window is closed
        except Exception:
            browser_window(server.url)
            while not new.leaving and (server.last_window is None or server.windows
                                       or time.monotonic() - server.last_window < 8):
                time.sleep(0.5)
            if new.leaving:                  # the window still has to hear about it
                time.sleep(1)
    except KeyboardInterrupt:
        pass
    finally:
        show.close()                         # this also stops the camera


if __name__ == "__main__":
    main()
