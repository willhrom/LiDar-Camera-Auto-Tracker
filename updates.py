"""Finds newer versions among the project's GitHub releases, and puts them in place.

Nothing happens by itself: the app only says that there is a new version. After a click it
downloads it and checks it. Then the new program starts, waits until the old one has closed,
takes its place and opens itself.
"""
import hashlib
import json
import os
import platform
import re
import shutil
import ssl
import subprocess
import sys
import tarfile
import threading
import time
import urllib.error
import urllib.request

import certifi
import psutil

BIGGEST = 300_000_000


def repository():
    """The GitHub project that built this app, such as willhrom/stage-follow."""
    try:
        with open(os.path.join(getattr(sys, "_MEIPASS", ""), "repo.txt")) as f:
            name = f.read().strip()
    except OSError:
        name = ""
    return name if re.fullmatch(r"[\w.-]+/[\w.-]+", name) else "willhrom/stage-follow"


def packaged():
    return bool(getattr(sys, "frozen", False))


def asset():
    """The name of the file for this kind of computer."""
    if sys.platform == "win32":
        return "Stage-Follow-Windows.exe"
    if sys.platform == "darwin":
        return f"Stage-Follow-Mac-{'Apple-Silicon' if platform.machine() == 'arm64' else 'Intel'}.zip"
    return "Stage-Follow-Linux.tar.gz"


def bundle(program):
    """What makes up the app: the .app folder on a Mac, one file elsewhere."""
    program = os.path.realpath(program)
    if sys.platform == "darwin" and program.endswith(".app"):
        return program
    return os.path.dirname(os.path.dirname(os.path.dirname(program))) if sys.platform == "darwin" else program


def program(place):
    """The file to run in it."""
    return os.path.join(place, "Contents", "MacOS", "Stage Follow") if sys.platform == "darwin" else place


def newer(tag, than):
    """Whether a release tag such as v1.6 is a later version."""
    def numbers(v):
        return [int(n) for n in v.lstrip("v").split(".")]
    return bool(re.fullmatch(r"v?\d+(\.\d+){1,3}", tag)) and numbers(tag) > numbers(than)


def outside():
    """The surroundings for other programs: without what the packed app sets for itself."""
    env = dict(os.environ)
    before = env.pop("LD_LIBRARY_PATH_ORIG", None)
    if packaged() and sys.platform.startswith("linux"):
        env.pop("LD_LIBRARY_PATH", None)
        if before:
            env["LD_LIBRARY_PATH"] = before
    return env


def launch(*command):
    """Start another copy of the app, on its own."""
    more = {"creationflags": subprocess.DETACHED_PROCESS} if sys.platform == "win32" else {"start_new_session": True}
    subprocess.Popen(command, env={**outside(), "PYINSTALLER_RESET_ENVIRONMENT": "1"}, close_fds=True,
                     stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, **more)


def fetch(address, seconds=15):
    safe = ssl.create_default_context()
    safe.load_verify_locations(certifi.where())      # a packed app doesn't find the Mac's own list
    request = urllib.request.Request(address, headers={"User-Agent": "StageFollow",
                                                       "Accept": "application/vnd.github+json"})
    return urllib.request.urlopen(request, timeout=seconds, context=safe)


def _remove(path):
    if os.path.isdir(path) and not os.path.islink(path):
        shutil.rmtree(path, ignore_errors=True)
    elif os.path.lexists(path):
        os.remove(path)


def put(new, place, patience=60):
    """Swap the app at place for the new one. If that fails, the old one is left as it was."""
    fresh, old = place + ".new", place + ".old"
    try:
        _remove(fresh)
        _remove(old)
        if os.path.isdir(new):
            shutil.copytree(new, fresh, symlinks=True)
        else:
            shutil.copy2(new, fresh)
        end = time.monotonic() + patience
        while True:                                  # Windows may hold on to it for a moment
            try:
                os.rename(place, old)
                break
            except PermissionError:
                if sys.platform != "win32" or time.monotonic() > end:
                    raise
                time.sleep(0.5)
        try:
            os.rename(fresh, place)
        except OSError:
            os.rename(old, place)
            raise
    except OSError:
        try:
            _remove(fresh)
        except OSError:
            pass
        raise
    try:
        _remove(old)
    except OSError:                                  # it goes at the next update
        pass


def running(pid):
    try:
        return bool(pid) and psutil.Process(pid).status() != psutil.STATUS_ZOMBIE
    except psutil.NoSuchProcess:
        return False
    except psutil.Error:
        return True


def replace(place, pid, folder, start=True):
    """Runs in the new program. Returns an exit code."""
    end = time.monotonic() + 90
    while running(pid) and time.monotonic() < end:
        time.sleep(0.2)
    code = 0
    try:
        put(bundle(sys.executable), place)
    except OSError as e:
        code = 1
        try:
            with open(os.path.join(folder, "failed.txt"), "w", encoding="utf-8") as f:
                f.write(str(e))
        except OSError:
            pass
    if start:                                        # the new one, or the old one if it didn't work
        launch(program(place))
    return code


class Updater:
    """Looks for a newer release now and then. The window shows state()."""

    def __init__(self, version, folder, active=None):
        self.version, self.folder, self.repo = version, folder, repository()
        self.latest = f"https://api.github.com/repos/{self.repo}/releases/latest"
        self.files = f"https://github.com/{self.repo}/releases/download/"
        self.active = packaged() if active is None else active
        self.found = None                            # (version, address, size, sha256)
        self.status, self.note, self.progress = "", "", 0.0
        self.leaving = False                         # the app should close, so that the new one can start
        self.guard = threading.Lock()
        if self.active:
            if os.path.exists(os.path.join(folder, "failed.txt")):
                self.status, self.note = "failed", "The new version couldn't be put in place. Download it from GitHub instead."
            shutil.rmtree(folder, ignore_errors=True)
            threading.Thread(target=self._watch, daemon=True).start()

    def state(self):
        return {"version": self.version, "active": self.active, "found": self.found and self.found[0],
                "status": self.status, "note": self.note, "progress": round(self.progress, 2),
                "leaving": self.leaving, "page": f"https://github.com/{self.repo}/releases/latest"}

    def _watch(self):
        while True:
            self.look(asked=False)
            time.sleep(6 * 3600)

    def look(self, asked=True):
        """Is there a newer version? Without the internet, only says so if somebody asked."""
        with self.guard:
            if self.status in ("downloading", "starting"):
                return
            before = self.status, self.note
            if asked:
                self.status, self.note = "looking", ""
            try:
                with fetch(self.latest) as reply:
                    self.found = self.pick(json.loads(reply.read(2_000_000)))
                if asked or not before[1]:
                    self.status, self.note = "", "" if self.found else "Up to date."
            except urllib.error.HTTPError as e:
                self.status, self.note = "", (
                    "Can't look for updates: the project on GitHub is private or has no release yet."
                    if e.code == 404 else "GitHub is busy. Try again in an hour." if asked else before[1])
            except (OSError, ValueError, KeyError, TypeError):
                self.status, self.note = ("", "Can't reach GitHub. Is this computer online?") if asked else before

    def pick(self, release):
        """A release counts if it's newer and says exactly which file it has for this computer."""
        tag = str(release["tag_name"])
        for a in release["assets"] if newer(tag, self.version) else ():
            digest = str(a.get("digest") or "")
            if a["name"] == asset() and 0 < int(a["size"]) < BIGGEST \
                    and a["browser_download_url"].startswith(self.files) \
                    and re.fullmatch(r"sha256:[0-9a-f]{64}", digest):
                return tag.lstrip("v"), a["browser_download_url"], int(a["size"]), digest[7:]
        return None

    def update(self):
        with self.guard:
            if not self.found or self.status in ("downloading", "starting"):
                return
            self.status, self.note, self.progress = "downloading", "", 0.0
        threading.Thread(target=self._update, daemon=True).start()

    def _update(self):
        place = bundle(sys.executable)
        try:
            self._check(place)
            new = self.unpack(self.download())
            launch(program(new), "--replace", place, str(os.getpid()))
            self.status, self.leaving = "starting", True
        except PermissionError as e:
            self.status, self.note = "failed", str(e)
        except (OSError, ValueError, KeyError, tarfile.TarError, subprocess.SubprocessError):
            self.status, self.note = "failed", "The download didn't work. Try again."

    def _check(self, place):
        """Better to find out now than after closing the app."""
        if "/AppTranslocation/" in place:            # macOS runs it from a hidden copy until it's moved
            raise PermissionError("Move Stage Follow to Applications, open it from there and try again.")
        try:
            os.mkdir(place + ".new")
            os.rmdir(place + ".new")
        except FileExistsError:
            pass
        except OSError:
            raise PermissionError("Stage Follow can't change the folder it's in. Move it to a folder "
                                  "of your own and try again.") from None

    def download(self):
        """Fetch the release and check it, byte for byte. Returns its path."""
        with fetch(self.latest) as reply:            # it may have been rebuilt since
            self.found = self.pick(json.loads(reply.read(2_000_000))) or self.found
        _, address, size, sha256 = self.found
        shutil.rmtree(self.folder, ignore_errors=True)
        os.makedirs(self.folder)
        path, seen, done = os.path.join(self.folder, asset()), hashlib.sha256(), 0
        with fetch(address, 30) as reply, open(path, "wb") as f:
            while chunk := reply.read(1 << 18):
                done += len(chunk)
                if done > size:
                    break
                seen.update(chunk)
                f.write(chunk)
                self.progress = done / size
        if done != size or seen.hexdigest() != sha256:
            os.remove(path)
            raise ValueError("the download doesn't match the release")
        return path

    def unpack(self, path):
        """Returns the new app."""
        if path.endswith(".exe"):
            return path
        if path.endswith(".zip"):                    # ditto keeps the links and permissions of an .app
            subprocess.run(["/usr/bin/ditto", "-x", "-k", path, self.folder], check=True, timeout=120)
            new = os.path.join(self.folder, "Stage Follow.app")
            subprocess.run(["/usr/bin/codesign", "--verify", "--deep", new], check=True, timeout=120)
            return new
        with tarfile.open(path) as t:
            t.extract("Stage-Follow", self.folder, filter="data")
        new = os.path.join(self.folder, "Stage-Follow")
        os.chmod(new, 0o755)
        return new
