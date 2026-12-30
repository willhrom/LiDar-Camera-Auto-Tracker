# How PyInstaller puts the app together: one file for Windows and Linux, an .app for the Mac.
import os
import re
import sys
sys.path.insert(0, os.getcwd())
import notices
version = re.search(r'^VERSION = "([\d.]+)"', open("main.py").read(), re.M)[1]
os.makedirs("build", exist_ok=True)
with open("build/repo.txt", "w") as f:        # where the app looks for updates: the project that built it
    f.write(os.environ.get("GITHUB_REPOSITORY", ""))
with open("build/NOTICES.txt", "w", encoding="utf-8") as f:
    f.write(notices.text())
a = Analysis(["main.py"], datas=[("ui", "ui"), ("build/repo.txt", "."), ("LICENSE", "."), ("build/NOTICES.txt", ".")])
if sys.platform != "darwin":
    exe = EXE(PYZ(a.pure), a.scripts, a.binaries, a.datas, name="Stage-Follow", console=False,
              icon="icon.png" if sys.platform == "win32" else None)
else:
    exe = EXE(PYZ(a.pure), a.scripts, exclude_binaries=True, name="Stage Follow", console=False)
    app = BUNDLE(COLLECT(exe, a.binaries, a.datas, name="Stage Follow"), name="Stage Follow.app",
                 icon="icon.png", bundle_identifier="com.willhrom.stagefollow", version=version,
                 info_plist={
                     "NSHighResolutionCapable": True,
                     "NSRequiresAquaSystemAppearance": False,
                     "NSAppSleepDisabled": True,       # it has to keep going when it's in the back
                     "NSLocalNetworkUsageDescription": "Stage Follow turns your camera over the network.",
                     "NSAppTransportSecurity": {"NSAllowsLocalNetworking": True},
                 })
