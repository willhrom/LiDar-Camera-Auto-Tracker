"""Gathers the licenses of the software that the finished app contains, for the build."""
import re
import sys
import sysconfig
from importlib import metadata

OURS = ("numpy", "pyserial", "psutil", "segno", "certifi", "pywebview")


def needed(names):
    """These packages and everything they need on this system."""
    todo, done = list(names), {}
    while todo:
        name = todo.pop()
        key = re.sub(r"[-_.]+", "-", name).lower()
        try:
            package = metadata.distribution(name)
        except metadata.PackageNotFoundError:        # not for this system
            continue
        if key not in done:
            done[key] = package
            todo += [re.match(r"[\w.-]+", r)[0] for r in package.requires or () if "extra" not in r]
    return [done[k] for k in sorted(done)]


def text():
    out = ["Stage Follow contains software by others. Thank you. These are their licenses.\n"]
    for p in needed(OURS):
        files = [f for f in p.files or () if re.search(r"(licen[sc]e|copying|notice|authors)[^/]*$", str(f), re.I)
                 and not str(f).endswith((".py", ".pyc"))]
        out.append(f"{'=' * 80}\n{p.metadata['Name']} {p.version}   {p.metadata.get('Home-page') or ''}\n"
                   f"License: {p.metadata.get('License-Expression') or (p.metadata.get('License') or 'see below').splitlines()[0]}\n")
        for f in files:
            try:
                out.append(f.locate().read_text(encoding="utf-8", errors="replace"))
            except OSError:
                pass
    out.append(f"{'=' * 80}\nPython {sys.version.split()[0]}   https://www.python.org\n")
    for place in (sysconfig.get_path("stdlib"), sys.base_prefix):
        try:
            with open(f"{place}/LICENSE.txt", encoding="utf-8", errors="replace") as f:
                out.append(f.read())
                break
        except OSError:
            pass
    else:
        out.append("Python Software Foundation License Version 2: https://docs.python.org/3/license.html\n")
    return "\n".join(out)


if __name__ == "__main__":
    print(text())
