"""Shared wiring for the commands: the .env file, the reader named by --from, and the sinks."""

import atexit
import os
from pathlib import Path

READERS = ("basin", "r2", "local")


def load_env(path=".env") -> None:
    """Sets variables from a KEY=VALUE file without overriding the environment."""
    p = Path(path)
    if p.exists():
        for line in p.read_text().splitlines():
            k, sep, v = line.partition("=")
            if sep and not line.lstrip().startswith("#"):
                os.environ.setdefault(k.strip(), v.strip().strip("'\""))


def open_reader(kind: str, root: str = "outputs/telemetry"):
    load_env()
    if kind == "basin":
        from robot_loop.adapters.basin import BasinReader

        return BasinReader()
    from robot_loop.adapters.bundles import BundleReader

    return BundleReader(r2() if kind == "r2" else local(root))


def r2():
    from robot_loop.adapters.r2 import R2

    load_env()
    return R2()


def remote(background=False):
    """R2, and Alloy Storage when ALLOY_API_KEY is set, pushed from a background thread when background is true."""
    from robot_loop.application.publish import Fanout, Later

    load_env()
    sinks = [r2()]
    if os.environ.get("ALLOY_API_KEY"):
        from robot_loop.adapters.alloy import Alloy

        alloy = Alloy()
        if background:
            alloy = Later(alloy)
            atexit.register(alloy.close, 30)
        sinks.append(alloy)
    return sinks[0] if len(sinks) == 1 else Fanout(sinks)


def local(root):
    from robot_loop.adapters.local import Folder

    return Folder(root)
