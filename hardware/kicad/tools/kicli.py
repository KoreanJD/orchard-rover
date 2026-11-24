"""kicad-cli 위치 찾기 (kicad-review 스킬 스크립트와 같은 규칙)."""

from __future__ import annotations

import glob
import os
import shutil


def find_cli() -> str | None:
    found = shutil.which("kicad-cli")
    if found:
        return found
    for pattern in (r"%LOCALAPPDATA%\Programs\KiCad\*\bin\kicad-cli.exe",
                    r"C:\Program Files\KiCad\*\bin\kicad-cli.exe"):
        hits = sorted(glob.glob(os.path.expandvars(pattern)))
        if hits:
            return hits[-1]
    return None


def find_kicad_python() -> str | None:
    cli = find_cli()
    if not cli:
        return None
    py = os.path.join(os.path.dirname(cli), "python.exe")
    return py if os.path.exists(py) else None
