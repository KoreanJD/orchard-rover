"""WBS 3절 도구의 설치 상태를 실제 실행으로 확인한다.

    .venv/Scripts/python.exe scripts/check_toolchain.py
"""

from __future__ import annotations

import glob
import importlib.metadata as md
import os
import shutil
import subprocess
import sys

WSL_DISTRO = "Ubuntu-24.04"
ROS_PACKAGES = ["moveit", "moveit_servo", "ros2_control", "ros2_controllers", "gz_ros2_control",
                "canopen_ros2_control", "foxglove_bridge", "nav2_bringup",
                "robot_localization", "ros_gz_sim", "rosbag2"]


def sh(cmd: list[str], timeout: int = 60) -> tuple[bool, str]:
    """명령 실행. (성공, 첫 출력 줄)."""
    try:
        proc = subprocess.run(cmd, capture_output=True, timeout=timeout)
    except (OSError, subprocess.TimeoutExpired) as exc:
        return False, str(exc)
    out = (proc.stdout + proc.stderr).decode("utf-8", "replace").strip().replace("\x00", "")
    return proc.returncode == 0, out.splitlines()[0] if out else ""


def wsl(script: str) -> tuple[bool, str]:
    """WSL에서 로그인 셸로 실행."""
    return sh(["wsl.exe", "-d", WSL_DISTRO, "--", "bash", "-lc", script], timeout=120)


def first_glob(*patterns: str) -> str | None:
    """패턴 중 처음 맞는 경로."""
    for pattern in patterns:
        hits = sorted(glob.glob(os.path.expandvars(pattern)))
        if hits:
            return hits[-1]
    return None


def exe(name: str, patterns: list[str], args: list[str]) -> tuple[bool, str]:
    """PATH나 기본 설치 폴더에서 찾아 실행."""
    path = shutil.which(name) or first_glob(*patterns)
    if not path:
        return False, "없음"
    if not args:
        return True, path
    ok, line = sh([path, *args])
    return ok, line or path


def real_file(path: str) -> tuple[bool, str]:
    """WSL에서 파일을 확인한다.

    패키지 앱(Claude 데스크톱) 안에서는 AppData에 새로 만든 폴더가 앱 전용 위치로
    옮겨지지만 앱 안에서는 그대로 보인다. 일반 실행한 프로그램이 볼 수 있는지는
    격리 밖인 WSL에서 봐야 알 수 있다.
    """
    win = os.path.expandvars(path).replace("\\", "/")
    unix = f"/mnt/{win[0].lower()}{win[2:]}"
    ok, _ = wsl(f"test -f '{unix}'")
    return ok, win if ok else f"앱 격리 폴더에만 있거나 없음: {win}"


def pkg(name: str) -> tuple[bool, str]:
    """이 파이썬 환경의 패키지 버전."""
    try:
        return True, md.version(name)
    except md.PackageNotFoundError:
        return False, "없음"


def ros_packages() -> tuple[bool, str]:
    """ROS 패키지 인덱스에 있는지 확인."""
    script = "source /opt/ros/jazzy/setup.bash; for p in " + " ".join(ROS_PACKAGES) + \
             "; do ros2 pkg prefix $p >/dev/null 2>&1 || echo -n \"$p \"; done"
    ok, line = wsl(script)
    return ok and not line, f"없음: {line}" if line else f"{len(ROS_PACKAGES)}종 모두 있음"


FREECAD = [r"%LOCALAPPDATA%\Programs\FreeCAD*\bin", r"C:\Program Files\FreeCAD*\bin"]
KICAD_CLI = [r"%LOCALAPPDATA%\Programs\KiCad\*\bin\kicad-cli.exe", r"C:\Program Files\KiCad\*\bin\kicad-cli.exe"]
CHECKS = [
    ("기구", "CadQuery", lambda: pkg("cadquery")),
    ("기구", "FreeCAD", lambda: exe("FreeCADCmd", [p + r"\FreeCADCmd.exe" for p in FREECAD], ["--version"])),
    ("기구", "CalculiX (FreeCAD 동봉)", lambda: exe("ccx", [p + r"\ccx.exe" for p in FREECAD], [])),
    ("기구", "freecad-mcp 애드온", lambda: real_file(r"%APPDATA%\FreeCAD\v1-1\Mod\FreeCADMCP\InitGui.py")),
    ("기구", "uvx (freecad-mcp 실행)", lambda: exe("uvx", [], ["--version"])),
    ("전장", "KiCad kicad-cli", lambda: exe("kicad-cli", KICAD_CLI, ["version"])),
    ("전장", "KiBot", lambda: exe("", [r"%LOCALAPPDATA%\Programs\kibot-venv\Scripts\kibot.exe"], ["--version"])),
    ("전장", "ngspice (WSL)",lambda: wsl("ngspice --version | grep -m1 ngspice-")),
    ("전장", "WireViz", lambda: pkg("wireviz")),
    ("전장", "Graphviz", lambda: exe("dot", [r"C:\Program Files\Graphviz\bin\dot.exe"], ["-V"])),
    ("통신", "cantools", lambda: pkg("cantools")),
    ("통신", "SavvyCAN", lambda: exe("", [r"%LOCALAPPDATA%\Programs\SavvyCAN\SavvyCAN.exe"], [])),
    ("통신", "can-utils (WSL)", lambda: wsl("command -v candump")),
    ("임베디드", "Zephyr west (WSL)", lambda: wsl("~/zephyrproject/.venv/bin/west --version")),
    ("임베디드", "Zephyr 소스 (WSL)", lambda: wsl(
        "cd ~/zephyrproject/zephyr && . ./../.venv/bin/activate && git describe --tags")),
    ("로봇", "Docker", lambda: exe("docker", [], ["--version"])),
    ("로봇", "ROS 2 Jazzy 패키지 (WSL)", ros_packages),
    ("운영", "GitHub CLI", lambda: exe("gh", [], ["--version"])),
]


def main() -> int:
    sys.stdout.reconfigure(encoding="utf-8")
    missing = 0
    for group, name, fn in CHECKS:
        try:
            ok, detail = fn()
        except Exception as exc:  # 한 항목 실패가 나머지 확인을 막지 않게 한다
            ok, detail = False, str(exc)
        missing += not ok
        print(f"{'OK ' if ok else 'NO '} {group:<5} {name:<36} {detail[:70]}")
    print(f"\n{len(CHECKS)}개 중 없음 {missing}개")
    return 1 if missing else 0


if __name__ == "__main__":
    sys.exit(main())
