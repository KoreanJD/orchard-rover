"""전체 출력을 다시 만들고, 테스트를 돌리고, git과 비교해 변경과 문서 불일치 후보를 보고한다."""

from __future__ import annotations

import argparse
import re
import subprocess
import sys
import tempfile
import time
from pathlib import Path

DEFAULT_ROOT = Path(__file__).resolve().parents[4]
MODULE_ARGS = {"rocker_bogie_cad": ["--pose", "12"]}   # 커밋된 구동체 출력의 기준 자세 (README)
MODULES = [
    ("rocker_bogie_cad", False),
    ("shoulder_joint", False),
    ("wrist_joint", False),
    ("arm_assembly", False),
    ("base_joint", False),
    ("arm_workspace", False),
    ("arm_pose_render", False),
    ("cable_routing", False),
    ("plate_dxf", False),
    ("urdf_export", False),
    ("weeder", False),          # S22 예초 장치·S23 적재대 (2026-11-19 범위 변경)
    ("transport_check", True),
    ("motion_check", True),
    ("enclosure", True),        # F11·I2·I5 보고서, 경고 표시 STEP·그림 (2026-11-07)
]
# 내용이 같아도 실행마다 달라지는 부분
NOISE = {
    # STEP 헤더 시각
    ".step": re.compile(rb"^FILE_NAME\(.*?;\s*$", re.M | re.S),
}
# DXF는 도형이 있는 ENTITIES 구역만 비교한다. 헤더의 시각·GUID와 OBJECTS 구역의 순서는
# 같은 코드로 다시 만들어도 실행마다 달라진다.
DXF_ENTITIES = re.compile(rb"^\s*2\nENTITIES\n(.*?)^\s*0\nENDSEC", re.M | re.S)
DOC_FILES = ["README.md", "docs/*.md"]
DOC_EXCLUDE = {"productization-wbs.md", "design-targets-qa.md"}   # 계획·기준 문서, 생성값 기록이 아님
NUMBER = re.compile(r"(?<![\w.])\d+\.\d+|(?<![\w.])\d{3,}(?![\w.])")


def run_module(root: Path, name: str) -> tuple[bool, float, str]:
    """모듈 하나 실행. (성공, 초, 마지막 출력)."""
    start = time.time()
    proc = subprocess.run([sys.executable, "-m", f"orchard_rover.{name}", *MODULE_ARGS.get(name, [])], cwd=root,
                          capture_output=True, text=True, encoding="utf-8", errors="replace",
                          env=_env())
    return proc.returncode == 0, time.time() - start, (proc.stdout + proc.stderr).strip()


def _env() -> dict:
    import os
    env = dict(os.environ)
    env["PYTHONIOENCODING"] = "utf-8"
    env["PYTHONUTF8"] = "1"
    return env


def write_summary(root: Path) -> bool:
    """output/design_summary.txt는 파라미터 보고서의 저장본이다."""
    proc = subprocess.run([sys.executable, "-m", "orchard_rover.rocker_bogie_params"], cwd=root,
                          capture_output=True, encoding="utf-8", errors="replace", env=_env())
    if proc.returncode != 0:
        print(proc.stderr)
        return False
    (root / "output" / "design_summary.txt").write_text(proc.stdout, encoding="utf-8", newline="\n")
    return True


def run_tests(root: Path) -> tuple[bool, int, str]:
    """(성공, 통과 수, 요약 줄)."""
    proc = subprocess.run([sys.executable, "-m", "pytest", "-q", "--tb=short"], cwd=root,
                          capture_output=True, text=True, encoding="utf-8", errors="replace", env=_env())
    out = proc.stdout.strip().splitlines()
    last = out[-1] if out else proc.stderr.strip()
    if proc.returncode != 0:
        print("\n".join(out[-40:]))
    match = re.search(r"(\d+) passed", last)
    return proc.returncode == 0, int(match.group(1)) if match else 0, last


def git(root: Path, *args: str) -> bytes:
    """git 출력. 실패하면 빈 값."""
    return subprocess.run(["git", "-c", "core.quotepath=off", *args], cwd=root, capture_output=True).stdout


def normalized(path: str, data: bytes) -> bytes:
    """잡음을 뺀 내용. 줄 끝 차이도 무시한다."""
    suffix = Path(path).suffix.lower()
    data = data.replace(b"\r\n", b"\n")
    if suffix == ".dxf":
        match = DXF_ENTITIES.search(data)
        return match.group(1) if match else data
    pattern = NOISE.get(suffix)
    return pattern.sub(b"", data) if pattern else data


def step_signature(path: Path) -> tuple:
    """솔리드 수, 솔리드별 부피, 범위. STEP은 내보낼 때마다 개체 번호와 순서가 바뀔 수 있다."""
    import cadquery as cq
    shape = cq.importers.importStep(str(path)).val()
    box = shape.BoundingBox()
    volumes = sorted(round(s.Volume(), 1) for s in shape.Solids())
    return len(volumes), volumes, tuple(round(v, 2) for v in (box.xmin, box.xmax, box.ymin, box.ymax, box.zmin, box.zmax))


def same_step_geometry(root: Path, path: str, before: bytes) -> bool:
    """HEAD의 STEP과 현재 STEP의 형상이 같은가."""
    with tempfile.TemporaryDirectory() as tmp:
        old = Path(tmp) / "head.step"
        old.write_bytes(before)
        return step_signature(old) == step_signature(root / path)


def classify_changes(root: Path) -> tuple[list[str], list[str], list[str]]:
    """output/ 변경을 (실제 변경, 잡음만, 새 파일)로 나눈다."""
    real, noise, new = [], [], []
    status = git(root, "status", "--porcelain", "--no-renames", "--", "output").decode("utf-8", "replace")
    for line in status.splitlines():
        code, path = line[:2], line[3:].strip().strip('"')
        if code == "??":
            new.append(path)
            continue
        if "D" in code:
            real.append(path)
            continue
        before = git(root, "show", f"HEAD:{path}")
        after = (root / path).read_bytes()
        same = normalized(path, before) == normalized(path, after)
        if not same and path.lower().endswith(".step"):
            same = same_step_geometry(root, path, before)
        (noise if same else real).append(path)
    return real, noise, new


def disappeared_numbers(root: Path, files: list[str]) -> set[str]:
    """바뀐 텍스트 보고서에서 사라진 수치."""
    gone: set[str] = set()
    for path in files:
        if not path.endswith(".txt"):
            continue
        before = git(root, "show", f"HEAD:{path}").decode("utf-8", "replace")
        after = (root / path).read_text(encoding="utf-8", errors="replace")
        gone |= set(NUMBER.findall(before)) - set(NUMBER.findall(after))
    return gone


def doc_warnings(root: Path, gone: set[str], passed: int) -> list[str]:
    """문서에 남은 낡은 값 후보."""
    warnings = []
    docs = [p for pat in DOC_FILES for p in root.glob(pat) if p.name not in DOC_EXCLUDE]
    for doc in docs:
        rel = doc.relative_to(root).as_posix()
        for no, line in enumerate(doc.read_text(encoding="utf-8").splitlines(), 1):
            present = set(NUMBER.findall(line)) & gone
            if present:
                warnings.append(f"{rel}:{no} 값 {', '.join(sorted(present))}: {line.strip()[:80]}")
            match = re.search(r"pytest\s+(\d+)\s*개", line)
            if match and passed and int(match.group(1)) != passed:
                warnings.append(f"{rel}:{no} 테스트 개수 {match.group(1)} ≠ 실제 {passed}")
    return warnings


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--root", type=Path, default=DEFAULT_ROOT, help="저장소 위치 (기본: 이 스킬이 있는 저장소)")
    ap.add_argument("--only", nargs="*", help="이 모듈만 실행")
    ap.add_argument("--skip-slow", action="store_true")
    ap.add_argument("--skip-tests", action="store_true")
    ap.add_argument("--keep-noise", action="store_true", help="타임스탬프만 바뀐 파일을 되돌리지 않음")
    args = ap.parse_args()
    sys.stdout.reconfigure(encoding="utf-8")
    root = args.root.resolve()

    failed = []
    names = [m for m, slow in MODULES if not (args.skip_slow and slow)]
    if args.only:
        unknown = set(args.only) - {m for m, _ in MODULES}
        if unknown:
            ap.error(f"없는 모듈: {sorted(unknown)}")
        names = args.only
    for name in names:
        ok, sec, out = run_module(root, name)
        print(f"[{'ok' if ok else 'FAIL'}] {name} ({sec:.0f}s)", flush=True)
        if not ok:
            failed.append(name)
            print(out[-2000:])
    if not args.only and not write_summary(root):
        failed.append("design_summary")

    passed, tests_ok = 0, True
    if not args.skip_tests:
        tests_ok, passed, line = run_tests(root)
        print(f"\npytest: {line}", flush=True)

    real, noise, new = classify_changes(root)
    if noise and not args.keep_noise:
        for start in range(0, len(noise), 50):
            subprocess.run(["git", "checkout", "--", *noise[start:start + 50]], cwd=root, check=True)
    print(f"\n실제 변경 {len(real)} · 새 파일 {len(new)} · "
          f"내용 같음(시각·순서만 변경) {len(noise)}{'' if args.keep_noise else ' (되돌림)'}")
    for path in real:
        print(f"  M {path}")
    for path in new:
        print(f"  ? {path}")

    warnings = doc_warnings(root, disappeared_numbers(root, real), passed)
    print(f"\n문서 점검 경고 {len(warnings)}건")
    for warning in warnings:
        print(f"  {warning}")

    if failed:
        print(f"\n실패한 모듈: {', '.join(failed)}")
    return 1 if failed or not tests_ok or warnings else 0


if __name__ == "__main__":
    sys.exit(main())
