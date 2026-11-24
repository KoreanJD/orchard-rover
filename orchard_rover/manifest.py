"""제작 버전 태그와 산출물 매니페스트 (WBS K1).

    python -m orchard_rover.manifest list                         # output/ 파일, 생성 코드, 해시 표
    python -m orchard_rover.manifest write --tag build/s1-r01     # output/MANIFEST.json 작성
    python -m orchard_rover.manifest verify                       # 매니페스트와 지금 output/ 대조
    python -m orchard_rover.manifest verify --tag build/s1-r01    # + git 태그가 매니페스트 커밋을 가리키는지

태그 규칙은 docs/build-versioning.md 1절이다. `build/s<단계 1~3>-r<회차 2자리>`, 예: build/s1-r01.

해시는 두 가지다.
- `sha256`: 파일 바이트 그대로.
- `content_sha256`: 다시 만들 때마다 바뀌는 부분을 뺀 값. STEP은 FILE_NAME 헤더(시각)를,
  DXF는 ENTITIES 구역만 본다 (`.claude/skills/orchard-regen/scripts/regen.py`의 NOISE와 같은 규칙).
  `verify`는 이 값으로 비교하므로 같은 코드로 다시 만든 STEP·DXF는 "같음"이다.

종료 코드: verify에서 차이가 있으면 1.
"""

from __future__ import annotations

import argparse
import datetime as _dt
import fnmatch
import hashlib
import json
import re
import subprocess
import sys
from dataclasses import dataclass
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
OUTPUT = "output"
MANIFEST_NAME = "MANIFEST.json"
SCHEMA = 1

TAG_RE = re.compile(r"^build/s(?P<stage>[1-3])-r(?P<rev>\d{2})$")

# .gitignore와 같은 제외 + 매니페스트 자신
EXCLUDE = ("*.FCBak", "*.tmp", "arm/frames/*", "_*.png", "*/_*.png", MANIFEST_NAME)

STEP_NOISE = re.compile(rb"^FILE_NAME\(.*?;\s*$", re.M | re.S)
DXF_ENTITIES = re.compile(rb"^\s*2\r?\nENTITIES\r?\n(.*?)^\s*0\r?\nENDSEC", re.M | re.S)


@dataclass(frozen=True)
class Rule:
    pattern: str      # output/ 기준 상대 경로 glob (fnmatch, '*'는 '/'도 넘는다)
    generator: str    # 생성 명령 또는 스크립트
    note: str = ""


LEGACY = "생성 코드 없음 (이전 커밋 산출물, 재생성 대상 아님)"

# 위에서부터 처음 맞는 규칙을 쓴다. 파일 단위 규칙을 디렉터리 규칙보다 먼저 둔다.
RULES: tuple[Rule, ...] = (
    Rule("weeder/*", "python -m orchard_rover.weeder"),
    Rule("calc_gate.md", ".claude/skills/orchard-calc-gate/scripts/calc_gate.py"),
    Rule("design_summary.txt", "python -m orchard_rover.rocker_bogie_params (regen.py write_summary)"),
    Rule("rocker_bogie_*", "python -m orchard_rover.rocker_bogie_cad --pose 12"),
    Rule("parts/*", "python -m orchard_rover.rocker_bogie_cad --pose 12"),
    Rule("shoulder/preview.png", LEGACY),
    Rule("shoulder/cycloid_internals.png", LEGACY),
    Rule("shoulder/*", "python -m orchard_rover.shoulder_joint"),
    Rule("elbow/*", "python -m orchard_rover.shoulder_joint", "elbow_params()"),
    Rule("arm/arm_*", "python -m orchard_rover.arm_assembly"),
    Rule("arm/wrist_*", "python -m orchard_rover.wrist_joint"),
    Rule("arm/workspace_*", "python -m orchard_rover.arm_workspace"),
    Rule("arm/pose_*", "python -m orchard_rover.arm_pose_render"),
    Rule("arm/cable_routing*", "python -m orchard_rover.cable_routing"),
    Rule("arm/motion_check*", "python -m orchard_rover.motion_check"),
    Rule("arm/transport_*", "python -m orchard_rover.transport_check"),
    Rule("arm/trajectory.gif", LEGACY),
    Rule("robot/enclosure_report.txt", "python -m orchard_rover.enclosure"),
    Rule("robot/warning_labels.*", "python -m orchard_rover.enclosure"),
    Rule("robot/*", "python -m orchard_rover.base_joint"),
    Rule("dxf/*", "python -m orchard_rover.plate_dxf"),
    Rule("urdf/*", "python -m orchard_rover.urdf_export", "2차 (팔) 기술 패키지"),
    Rule("urdf_phase1/*", "python -m orchard_rover.urdf_export", "1차 (구동체 + 예초 슬라이드) 기술 패키지"),
    Rule("drive_sim/*", "python -m orchard_rover.drive_sim"),
    Rule("fea/fea_whatif.json", "python -m orchard_rover.mass_whatif", "FEA 판 두께 what-if"),
    Rule("fea/*", "python -m orchard_rover.fea_cases"),
    Rule("drawings/*", "python -m orchard_rover.machining_drawings"),
    Rule("stage1/*", "python -m orchard_rover.stage1_bench"),
    Rule("tool/*", "python -m orchard_rover.tool_module"),
    Rule("freecad/*", ".claude/skills/orchard-regen/scripts/freecad_check.py"),
)
UNMAPPED = "미지정"


# ---------------------------------------------------------------- 태그

def parse_tag(tag: str) -> tuple[int, int]:
    """'build/s2-r03' → (2, 3). 규칙에 맞지 않으면 ValueError."""
    m = TAG_RE.match(tag)
    if not m:
        raise ValueError(f"태그 형식 아님: {tag!r} (예: build/s1-r01)")
    rev = int(m["rev"])
    if rev < 1:
        raise ValueError(f"회차는 01부터: {tag!r}")
    return int(m["stage"]), rev


def next_tag(existing: list[str], stage: int) -> str:
    """같은 단계의 기존 태그 다음 회차. 형식이 다른 태그는 무시한다."""
    if stage not in (1, 2, 3):
        raise ValueError("단계는 1~3")
    revs = []
    for t in existing:
        try:
            s, r = parse_tag(t)
        except ValueError:
            continue
        if s == stage:
            revs.append(r)
    return f"build/s{stage}-r{max(revs, default=0) + 1:02d}"


# ---------------------------------------------------------------- 파일과 해시

def _rel(path: Path, out_dir: Path) -> str:
    return path.relative_to(out_dir).as_posix()


def excluded(rel: str) -> bool:
    name = rel.rsplit("/", 1)[-1]
    return any(fnmatch.fnmatch(rel, p) or fnmatch.fnmatch(name, p) for p in EXCLUDE)


def generator_for(rel: str) -> Rule | None:
    for rule in RULES:
        if fnmatch.fnmatch(rel, rule.pattern):
            return rule
    return None


def content_bytes(path: Path) -> bytes:
    """비교용 내용. STEP은 FILE_NAME 헤더를 빼고, DXF는 ENTITIES 구역만."""
    data = path.read_bytes()
    suffix = path.suffix.lower()
    if suffix in (".step", ".stp"):
        return STEP_NOISE.sub(b"", data)
    if suffix == ".dxf":
        m = DXF_ENTITIES.search(data)
        return m.group(1) if m else data
    return data


def _sha(data: bytes) -> str:
    return hashlib.sha256(data).hexdigest()


def list_artifacts(out_dir: Path) -> list[dict]:
    rows = []
    for p in sorted(out_dir.rglob("*")):
        if not p.is_file():
            continue
        rel = _rel(p, out_dir)
        if excluded(rel):
            continue
        rule = generator_for(rel)
        rows.append({
            "path": rel,
            "bytes": p.stat().st_size,
            "sha256": _sha(p.read_bytes()),
            "content_sha256": _sha(content_bytes(p)),
            "generator": rule.generator if rule else UNMAPPED,
        })
    return rows


# ---------------------------------------------------------------- git

def _git(root: Path, *args: str) -> str | None:
    try:
        proc = subprocess.run(["git", *args], cwd=root, capture_output=True, text=True,
                              encoding="utf-8", errors="replace", timeout=30)
    except (OSError, subprocess.SubprocessError):
        return None
    return proc.stdout.strip() if proc.returncode == 0 else None


def git_state(root: Path) -> dict:
    commit = _git(root, "rev-parse", "HEAD")
    status = _git(root, "status", "--porcelain")
    return {
        "commit": commit,
        "branch": _git(root, "rev-parse", "--abbrev-ref", "HEAD"),
        "dirty": None if status is None else bool(status),
    }


def tag_commit(root: Path, tag: str) -> str | None:
    return _git(root, "rev-list", "-n", "1", tag)


# ---------------------------------------------------------------- 매니페스트

def build_manifest(root: Path = REPO, tag: str | None = None, now: str | None = None) -> dict:
    if tag is not None:
        parse_tag(tag)
    out_dir = root / OUTPUT
    files = list_artifacts(out_dir)
    return {
        "schema": SCHEMA,
        "tag": tag,
        "created": now or _dt.datetime.now().astimezone().isoformat(timespec="seconds"),
        "git": git_state(root),
        "count": len(files),
        "bytes": sum(f["bytes"] for f in files),
        "files": files,
    }


def write_manifest(manifest: dict, path: Path) -> Path:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(manifest, ensure_ascii=False, indent=1) + "\n", encoding="utf-8", newline="\n")
    return path


def load_manifest(path: Path) -> dict:
    data = json.loads(path.read_text(encoding="utf-8"))
    if data.get("schema") != SCHEMA:
        raise ValueError(f"매니페스트 schema {data.get('schema')} != {SCHEMA}")
    return data


def compare(manifest: dict, current: list[dict]) -> dict[str, list[str]]:
    """{'missing': [...], 'changed': [...], 'extra': [...]} (content_sha256 기준)."""
    old = {f["path"]: f for f in manifest["files"]}
    new = {f["path"]: f for f in current}
    return {
        "missing": sorted(set(old) - set(new)),
        "changed": sorted(p for p in set(old) & set(new) if old[p]["content_sha256"] != new[p]["content_sha256"]),
        "extra": sorted(set(new) - set(old)),
    }


def verify(root: Path = REPO, manifest_path: Path | None = None, tag: str | None = None) -> list[str]:
    """문제 목록. 빈 목록이면 합격 (K1 `자동`)."""
    manifest_path = manifest_path or root / OUTPUT / MANIFEST_NAME
    m = load_manifest(manifest_path)
    problems: list[str] = []
    diff = compare(m, list_artifacts(root / OUTPUT))
    for kind, paths in diff.items():
        problems += [f"{kind}: {p}" for p in paths]
    unmapped = [f["path"] for f in m["files"] if f["generator"] == UNMAPPED]
    problems += [f"unmapped: {p}" for p in unmapped]
    if m["git"].get("dirty"):
        problems.append("manifest: 커밋되지 않은 변경이 있는 작업 트리에서 만들었다")
    if tag is not None:
        if m.get("tag") != tag:
            problems.append(f"tag: 매니페스트 태그 {m.get('tag')!r} != {tag!r}")
        target = tag_commit(root, tag)
        if target is None:
            problems.append(f"tag: git 태그 {tag} 없음")
        elif target != m["git"].get("commit"):
            problems.append(f"tag: {tag} → {target[:10]}, 매니페스트 커밋 {str(m['git'].get('commit'))[:10]}")
    return problems


# ---------------------------------------------------------------- CLI

def _cmd_list(root: Path) -> int:
    rows = list_artifacts(root / OUTPUT)
    by_gen: dict[str, int] = {}
    for r in rows:
        by_gen[r["generator"]] = by_gen.get(r["generator"], 0) + 1
        print(f"{r['content_sha256'][:12]}  {r['bytes']:>10}  {r['path']}")
    print(f"\n파일 {len(rows)}개, {sum(r['bytes'] for r in rows) / 1e6:.1f} MB")
    for g, n in sorted(by_gen.items(), key=lambda x: -x[1]):
        print(f"{n:4d}  {g}")
    return 1 if UNMAPPED in by_gen else 0


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--root", type=Path, default=REPO)
    sub = ap.add_subparsers(dest="cmd", required=True)
    sub.add_parser("list")
    w = sub.add_parser("write")
    w.add_argument("--tag", default=None)
    w.add_argument("--out", type=Path, default=None)
    v = sub.add_parser("verify")
    v.add_argument("--manifest", type=Path, default=None)
    v.add_argument("--tag", default=None)
    n = sub.add_parser("next-tag")
    n.add_argument("stage", type=int)
    a = ap.parse_args(argv)
    root = a.root.resolve()

    if a.cmd == "list":
        return _cmd_list(root)
    if a.cmd == "write":
        m = build_manifest(root, a.tag)
        path = write_manifest(m, a.out or root / OUTPUT / MANIFEST_NAME)
        print(f"{path}: 파일 {m['count']}개, 커밋 {m['git']['commit']}, dirty {m['git']['dirty']}, 태그 {m['tag']}")
        return 0
    if a.cmd == "verify":
        problems = verify(root, a.manifest, a.tag)
        for p in problems:
            print(p)
        print("일치" if not problems else f"불일치 {len(problems)}건")
        return 1 if problems else 0
    if a.cmd == "next-tag":
        print(next_tag((_git(root, "tag", "--list", "build/*") or "").split(), a.stage))
        return 0
    return 2


if __name__ == "__main__":
    sys.exit(main())
