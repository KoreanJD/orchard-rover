"""STEP 조립품을 FreeCAD로 가져와 .FCStd로 저장하고 솔리드 쌍의 간섭 부피를 보고한다.

일반 파이썬으로 실행하면 freecadcmd를 띄워 이 파일을 다시 실행한다. 종료 코드: 간섭 없음 0, 간섭 있음 1, 실행 실패 2.
"""

from __future__ import annotations

import json
import os
import sys

JOB_ENV = "ORCHARD_FREECAD_JOB"
DEFAULT_CMD = r"C:\Users\cowal\AppData\Local\Programs\FreeCAD 1.1\bin\freecadcmd.exe"
# (원본 STEP, 저장할 .FCStd). 저장소 루트 기준
ASSEMBLIES = [
    ("output/robot/orchard_robot_full.step", "output/freecad/orchard_robot_full.FCStd"),
    ("output/rocker_bogie_assembly.step", "output/freecad/rocker_bogie_assembly.FCStd"),
    ("output/shoulder/shoulder_assembly.step", "output/freecad/shoulder_assembly.FCStd"),
]
MIN_VOLUME_MM3 = 1.0   # 이보다 작은 겹침은 불리언 수치 오차로 본다


def leaf_solids(doc) -> list[tuple[str, object]]:
    """문서의 말단 형상을 전역 좌표 솔리드로 편다. (이름, 솔리드)."""
    solids = []
    for obj in doc.Objects:
        if not obj.isDerivedFrom("Part::Feature") or not obj.Shape.Solids:
            continue
        shape = obj.Shape.copy()
        shape.Placement = obj.getGlobalPlacement()
        many = len(shape.Solids) > 1
        for index, solid in enumerate(shape.Solids):
            solids.append((f"{obj.Label}#{index}" if many else obj.Label, solid))
    return solids


def interferences(solids: list, min_volume: float) -> tuple[list[dict], list[dict]]:
    """범위가 겹치는 쌍만 불리언 계산한다. (간섭 목록, 계산 실패 목록)."""
    hits, errors = [], []
    for i, (name_a, a) in enumerate(solids):
        for name_b, b in solids[i + 1:]:
            if not a.BoundBox.intersect(b.BoundBox):
                continue
            try:
                volume = a.common(b).Volume
            except Exception as exc:  # 불리언 실패를 "간섭 없음"으로 세면 안 된다
                errors.append({"a": name_a, "b": name_b, "error": str(exc)})
                continue
            if volume > min_volume:
                hits.append({"a": name_a, "b": name_b, "volume_mm3": round(volume, 1)})
    return sorted(hits, key=lambda h: -h["volume_mm3"]), errors


def run_job(job: dict) -> None:
    """freecadcmd 안에서 실행된다."""
    import FreeCAD
    import Import

    results = []
    for step, fcstd in job["assemblies"]:
        doc = FreeCAD.newDocument("check")
        Import.insert(step, doc.Name)
        doc.recompute()
        solids = leaf_solids(doc)
        hits, errors = interferences(solids, job["min_volume"])
        if fcstd:
            os.makedirs(os.path.dirname(fcstd), exist_ok=True)
            doc.saveAs(fcstd)
        results.append({"step": step, "fcstd": fcstd, "solids": len(solids), "hits": hits, "errors": errors})
        FreeCAD.closeDocument(doc.Name)
    with open(job["result"], "w", encoding="utf-8") as handle:
        json.dump(results, handle, ensure_ascii=False)


def main() -> int:
    import argparse
    import subprocess
    import tempfile
    from pathlib import Path

    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--root", type=Path, default=Path(__file__).resolve().parents[4])
    ap.add_argument("--step", type=Path, help="이 STEP 하나만 검사 (.FCStd 저장 안 함)")
    ap.add_argument("--no-save", action="store_true", help=".FCStd를 저장하지 않음")
    ap.add_argument("--min-volume", type=float, default=MIN_VOLUME_MM3)
    ap.add_argument("--timeout", type=int, default=3000, help="초")
    args = ap.parse_args()
    sys.stdout.reconfigure(encoding="utf-8")

    cmd = os.environ.get("FREECADCMD", DEFAULT_CMD)
    if args.step:
        assemblies = [(str(args.step.resolve()), None)]
    else:
        assemblies = [(str(args.root / s), None if args.no_save else str(args.root / f)) for s, f in ASSEMBLIES]
    for step, _ in assemblies:
        if not Path(step).exists():
            print(f"STEP 없음: {step}")
            return 2

    with tempfile.TemporaryDirectory() as tmp:
        result = Path(tmp) / "result.json"
        job = {"assemblies": assemblies, "result": str(result), "min_volume": args.min_volume}
        env = dict(os.environ, **{JOB_ENV: json.dumps(job)})
        proc = subprocess.run([cmd, str(Path(__file__).resolve())], env=env, stdin=subprocess.DEVNULL,
                              capture_output=True, text=True, encoding="utf-8", errors="replace",
                              timeout=args.timeout)
        if not result.exists():
            print(f"FreeCAD 실행 실패 (코드 {proc.returncode})\n{proc.stdout[-2000:]}\n{proc.stderr[-2000:]}")
            return 2
        results = json.loads(result.read_text(encoding="utf-8"))

    status = 0
    for item in results:
        print(f"{Path(item['step']).name}: 솔리드 {item['solids']}, 간섭 {len(item['hits'])}, "
              f"계산 실패 {len(item['errors'])}" + (f" -> {item['fcstd']}" if item["fcstd"] else ""))
        for hit in item["hits"]:
            print(f"  {hit['volume_mm3']:>10.1f} mm3  {hit['a']} / {hit['b']}")
        for error in item["errors"]:
            print(f"  계산 실패: {error['a']} / {error['b']}: {error['error']}")
        if item["solids"] == 0 or item["errors"]:
            status = 2
        elif item["hits"] and status == 0:
            status = 1
    return status


if JOB_ENV in os.environ:
    run_job(json.loads(os.environ[JOB_ENV]))
    sys.stdout.flush()
    os._exit(0)   # freecadcmd가 대화형 콘솔로 넘어가지 않게 한다
elif __name__ == "__main__":
    sys.exit(main())
