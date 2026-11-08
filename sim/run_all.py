"""하드웨어 없이 도는 시뮬레이션·계획 시험 일괄 실행 (WBS G5, G6). 화면 없이 돈다.

    PYTHONUTF8=1 .venv/Scripts/python.exe sim/run_all.py            # 빠른 것 (약 1분)
    PYTHONUTF8=1 .venv/Scripts/python.exe sim/run_all.py --cad      # URDF ↔ CAD 형상 대조 포함 (+약 40 s)

결과는 sim/results/*.txt 에 쓰고, 하나라도 실패하면 종료 코드 1 을 낸다. CI 에서는 tests/test_sim_*.py,
tests/test_plan_*.py 가 같은 함수를 pytest 로 부른다.
"""

from __future__ import annotations

import argparse
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from orchard_rover import plan_arm, plan_urdf_cad, sim_arm, sim_drive  # noqa: E402

RESULTS = ROOT / "sim" / "results"


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--cad", action="store_true", help="CAD 형상에서 관절 축을 뽑아 URDF 와 대조 (느림)")
    args = ap.parse_args(argv)
    RESULTS.mkdir(parents=True, exist_ok=True)
    ok = True
    t0 = time.time()

    txt, rows = plan_urdf_cad.report(with_cad=args.cad)
    (RESULTS / "urdf_cad_check.txt").write_text(txt + "\n", encoding="utf-8")
    ok &= all(r.ok for r in rows)
    print(txt, "\n")

    trs, stress = plan_arm.all_trajectories(), plan_arm.stress_trajectories()
    txt = plan_arm.report(trs, stress)
    (RESULTS / "plan_arm.txt").write_text(txt + "\n", encoding="utf-8")
    st, ss = plan_arm.evaluate(trs), plan_arm.evaluate(stress)
    ok &= st.planned == st.trajectories and st.forbidden_entries == 0 and st.constraint_entries == 0
    ok &= ss.planned == ss.trajectories and ss.forbidden_entries == 0
    print("\n".join(txt.splitlines()[:8]), "\n")

    for mod, name in ((sim_arm, "sim_arm.txt"), (sim_drive, "sim_drive.txt")):
        res = mod.run_all()
        txt = mod.report(res)
        (RESULTS / name).write_text(txt + "\n", encoding="utf-8")
        ok &= all(r.ok for r in res)
        print("\n".join(line for line in txt.splitlines() if not line.startswith("   ")), "\n")

    print(f"{'전체 통과' if ok else '실패 있음'} ({time.time() - t0:.0f} s), 결과: {RESULTS}")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
