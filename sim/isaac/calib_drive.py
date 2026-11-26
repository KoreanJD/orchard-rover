"""Isaac 차체 응답 측정: 지령 (v, ω) 대비 실제 속도·각속도, 정지 중 밀림 (2026-11-24)."""
import json, math, sys
from pathlib import Path
sys.argv += []
import orchard_isaac as OI  # noqa: E402  (SimulationApp 시작)
import numpy as np
from orchard_autonomy import lidar3d as L, sim as S

out = {}
for mu in (0.7, 0.4):
    world = S.make_world(3, 20.0, seed=1)
    world.trunks = np.zeros((0, 4))
    terr = L.Terrain()
    rig = OI.IsaacRig(world, terr, (2.0, 2.0, 0.0), mu)
    res = []
    for v, w in ((0.25, 0.0), (0.0, 0.40), (0.0, 0.567), (0.30, 0.25), (0.30, -0.25), (0.0, 0.0)):
        p, *_ = rig.state()
        res.append(dict(z=round(p.z, 3)))
        rig.drive(v, w)
        rig.step(2.0)
        p0, *_ = rig.state()
        rig.step(3.0)
        p1, wb, vb, wheel = rig.state()
        dyaw = (p1.yaw - p0.yaw + math.pi) % (2 * math.pi) - math.pi
        dist = math.hypot(p1.x - p0.x, p1.y - p0.y)
        res.append(dict(v=v, w=w, v_true=round(dist / 3.0, 4), w_true=round(dyaw / 3.0, 4),
                        v_wheel=round(float(np.mean(wheel)) * OI.WHEEL_R, 4)))
    p0, *_ = rig.state(); rig.drive(0, 0); rig.step(30.0); p1, *_ = rig.state()
    res.append(dict(hold_drift_mm_30s=round(1000 * math.hypot(p1.x - p0.x, p1.y - p0.y), 2)))
    out[str(mu)] = res
txt = json.dumps(out, indent=1)
Path(sys.argv[1] if len(sys.argv) > 1 else "calib.json").write_text(txt)
sys.stdout.write(txt + "\n"); sys.stdout.flush()
OI.app.close()
