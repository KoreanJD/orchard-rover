"""Isaac 스키드 조향 응답 민감도 (2026-11-24): 휠 감쇠·마찰·접지 모양·디퍼렌셜 미믹별 실제 ω / 지령 ω."""
import json, math, sys
from pathlib import Path
import orchard_isaac as OI  # noqa: E402
import numpy as np
from orchard_autonomy import lidar3d as L, sim as S

world = S.make_world(3, 20.0, seed=1)
world.trunks = np.zeros((0, 4))
rows = []
for kw in (dict(), dict(damping=20.0), dict(damping=2000.0), dict(wheel_mu=0.6), dict(sphere_wheels=True),
           dict(mimic=False), dict(sphere_wheels=True, damping=20.0)):
    rig = OI.IsaacRig(world, L.Terrain(), (2.0, 2.0, 0.0), 0.7, **kw)
    r = dict(cfg=kw)
    for v, w in ((0.3, 0.25), (0.0, 0.4), (0.25, 0.0)):
        rig.drive(v, w); rig.step(2.0)
        p0, *_ = rig.state(); rig.step(3.0); p1, wb, vb, wheel = rig.state()
        dy = (p1.yaw - p0.yaw + math.pi) % (2 * math.pi) - math.pi
        r[f"v{v}_w{w}"] = (round(math.hypot(p1.x - p0.x, p1.y - p0.y) / 3, 3), round(dy / 3, 3))
    rows.append(r)
    rig.px.detach_stage()
txt = json.dumps(rows)
Path(sys.argv[1]).write_text(txt); sys.stdout.write(txt + "\n"); sys.stdout.flush()
OI.app.close()
