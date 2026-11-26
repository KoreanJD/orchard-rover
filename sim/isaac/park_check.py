import json, math, sys
import orchard_isaac as OI
import numpy as np
from orchard_autonomy import lidar3d as L, sim as S
w = S.make_world(3, 20.0, seed=1); w.trunks = np.zeros((0, 4))
out = {}
for slope in (0.0, 8.0):
    rig = OI.IsaacRig(w, L.Terrain(slope_y=math.tan(math.radians(slope))), (2.0, 5.0, math.pi / 2), 0.7)
    rig.drive(0.25, 0.0); rig.step(4.0); rig.drive(0.0, 0.0); rig.step(1.0)
    p0, *_ = rig.state(); rig.step(60.0); p1, *_ = rig.state()
    out[slope] = dict(drift_mm_60s=round(1000 * math.hypot(p1.x - p0.x, p1.y - p0.y), 2), pitch_deg=round(math.degrees(p1.pitch), 2))
    rig.px.detach_stage()
open(sys.argv[1], "w").write(json.dumps(out)); OI.app.close()
