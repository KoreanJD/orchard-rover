import json, math, sys
import orchard_isaac as OI
import numpy as np
from orchard_autonomy import lidar3d as L, sim as S
w = S.make_world(3, 20.0, seed=1)
out = {}
for name, kw in (("cross8", dict(slope_x=math.tan(math.radians(8)), bump=0.03, seed=1)), ("slope8", dict(slope_y=math.tan(math.radians(8)), bump=0.03, seed=1))):
    rig = OI.IsaacRig(w, L.Terrain(**kw), (-1.491, -0.65, math.pi / 2), 0.7)
    p0, *_ = rig.state(); rig.drive(0.25, 0.0); rig.step(5.0); p1, *_ = rig.state()
    out[name] = dict(roll0=round(math.degrees(p0.roll), 1), pitch0=round(math.degrees(p0.pitch), 1), roll5=round(math.degrees(p1.roll), 1),
                     pitch5=round(math.degrees(p1.pitch), 1), moved=round(math.hypot(p1.x - p0.x, p1.y - p0.y), 2), dx=round(p1.x - p0.x, 3))
    rig.px.detach_stage()
open(sys.argv[1], "w").write(json.dumps(out)); OI.app.close()
