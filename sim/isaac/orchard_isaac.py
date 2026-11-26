"""Isaac Sim 5.1 (PhysX) 다리: 자율 주행·제초 실행기를 물리 차체로 돌린다 (2026-11-24).

    D:/isaacsim/env/Scripts/python.exe sim/isaac/orchard_isaac.py --mount inv --slope 5 --bump 0.03 --out r.json

- 렌더러 없이 PhysX 만 올린다 (physics_only.kit). RTX 렌더러는 이 PC 드라이버 610.88 에서 시작 중 죽는다.
- 차체: 6 휠 로커-보기 (rocker_bogie_params: 휠 x 0.45 / 0 / −0.45, y ±0.529, 반경 0.125, 보기 피벗 x −0.225),
  디퍼렌셜 바는 미믹 조인트 (왼 로커 = − 오른 로커). 총 133.75 kg (drive_unit.gate_params), CG 높이 0.60 m.
  휠은 속도 구동 (토크 한도 80 N·m), 지령은 스키드 조향 v ± ω·B/2 (controllers.yaml wheel_separation 1.058).
- 지면: lidar3d.Terrain 높이 함수를 0.25 m 삼각망으로 (경사 + 굴곡). 마찰 μ (기본 0.7, 젖은 풀 0.4).
- 줄기: 고정 원기둥 (차체와 실제로 부딪힌다). 풀·사람은 라이다 점에만 (풀은 밟고 지나간다).
- 라이다는 lidar3d (같은 지면 함수·같은 원기둥) 로 물리 자세 (롤·숙임 포함) 에서 쏜다.
- 오도메트리: 휠 관절 속도 평균 × 반경 (미끄러짐이 그대로 오차), 자이로: 차체 각속도 z (차체 좌표) + 치우침 + 잡음.
- 예초 헤드 슬라이드·MCU 는 sim.Sim 과 같다 (물리 밖).
"""
from __future__ import annotations

import argparse
import json
import math
import os
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "ros" / "orchard_autonomy"))

from isaacsim import SimulationApp  # noqa: E402

app = SimulationApp({"headless": True}, experience=str(Path(__file__).with_name("physics_only.kit")))

import numpy as np  # noqa: E402
import omni.physics.tensors as T  # noqa: E402
import omni.physx  # noqa: E402
from pxr import Gf, PhysxSchema, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade, UsdUtils, Vt  # noqa: E402

from orchard_autonomy import lidar3d as L  # noqa: E402
from orchard_autonomy import sim as S  # noqa: E402
from orchard_autonomy.planner import plan_sector  # noqa: E402
from orchard_autonomy.sim3d import Sim3D, ground_pose  # noqa: E402

DT_PHYS = 1.0 / 200.0
WHEEL_R = 0.125
WHEEL_W = 0.10
Y_WHEEL = 0.529
B_CTRL = 1.058
M_TOTAL = 133.75
M_WHEEL, M_ROCKER, M_BOGIE = 4.0, 4.0, 3.0
T_WHEEL_MAX = 80.0
MOUNTS = {"up": L.UPRIGHT, "inv": L.INVERTED, "tilt": L.Mount(pitch=math.radians(25.0))}


def _xf(prim, pos, quat=None):
    x = UsdGeom.Xformable(prim)
    x.ClearXformOpOrder()
    x.AddTranslateOp().Set(Gf.Vec3d(*pos))
    if quat is not None:
        x.AddOrientOp().Set(Gf.Quatf(*quat))


def _mass(prim, m, inertia, com=(0, 0, 0)):
    ma = UsdPhysics.MassAPI.Apply(prim)
    ma.CreateMassAttr(m)
    ma.CreateDiagonalInertiaAttr(Gf.Vec3f(*inertia))
    ma.CreateCenterOfMassAttr(Gf.Vec3f(*com))


def _material(st, path, mu_s, mu_d):
    mat = UsdShade.Material.Define(st, path)
    pm = UsdPhysics.MaterialAPI.Apply(mat.GetPrim())
    pm.CreateStaticFrictionAttr(mu_s)
    pm.CreateDynamicFrictionAttr(mu_d)
    pm.CreateRestitutionAttr(0.0)
    return mat


def _bind(prim, mat):
    UsdShade.MaterialBindingAPI.Apply(prim).Bind(mat, UsdShade.Tokens.weakerThanDescendants, "physics")


def _revolute(st, path, b0, b1, p0, p1, lower=None, upper=None):
    j = UsdPhysics.RevoluteJoint.Define(st, path)
    j.CreateBody0Rel().SetTargets([b0])
    j.CreateBody1Rel().SetTargets([b1])
    j.CreateLocalPos0Attr(Gf.Vec3f(*p0))
    j.CreateLocalPos1Attr(Gf.Vec3f(*p1))
    j.CreateLocalRot0Attr(Gf.Quatf(1, 0, 0, 0))
    j.CreateLocalRot1Attr(Gf.Quatf(1, 0, 0, 0))
    j.CreateAxisAttr("Y")
    if lower is not None:
        j.CreateLowerLimitAttr(lower)
        j.CreateUpperLimitAttr(upper)
    return j


class IsaacRig:
    """장면 + 물리. pose (x, y, yaw) 에서 시작한다."""

    def __init__(self, world: S.World, terrain: L.Terrain, start, mu: float = 0.7, damping: float = 200.0,
                 wheel_mu: float = 0.9, mimic: bool = True, sphere_wheels: bool = False):
        self.damping, self.mimic, self.sphere_wheels = damping, mimic, sphere_wheels
        self.world, self.terrain = world, terrain
        st = Usd.Stage.CreateInMemory()
        self.st = st
        UsdGeom.SetStageUpAxis(st, UsdGeom.Tokens.z)
        UsdGeom.SetStageMetersPerUnit(st, 1.0)
        UsdPhysics.SetStageKilogramsPerUnit(st, 1.0)
        scene = UsdPhysics.Scene.Define(st, "/World/physics")
        scene.CreateGravityDirectionAttr(Gf.Vec3f(0, 0, -1))
        scene.CreateGravityMagnitudeAttr(9.81)
        ps = PhysxSchema.PhysxSceneAPI.Apply(scene.GetPrim())
        ps.CreateTimeStepsPerSecondAttr(int(1 / DT_PHYS))
        ps.CreateEnableCCDAttr(False)
        ground_mat = _material(st, "/World/mat_ground", mu + 0.1, mu)
        wheel_mat = _material(st, "/World/mat_wheel", wheel_mu + 0.1, wheel_mu)
        self._terrain_mesh(st, ground_mat)
        for i, (x, y, r, h) in enumerate(world.trunks):
            c = UsdGeom.Cylinder.Define(st, f"/World/trunks/t{i}")
            c.CreateRadiusAttr(float(r))
            c.CreateHeightAttr(float(h))
            c.CreateAxisAttr("Z")
            _xf(c.GetPrim(), (float(x), float(y), float(terrain.h(x, y)) + h / 2 - 0.1))
            UsdPhysics.CollisionAPI.Apply(c.GetPrim())
        self._robot(st, wheel_mat, start)
        self.sid = UsdUtils.StageCache.Get().Insert(st).ToLongInt()
        self.px = omni.physx.get_physx_simulation_interface()
        self.px.attach_stage(self.sid)
        self.t = 0.0
        self.step(DT_PHYS)
        self.view = T.create_simulation_view("numpy", self.sid)
        self.art = self.view.create_articulation_view("/World/robot/chassis")
        names = list(self.art.shared_metatype.dof_names)
        self.dof_names = names
        self.wheel_idx = np.array([i for i, n in enumerate(names) if n.startswith("w_")])
        self.wheel_left = np.array([names[i].endswith("_l") for i in self.wheel_idx])
        self.idx = np.arange(1, dtype=np.int32)
        self.settle(1.0)

    # ---- 장면 ----
    def _terrain_mesh(self, st, mat):
        gf = np.array(self.world.orchard.geofence())
        x0, y0 = gf.min(axis=0) - 4.0
        x1, y1 = gf.max(axis=0) + 4.0
        xs = np.arange(x0, x1 + 0.25, 0.25)
        ys = np.arange(y0, y1 + 0.25, 0.25)
        X, Y = np.meshgrid(xs, ys, indexing="ij")
        Z = self.terrain.h(X, Y)
        nx, ny = X.shape
        pts = np.c_[X.ravel(), Y.ravel(), Z.ravel()]
        idx = np.arange(nx * ny).reshape(nx, ny)
        a, b, c, d = idx[:-1, :-1].ravel(), idx[1:, :-1].ravel(), idx[1:, 1:].ravel(), idx[:-1, 1:].ravel()
        tris = np.c_[a, b, c, a, c, d].reshape(-1, 3)
        m = UsdGeom.Mesh.Define(st, "/World/ground")
        m.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(pts.astype(np.float32)))
        m.CreateFaceVertexCountsAttr(Vt.IntArray.FromNumpy(np.full(len(tris), 3, dtype=np.int32)))
        m.CreateFaceVertexIndicesAttr(Vt.IntArray.FromNumpy(tris.ravel().astype(np.int32)))
        UsdPhysics.CollisionAPI.Apply(m.GetPrim())
        UsdPhysics.MeshCollisionAPI.Apply(m.GetPrim()).CreateApproximationAttr("none")
        _bind(m.GetPrim(), mat)

    def _robot(self, st, wheel_mat, start):
        x, y, yaw = start
        # 지면 기울기에 맞춰 놓는다 (2026-11-25: 수평으로 놓으면 8° 가로 경사에서 오르막 휠이 파묻혀 밀려나며 뒤집혔다)
        g = ground_pose(self.terrain, x, y, yaw)
        z = g.z + 0.02
        self._R0 = L.rot_zyx(yaw, g.pitch, g.roll)
        self._o0 = np.array([x, y, z])
        self._q0 = _R_quat(self._R0)
        UsdGeom.Xform.Define(st, "/World/robot")
        ch = UsdGeom.Xform.Define(st, "/World/robot/chassis").GetPrim()
        _xf(ch, (x, y, z), self._q0)
        UsdPhysics.RigidBodyAPI.Apply(ch)
        UsdPhysics.ArticulationRootAPI.Apply(ch)
        pa = PhysxSchema.PhysxArticulationAPI.Apply(ch)
        pa.CreateEnabledSelfCollisionsAttr(False)
        pa.CreateSolverPositionIterationCountAttr(16)
        pa.CreateSolverVelocityIterationCountAttr(4)
        m_ch = M_TOTAL - 6 * M_WHEEL - 2 * M_ROCKER - 2 * M_BOGIE
        _mass(ch, m_ch, (m_ch / 12 * (1.0 + 0.25), m_ch / 12 * (1.69 + 0.25), m_ch / 12 * (1.69 + 1.0)), (0, 0, 0.70))
        box = UsdGeom.Cube.Define(st, "/World/robot/chassis/box")
        box.CreateSizeAttr(1.0)
        bx = UsdGeom.Xformable(box.GetPrim())
        bx.AddTranslateOp().Set(Gf.Vec3d(0, 0, 0.47))
        bx.AddScaleOp().Set(Gf.Vec3f(1.10, 0.80, 0.30))
        UsdPhysics.CollisionAPI.Apply(box.GetPrim())
        UsdPhysics.MassAPI.Apply(box.GetPrim()).CreateMassAttr(0.0)
        ch_path = ch.GetPath()
        joints = {}
        for side, sy in (("l", 1.0), ("r", -1.0)):
            # 로커: 피벗 (0, ±0.44, 0.30), 앞 휠 (0.45, ±0.529, 0.125), 보기 피벗 (−0.225, ±0.459, 0.22)
            rk = UsdGeom.Xform.Define(st, f"/World/robot/rocker_{side}").GetPrim()
            self._place_child(rk, start, z, (0.0, sy * 0.44, 0.30))
            UsdPhysics.RigidBodyAPI.Apply(rk)
            _mass(rk, M_ROCKER, (0.01, 0.15, 0.15))
            joints[side] = _revolute(st, f"/World/robot/j_rocker_{side}", ch_path, rk.GetPath(), (0.0, sy * 0.44, 0.30),
                                     (0, 0, 0), -25.0, 25.0)
            bg = UsdGeom.Xform.Define(st, f"/World/robot/bogie_{side}").GetPrim()
            self._place_child(bg, start, z, (-0.225, sy * 0.459, 0.22))
            UsdPhysics.RigidBodyAPI.Apply(bg)
            _mass(bg, M_BOGIE, (0.01, 0.06, 0.06))
            _revolute(st, f"/World/robot/j_bogie_{side}", rk.GetPath(), bg.GetPath(), (-0.225, sy * 0.019, -0.08),
                      (0, 0, 0), -30.0, 30.0)
            for name, parent, ppos, wpos in (("f", rk, (0.45, sy * 0.089, -0.175), (0.45, sy * Y_WHEEL, WHEEL_R)),
                                             ("m", bg, (0.225, sy * 0.07, -0.095), (0.0, sy * Y_WHEEL, WHEEL_R)),
                                             ("b", bg, (-0.225, sy * 0.07, -0.095), (-0.45, sy * Y_WHEEL, WHEEL_R))):
                wh = UsdGeom.Xform.Define(st, f"/World/robot/wheel_{name}_{side}")
                self._place_child(wh.GetPrim(), start, z, wpos)
                UsdPhysics.RigidBodyAPI.Apply(wh.GetPrim())
                _mass(wh.GetPrim(), M_WHEEL, (0.019, 0.031, 0.019))
                if self.sphere_wheels:      # 접지 한 점 (타이어 둥근 단면 근사)
                    col = UsdGeom.Sphere.Define(st, f"/World/robot/wheel_{name}_{side}/col")
                    col.CreateRadiusAttr(WHEEL_R)
                else:
                    col = UsdGeom.Cylinder.Define(st, f"/World/robot/wheel_{name}_{side}/col")
                    col.CreateRadiusAttr(WHEEL_R)
                    col.CreateHeightAttr(WHEEL_W)
                    col.CreateAxisAttr("Y")
                UsdPhysics.CollisionAPI.Apply(col.GetPrim())
                _bind(col.GetPrim(), wheel_mat)
                j = _revolute(st, f"/World/robot/w_{name}_{side}", parent.GetPath(), wh.GetPath(), ppos, (0, 0, 0))
                dr = UsdPhysics.DriveAPI.Apply(j.GetPrim(), "angular")
                dr.CreateTypeAttr("force")
                dr.CreateStiffnessAttr(0.0)
                dr.CreateDampingAttr(self.damping)   # N·m·s/° (200 ≈ 11,000 /rad): 속도 서보
                dr.CreateMaxForceAttr(T_WHEEL_MAX)
                dr.CreateTargetVelocityAttr(0.0)
        # 디퍼렌셜 바: 오른 로커 + 왼 로커 = 0
        if not self.mimic:
            return
        mj = PhysxSchema.PhysxMimicJointAPI.Apply(joints["r"].GetPrim(), UsdPhysics.Tokens.rotY)
        mj.CreateReferenceJointRel().SetTargets([joints["l"].GetPath()])
        mj.CreateReferenceJointAxisAttr(UsdPhysics.Tokens.rotY)
        mj.CreateGearingAttr(1.0)
        mj.CreateOffsetAttr(0.0)

    def _place_child(self, prim, start, z, local):
        w = self._o0 + self._R0 @ np.array(local, dtype=float)
        _xf(prim, tuple(float(a) for a in w), self._q0)

    # ---- 물리 ----
    def step(self, dt: float) -> None:
        n = max(1, int(round(dt / DT_PHYS)))
        for _ in range(n):
            self.px.simulate(DT_PHYS, self.t)
            self.px.fetch_results()
            self.t += DT_PHYS

    def settle(self, secs: float) -> None:
        self.drive(0.0, 0.0)
        self.step(secs)

    def drive(self, v: float, w: float) -> None:
        # 지령 0 이면 휠 위치를 잡는다 (모터 드라이버 속도 0 = 위치 유지). 감쇠만으로는 정지 중 1.5 mm/s 로 밀렸다
        park = abs(v) < 1e-4 and abs(w) < 1e-4
        if park != getattr(self, "_parked", None):
            n = len(self.dof_names)
            k = np.zeros((1, n), dtype=np.float32)
            if park:
                k[0, self.wheel_idx] = 5000.0                     # N·m/rad
                self.art.set_dof_position_targets(self.art.get_dof_positions().astype(np.float32), self.idx)
            self.art.set_dof_stiffnesses(k, self.idx)
            self._parked = park
        vl, vr = v - w * B_CTRL / 2, v + w * B_CTRL / 2
        tgt = np.zeros((1, len(self.dof_names)), dtype=np.float32)
        tgt[0, self.wheel_idx] = np.where(self.wheel_left, vl, vr) / WHEEL_R
        self.art.set_dof_velocity_targets(tgt, self.idx)

    def state(self):
        tf = self.art.get_root_transforms()[0]
        vel = self.art.get_root_velocities()[0]
        dv = self.art.get_dof_velocities()[0]
        q = tf[3:7]                                      # x, y, z, w
        R = _quat_R(q)
        yaw = math.atan2(R[1, 0], R[0, 0])
        pitch = -math.asin(max(-1.0, min(1.0, R[2, 0])))
        roll = math.atan2(R[2, 1], R[2, 2])
        w_body = R.T @ vel[3:6]
        v_body = R.T @ vel[0:3]
        wheel = dv[self.wheel_idx]
        return L.Pose6(float(tf[0]), float(tf[1]), float(tf[2]), roll, pitch, yaw), w_body, v_body, wheel


def _R_quat(R):
    """회전 행렬 → (w, x, y, z)."""
    w = math.sqrt(max(0.0, 1.0 + R[0, 0] + R[1, 1] + R[2, 2])) / 2.0
    x = math.copysign(math.sqrt(max(0.0, 1.0 + R[0, 0] - R[1, 1] - R[2, 2])) / 2.0, R[2, 1] - R[1, 2])
    y = math.copysign(math.sqrt(max(0.0, 1.0 - R[0, 0] + R[1, 1] - R[2, 2])) / 2.0, R[0, 2] - R[2, 0])
    z = math.copysign(math.sqrt(max(0.0, 1.0 - R[0, 0] - R[1, 1] + R[2, 2])) / 2.0, R[1, 0] - R[0, 1])
    return (w, x, y, z)


def _quat_R(q):
    x, y, z, w = (float(a) for a in q)
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


class IsaacSim(Sim3D):
    """sim3d.Sim3D 의 차체 운동·오도메트리를 PhysX 로 바꾼다."""

    def __init__(self, *a, mu: float = 0.7, **kw):
        super().__init__(*a, **kw)
        self.rig = IsaacRig(self.w, self.terrain, self.pose, mu)
        self._read()
        self._odo = (0.0, 0.0)
        self.slip_log, self.tilt_log = [], []

    def _read(self) -> None:
        p6, wb, vb, wheel = self.rig.state()
        self._p6, self._wb, self._vb, self._wheel = p6, wb, vb, wheel
        self.pose = (p6.x, p6.y, p6.yaw)

    def pose6(self) -> L.Pose6:
        return self._p6

    def _plant(self, dt: float) -> None:
        self.rig.drive(self.v, self.w_)
        self.rig.step(dt)
        self._read()
        v_wheel = float(np.mean(self._wheel)) * WHEEL_R
        self._odo = (v_wheel * dt, (float(self._wb[2]) + 0.002 + self.rng.normal(0, 0.003)) * dt)
        if abs(self.v) > 0.05:
            self.slip_log.append((self.v, v_wheel, float(self._vb[0]), float(self._vb[1])))
        self.tilt_log.append((self._p6.roll, self._p6.pitch))

    def _odometry(self, dt: float):
        return self._odo


def run(args) -> dict:
    world = S.make_world(args.rows, args.length, seed=args.seed)
    if args.person:
        row = world.orchard.rows[0]
        world.persons.append((row.south[0] + 1.49, row.south[1] + args.length * 0.5, 0.25, 0.0))
    plan = plan_sector(world.orchard, 0, args.rows)
    terr = L.Terrain(slope_y=math.tan(math.radians(args.slope)), slope_x=math.tan(math.radians(args.cross)),
                     bump=args.bump, seed=args.seed)
    t0 = time.time()
    sim = IsaacSim(world, plan, seed=args.seed, terrain=terr, mount=MOUNTS[args.mount], n_rays=args.rays, mu=args.mu)
    r = sim.run(t_max=args.tmax)
    sl = np.array(sim.slip_log) if sim.slip_log else np.zeros((0, 4))
    tl = np.degrees(np.array(sim.tilt_log)) if sim.tilt_log else np.zeros((0, 2))
    out = {
        "args": vars(args), "done": r.done, "sim_s": round(r.time_s, 1), "wall_s": round(time.time() - t0, 1),
        "plan_s": round(plan.time_h * 3600), "holds": r.holds, "stops": [s[1] for s in r.stops][:10],
        "lat_rms_cm": round(r.lat_rms * 100, 2) if r.lat_err else None,
        "lat_max_cm": round(max(map(abs, r.lat_err)) * 100, 1) if r.lat_err else None,
        "head_rms_cm": round(r.head_rms * 100, 2) if r.head_err else None,
        "min_head_clear_cm": round(r.min_head_clear * 100, 1), "min_body_clear_m": round(r.min_body_clear, 3),
        "min_person_gap_m": None if not world.persons else round(r.min_person_gap, 3),
        "coverage": {k: round(v, 3) for k, v in r.coverage.items()},
        "trunk_band_pts_median": int(np.median(sim.band_counts)) if sim.band_counts else 0,
        "wheel_vs_true_speed": None if not len(sl) else round(float(np.mean(sl[:, 2] / np.maximum(sl[:, 1], 1e-3))), 3),
        "lateral_slip_ms_p95": None if not len(sl) else round(float(np.percentile(np.abs(sl[:, 3]), 95)), 3),
        "max_roll_deg": round(float(np.abs(tl[:, 0]).max()), 1) if len(tl) else None,
        "max_pitch_deg": round(float(np.abs(tl[:, 1]).max()), 1) if len(tl) else None,
        "log_tail": r.log[-6:],
        "hold_log": [l.strip() for l in r.log if " HOLD " in l and "->" not in l][:40],
    }
    if args.path:
        Path(args.path).write_text(json.dumps([(round(a, 3), round(b, 3), round(c, 3), s) for a, b, c, s in r.path[::5]]))
    return out


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--rows", type=int, default=3)
    ap.add_argument("--length", type=float, default=20.0)
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--slope", type=float, default=0.0, help="열 방향 경사 (°)")
    ap.add_argument("--cross", type=float, default=0.0, help="가로 경사 (°)")
    ap.add_argument("--bump", type=float, default=0.0, help="굴곡 진폭 (m)")
    ap.add_argument("--mu", type=float, default=0.7)
    ap.add_argument("--mount", choices=sorted(MOUNTS), default="inv")
    ap.add_argument("--rays", type=int, default=10000)
    ap.add_argument("--person", action="store_true")
    ap.add_argument("--tmax", type=float, default=2500.0)
    ap.add_argument("--out", default="")
    ap.add_argument("--path", default="")
    args = ap.parse_args()
    try:
        res = run(args)
        txt = json.dumps(res, ensure_ascii=False, indent=1)
    except Exception as e:  # noqa: BLE001 - 결과 파일에 남기고 앱을 닫는다
        import traceback
        txt = json.dumps({"error": repr(e), "trace": traceback.format_exc()}, ensure_ascii=False, indent=1)
    if args.out:
        Path(args.out).write_text(txt, encoding="utf-8")
    sys.stdout.write(txt + "\n")
    sys.stdout.flush()
    app.close()


if __name__ == "__main__":
    main()
