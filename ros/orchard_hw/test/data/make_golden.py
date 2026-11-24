"""C++ 코덱·금지 구역 시험용 기준 벡터를 만든다 (DBC + cantools, motion_check.keep_out).

    PYTHONUTF8=1 .venv/Scripts/python.exe ros/orchard_hw/test/data/make_golden.py

golden_frames.csv: 종류, 값 v1..v8, 기대 프레임 (ID, 확장, DLC, 데이터 hex). 프레임은 cantools 가
hardware/can/orchard_sbc.dbc (SBC ↔ MCU 링크, MCU FDCAN3) 로 인코딩하고 E2E CRC 를 넣은 것이다
(orchard_rover.can_bus.e2e_crc = firmware orc_e2e_crc). 단위 변환 행 (twist, cdeg) 은 정의식이다.
SBC 는 관절·휠 드라이버 프레임을 만들지 않는다 (MKS·J2 CANopen·VESC 는 MCU 게이트웨이 몫, firmware/tests 가 확인).
keep_out_vectors.csv: 관절각 6 개 (deg), 기대 마스크 (1 KF, 2 KR; 툴 포함 mask, 팔만 mask_arm).
tests/test_ros_golden.py 가 파일이 지금 DBC·코드와 같은지 확인한다 (DBC 가 바뀌면 다시 만들 것).
"""

from __future__ import annotations

import csv
import io
import math
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[3]
sys.path.insert(0, str(ROOT))

NV = 8
HEADER = ["kind", *[f"v{i}" for i in range(1, NV + 1)], "id", "ext", "dlc", "hex"]


def _row(kind, vals, fid=0, ext=0, data=b""):
    vals = list(vals) + [0] * (NV - len(vals))
    return [kind, *[repr(v) if isinstance(v, float) else str(v) for v in vals], f"{fid:#x}", str(int(ext)),
            str(len(data)), data.hex()]


def frame_rows():
    from orchard_rover.can_bus import e2e_crc, load_sbc_database

    db = load_sbc_database()

    def enc(name, sig, crc=True):
        m = db.get_message_by_name(name)
        full = {s.name: 0 for s in m.signals}
        full.update(sig)
        data = bytearray(m.encode(full, strict=True))
        if crc:
            data[-1] = e2e_crc(m.frame_id, bytes(data[:-1]))
        return m.frame_id, bytes(data)

    rows = []
    # ---- SBC → MCU (C++ 인코더가 같은 바이트를 만들어야 함) ----
    for cnt, st, fl in ((0, 0, 0), (17, 4, 1), (255, 255, 255)):
        fid, d = enc("SBC_HEARTBEAT", {"counter": cnt, "sbc_state": st, "sbc_flags": fl})
        rows.append(_row("sbc_hb", (cnt, st, fl), fid, 0, d))
    for cnt, req, dm, th, v, w, age in ((0, 0, 0, 0, 0.0, 0.0, 255), (5, 3, 1, 0, 0.625, 0.0, 12),
                                        (200, 4, 1, 1, -0.731, 0.25, 0), (9, 9, 0, 0, 1.0, -0.3, 59),
                                        (1, 7, 1, 0, -32.768, 32.767, 40)):
        fid, d = enc("SBC_OP_DRIVE", {"counter": cnt, "request": req, "deadman": dm, "tool_hold": th, "v": v, "w": w,
                                      "op_age": age})
        rows.append(_row("op_drive", (cnt, req, dm, th, v, w, age), fid, 0, d))
    for half, cnt, t in ((0, 1, (180.0, 60.0, -120.0)), (1, 2, (0.0, 60.0, 0.0)), (0, 99, (-179.99, 89.5, 0.01)),
                         (1, 255, (327.67, -327.68, -110.0))):
        names = ("j1_target", "j2_target", "j3_target") if half == 0 else ("j4_target", "j5_target", "j6_target")
        fid, d = enc("SBC_OP_ARM_A" if half == 0 else "SBC_OP_ARM_B", {"counter": cnt, **dict(zip(names, t))})
        rows.append(_row("op_arm", (half, cnt, *t), fid, 0, d))
    # 1차 예초 장치 지령 (2026-11-19)
    for cnt, tgt, rpm in ((0, 450, 0), (7, 900, 4000), (255, 595, 5000), (3, 1000, 0)):
        fid, d = enc("SBC_OP_WEED", {"counter": cnt, "slide_target": tgt, "head_rpm": rpm})
        rows.append(_row("op_weed", (cnt, tgt, rpm), fid, 0, d))
    for ring, frm, cnt in ((0, 0, 32), (1, 4660, 255)):
        fid, d = enc("SBC_LOG_REQ", {"ring": ring, "from_seq": frm, "count": cnt}, crc=False)
        rows.append(_row("log_req", (ring, frm, cnt), fid, 0, d))
    # ---- MCU → SBC (C++ 디코더가 값을 읽고, 모의 MCU 인코더가 같은 바이트를 만들어야 함) ----
    flag_names = ("op_link_ok", "comm_ok", "estop_chain_ok", "tilt_warn", "deploy_forbidden", "main_power_on",
                  "stop_complete", "log_overflow")
    flag2_names = ("arm_rail_ok", "arm_dcdc_en")
    for cnt, state, cause, det, flags, lamp, tilt, flags2 in ((17, 6, 4, 3, 0x42, 4, 12.3, 0),
                                                              (0, 1, 2, 0, 0x27, 1, 0.0, 3),
                                                              (255, 7, 35, 0, 0xFF, 5, 25.5, 2)):
        sig = {"counter": cnt, "state": state, "cause": cause, "cause_detail": det, "lamp": lamp, "tilt": tilt}
        sig.update({n: (flags >> i) & 1 for i, n in enumerate(flag_names)})
        sig.update({n: (flags2 >> i) & 1 for i, n in enumerate(flag2_names)})
        fid, d = enc("MCU_STATUS", sig)
        rows.append(_row("mcu_status", (cnt, state, cause, det, flags, lamp, tilt, flags2), fid, 0, d))
    for vb, ib, tm, vk in ((37.12, -5.6, 48, 36.98), (0.0, 120.5, -12, 0.0)):
        fid, d = enc("MCU_SNAPSHOT", {"v_bus": vb, "i_bus": ib, "temp_max": tm, "v_after_k1": vk})
        rows.append(_row("mcu_snapshot", (vb, ib, tm, vk), fid, 0, d))
    for half, cnt, p in ((0, 77, (-179.99, 89.5, 0.12)), (1, 3, (0.0, 60.0, -0.01)), (0, 0, (180.0, 60.0, -120.0))):
        names = ("j1_pos", "j2_pos", "j3_pos") if half == 0 else ("j4_pos", "j5_pos", "j6_pos")
        fid, d = enc("MCU_JOINT_A" if half == 0 else "MCU_JOINT_B", {"counter": cnt, **dict(zip(names, p))})
        rows.append(_row("mcu_joint", (half, cnt, *p), fid, 0, d))
    for half, cnt, v in ((0, 5, (4.0, 4.0, 4.0)), (1, 250, (4.0, -1.27, 32.767)), (0, 1, (-32.768, 0.0, 0.001))):
        names = ("fl_vel", "ml_vel", "rl_vel") if half == 0 else ("fr_vel", "mr_vel", "rr_vel")
        fid, d = enc("MCU_WHEEL_A" if half == 0 else "MCU_WHEEL_B", {"counter": cnt, **dict(zip(names, v))})
        rows.append(_row("mcu_wheel", (half, cnt, *v), fid, 0, d))
    for vals in ((250, 8, 33, 5, 63, 21, -7, 200), (0, 0, 0, 0, 0, 0, 30, 0), (1, 63, 63, 6, 1, 32, 127, 255)):
        keys = ("counter", "joint_stale", "wheel_stale", "hot_wheel", "joint_fault", "wheel_fault", "temp_fet_max",
                "arm_rejects")
        fid, d = enc("MCU_DRIVER", dict(zip(keys, vals)))
        rows.append(_row("mcu_driver", vals, fid, 0, d))
    wflags = ("homed", "home_sw", "feeler", "swing", "head_run", "head_turning", "slide_stale", "head_stale")
    for cnt, mode, st, flags, pos, rpm in ((12, 2, 4, 0x15, 595, 4000), (0, 1, 0, 0x02, 450, 0),
                                          (255, 2, 3, 0xFF, -1, -4000), (9, 0, 1, 0xC0, 32767, -32768)):
        sig = {"counter": cnt, "mode": mode, "slide_state": st, "slide_pos": pos, "head_rpm": rpm}
        sig.update({n: (flags >> i) & 1 for i, n in enumerate(wflags)})
        fid, d = enc("MCU_WEEDER", sig)
        rows.append(_row("mcu_weeder", (cnt, mode, st, flags, pos, rpm), fid, 0, d))
    for seq, t_ms, state, cause in ((513, 123456789, 7, 14), (0, 0, 0, 1)):
        fid, d = enc("MCU_LOG_A", {"seq": seq, "t_ms": t_ms, "state": state, "cause": cause}, crc=False)
        rows.append(_row("mcu_log_a", (seq, t_ms, state, cause), fid, 0, d))
    for seq, kind, boot, det, temp, vb, ib in ((513, 2, 3, 9, -12, 37.0, -34.5), (0, 0, 15, 0, 30, 51.0, 0.0)):
        fid, d = enc("MCU_LOG_B", {"seq": seq, "kind": kind, "boot": boot, "detail": det, "temp": temp, "v_bus": vb,
                                   "i_bus": ib}, crc=False)
        rows.append(_row("mcu_log_b", (seq, kind, boot, det, temp, vb, ib), fid, 0, d))
    # ---- 단위 정의식 ----
    # 스키드 조향: v = r (ωl + ωr)/2, w = r (ωr − ωl)/track  (MCU 역변환: 왼쪽 = v − w·track/2)
    for wl, wr, r, track in ((5.0, 5.0, 0.125, 1.058), (-1.27, 1.27, 0.125, 1.058), (2.0, 6.0, 0.125, 1.058),
                             (0.0, 0.0, 0.125, 1.058)):
        rows.append(_row("twist", (wl, wr, r, track, r * (wl + wr) / 2, r * (wr - wl) / track)))
    # 관절각 rad → 0.01° (반올림), ROS 부호 그대로
    for deg in (180.0, -120.0, 0.004, -0.006, 89.995, 400.0):
        cdeg = max(-32768, min(32767, round(deg * 100)))
        rows.append(_row("cdeg", (math.radians(deg), cdeg)))
    return rows


def keep_out_rows(n: int = 400, seed: int = 7):
    import numpy as np

    from orchard_rover.motion_check import keep_out

    rng = np.random.default_rng(seed)
    lo = np.array([-180, -20, -120, -180, -110, -180], float)
    hi = np.array([180, 90, 120, 180, 110, 180], float)
    qs = [rng.uniform(lo, hi) for _ in range(n)]
    # 경계 근처를 더 촘촘히: 앞쪽 전완 앙각 −90° 부근 (KF), 뒤쪽 낮은 손목 (KR)
    qs += [rng.uniform([-95, -20, -120, -180, -110, -180], [95, 40, -50, 180, 110, 180]) for _ in range(100)]
    for _ in range(100):
        q = rng.uniform([85, -20, -120, -180, -110, -180], [180, 60, 0, 180, 110, 180])
        q[0] *= rng.choice([-1.0, 1.0])
        qs.append(q)
    # 툴 구역 (차체 상자·J1 탑 상자) 경계 부근: 팔은 허용인데 툴이 걸리는 자세를 넓게
    qs += [rng.uniform([-180, -20, -120, -180, -110, -180], [180, 90, 120, 180, 110, 180]) for _ in range(300)]
    qs += [rng.uniform([-60, -20, -120, -180, -110, -180], [60, 30, 60, 180, 110, 180]) for _ in range(150)]
    qs += [np.array(q, float) for q in ([90, 0, -90, 0, 0, 0], [90.0001, 0, -90, 0, 0, 0], [0, 0, -89.999, 0, 0, 0],
                                         [180, 60, -120, 0, 60, 0], [180, 45, -120, 0, 0, 0], [180, 0, 0, 0, 0, 0],
                                         [-135, 30, -65, 0, 0, 0], [180, 40, -120, 0, -90, 0])]
    rows = []
    for q in qs:
        d = dict(zip(("J1", "J2", "J3", "J4", "J5", "J6"), map(float, q)))
        ko = keep_out(d)
        mask = (1 if "KF" in ko else 0) | (2 if "KR" in ko else 0)
        ka = keep_out(d, tool=False)
        mask_arm = (1 if "KF" in ka else 0) | (2 if "KR" in ka else 0)
        rows.append([repr(float(v)) for v in q] + [str(mask), str(mask_arm)])
    return rows


def render() -> dict:
    out = {}
    buf = io.StringIO()
    w = csv.writer(buf, lineterminator="\n")
    w.writerow(HEADER)
    w.writerows(frame_rows())
    out["golden_frames.csv"] = buf.getvalue()
    buf = io.StringIO()
    w = csv.writer(buf, lineterminator="\n")
    w.writerow(["q1", "q2", "q3", "q4", "q5", "q6", "mask", "mask_arm"])
    w.writerows(keep_out_rows())
    out["keep_out_vectors.csv"] = buf.getvalue()
    return out


if __name__ == "__main__":
    for name, text in render().items():
        (HERE / name).write_text(text, encoding="utf-8", newline="\n")
        print(name, text.count("\n") - 1, "rows")
