"""
핀 변위 히트맵 → 파지 각도 추정 (학습 모델). grasp_estimator.py(해석식)의 보완.

대상: 잉곳 판 210 × 297 × 1 mm (config/ingot.yaml). 판을 여러 각도로 잡은 합성 데이터로 학습하고
잡았을 때 각도를 낸다. 입력은 관측만 쓴다 (핀 변위 50 개 + jaw 이동량 2 개). 판 GT pose 는 받지 않는다.

출력 (그리퍼 S 프레임, grasp_geometry.offset_T 규약):
  rx  판 면 안 회전 = 가장자리 각도 (히트맵에서 접촉 경계선이 기울어진 각도)   ← 해석식이 관측 불가로 둔 성분
  ry, rz  판 법선 기울기 (핀 깊이 기울기)
  dz  삽입 깊이 오차,  dx  jaw 사이 치우침

추론은 numpy 만 쓴다 (Isaac Sim python / furnace venv 어디서나 동작). 학습은 train_grasp_angle.py (scikit-learn).
이 모듈의 합성 관측은 grasp_geometry.pin_displacements 와 같은 "접촉 깊이 기하 모델" 이며 PhysX 핀과 다르다.
"""

from __future__ import annotations

import json
import os

import numpy as np

from grasp_geometry import PIN_HALF, PIN_Y, PIN_YZ, PIN_Z, plate_in_S

CONTACT_EPS = 2e-4                       # grasp_estimator 와 같은 접촉 문턱 [m]
TARGETS = ("rx_deg", "ry_deg", "rz_deg", "dz_mm", "dx_mm")
DEFAULT_MODEL = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "models", "grasp_angle_ingot.npz")


# ── 관측 모델 (jaw 이동량을 직접 받는 pin_displacements) ──────────────────────────────
def pin_displacements_shift(T_SP, plate_size, shift_p, shift_n, stroke=0.012):
    """grasp_geometry.pin_displacements 와 같은 규칙. 다만 jaw 이동량(shift_p, shift_n)을 직접 받는다.
    얇은 판(1 mm)은 opening=0 (핀 끝 간격 2 mm) 으로는 닿지 않으므로 jaw 가 더 닫힌 상태(shift < t/2)를 표현해야 한다.
    반환 dp(25), dn(25) [m]."""
    L, W, t = plate_size
    R, p = T_SP[:3, :3], T_SP[:3, 3]
    n = R[:, 0]
    dp, dn = np.zeros(25), np.zeros(25)
    if abs(n[0]) < 1e-6:
        return dp, dn
    y, z = PIN_YZ[:, 0], PIN_YZ[:, 1]
    for sign, s, out in ((+1, shift_p, dp), (-1, shift_n, dn)):
        c = p + sign * (t / 2) * n * np.sign(n[0])
        x_face = c[0] - (n[1] * (y - c[1]) + n[2] * (z - c[2])) / n[0]
        q = (np.c_[x_face, y, z] - p) @ R                       # 판 프레임 좌표
        inside = (np.abs(q[:, 1]) <= L / 2 + PIN_HALF) & (np.abs(q[:, 2]) <= W / 2 + PIN_HALF)
        depth = sign * x_face - s
        ok = inside & (depth > 0)
        out[ok] = np.minimum(depth[ok], stroke)
    return dp, dn


# ── 특징 ───────────────────────────────────────────────────────────────────────
def features(dp, dn, shift_p, shift_n):
    """(…,25),(…,25),(…),(…) [m] → (…,102): 깊이 50 [mm] + 접촉 여부 50 + jaw 이동량 2 [mm]."""
    dp, dn = np.asarray(dp, float), np.asarray(dn, float)
    sp = np.broadcast_to(np.asarray(shift_p, float), dp.shape[:-1])[..., None]
    sn = np.broadcast_to(np.asarray(shift_n, float), dn.shape[:-1])[..., None]
    return np.concatenate([dp * 1e3, dn * 1e3, dp > CONTACT_EPS, dn > CONTACT_EPS, sp * 1e3, sn * 1e3], axis=-1)


def heatmaps(dp, dn):
    """핀 변위 → (5,5) 두 장 [mm]. 행 = z (0: 손가락 끝 → 4: 몸체), 열 = y. PIN_YZ 순서 그대로."""
    return np.asarray(dp, float).reshape(5, 5) * 1e3, np.asarray(dn, float).reshape(5, 5) * 1e3


# ── 합성 데이터 ─────────────────────────────────────────────────────────────────
DEFAULT_RANGES = {
    "rx_deg": 30.0, "ry_deg": 5.0, "rz_deg": 5.0,          # ± 범위 (균일)
    "dx_mm": 2.0, "dy_mm": 20.0, "dz_mm": 10.0,
    "squeeze_mm": (1.0, 6.0),                               # 판 면에서 핀이 눌린 평균 깊이 (jaw 가 더 닫힌 양)
    "squeeze_asym_mm": 1.0,                                 # 두 jaw 의 닫힘 차이 ±
    "noise_mm": (0.05, 0.30),                               # 핀 변위 측정 잡음 σ (표본마다 다르게)
}


def sample_grasps(n, plate_size, insert_depth, rng, ranges=None, stroke=0.012):
    """무작위 파지 n 개. 반환 X(n,102), Y(n,5)=TARGETS, aux(dict: dp,dn,sp,sn,err)."""
    r = dict(DEFAULT_RANGES, **(ranges or {}))
    t = plate_size[2]
    X, Y = np.zeros((n, 102)), np.zeros((n, len(TARGETS)))
    DP, DN, SP, SN, ERR = np.zeros((n, 25)), np.zeros((n, 25)), np.zeros(n), np.zeros(n), []
    for i in range(n):
        e_deg = {k: rng.uniform(-r[k + "_deg"], r[k + "_deg"]) for k in ("rx", "ry", "rz")}
        e_mm = {k: rng.uniform(-r[k + "_mm"], r[k + "_mm"]) for k in ("dx", "dy", "dz")}
        err = {**{k: np.deg2rad(v) for k, v in e_deg.items()}, **{k: v * 1e-3 for k, v in e_mm.items()}}
        T = plate_in_S(plate_size, insert_depth, err)
        sq = rng.uniform(*r["squeeze_mm"]) * 1e-3
        sp = t / 2 - sq + rng.uniform(-1, 1) * r["squeeze_asym_mm"] * 1e-3
        sn = t / 2 - sq + rng.uniform(-1, 1) * r["squeeze_asym_mm"] * 1e-3
        dp, dn = pin_displacements_shift(T, plate_size, sp, sn, stroke)
        sig = rng.uniform(*r["noise_mm"]) * 1e-3
        dp = np.where(dp > 0, np.clip(dp + rng.normal(0, sig, 25), 0, stroke), 0.0)
        dn = np.where(dn > 0, np.clip(dn + rng.normal(0, sig, 25), 0, stroke), 0.0)
        X[i] = features(dp, dn, sp, sn)
        Y[i] = (e_deg["rx"], e_deg["ry"], e_deg["rz"], e_mm["dz"], e_mm["dx"])
        DP[i], DN[i], SP[i], SN[i] = dp, dn, sp, sn
        ERR.append(err)
    return X, Y, {"dp": DP, "dn": DN, "sp": SP, "sn": SN, "err": ERR}


# ── 모델 (MLP, numpy 추론) ───────────────────────────────────────────────────────
class GraspAngleNet:
    """표준화 → Dense+ReLU × k → Dense. 가중치는 npz (train_grasp_angle.py 가 만든다)."""

    def __init__(self, weights, biases, x_mean, x_std, y_mean, y_std, meta=None):
        self.W, self.b = list(weights), list(biases)
        self.x_mean, self.x_std, self.y_mean, self.y_std = x_mean, x_std, y_mean, y_std
        self.meta = meta or {}

    @classmethod
    def load(cls, path=DEFAULT_MODEL):
        z = np.load(path, allow_pickle=False)
        k = int(z["n_layers"])
        return cls([z[f"W{i}"] for i in range(k)], [z[f"b{i}"] for i in range(k)],
                   z["x_mean"], z["x_std"], z["y_mean"], z["y_std"], json.loads(str(z["meta"])))

    def save(self, path):
        os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
        d = {f"W{i}": w for i, w in enumerate(self.W)}
        d.update({f"b{i}": b for i, b in enumerate(self.b)})
        np.savez_compressed(path, n_layers=len(self.W), x_mean=self.x_mean, x_std=self.x_std,
                            y_mean=self.y_mean, y_std=self.y_std, meta=json.dumps(self.meta), **d)

    def forward(self, X):
        h = (np.atleast_2d(X) - self.x_mean) / self.x_std
        for i, (w, b) in enumerate(zip(self.W, self.b)):
            h = h @ w + b
            if i < len(self.W) - 1:
                h = np.maximum(h, 0.0)
        return h * self.y_std + self.y_mean

    def predict(self, dp, dn, shift_p, shift_n):
        """핀 변위 [m] 와 jaw 이동량 [m] → dict(rx_deg, ry_deg, rz_deg, dz_mm, dx_mm, ok, n_contact)."""
        dp, dn = np.asarray(dp, float), np.asarray(dn, float)
        n_c = int(((dp > CONTACT_EPS) & (dn > CONTACT_EPS)).sum())
        y = self.forward(features(dp, dn, shift_p, shift_n))[0]
        out = {k: float(v) for k, v in zip(TARGETS, y)}
        out.update({"ok": n_c >= 3, "n_contact_both": n_c, "model": self.meta.get("name", "grasp_angle_net")})
        if not out["ok"]:
            out["reason"] = "fewer than 3 pins in contact on both jaws"
        return out


def edge_line_yz(rx_deg, dz_mm, insert_depth, half_len=0.045):
    """추정 (rx, dz) 로 판 가장자리 직선의 두 끝점 (y, z) [m] — 히트맵 위에 그리는 용도 (ry, rz 는 작다고 보고 무시)."""
    y0, z0 = PIN_Y[2], PIN_Z[2]
    z_edge = PIN_Z[0] - PIN_HALF + insert_depth
    c, s = np.cos(np.deg2rad(rx_deg)), np.sin(np.deg2rad(rx_deg))
    pts = []
    for u in (-half_len, half_len):
        v = z_edge - z0
        pts.append((y0 + u * c - v * s, z0 + u * s + v * c + dz_mm * 1e-3))
    return np.array(pts)


def angles_from_T(T_SP):
    """판의 S 내 자세(회전 = Rz·Ry·Rx) → (rx, ry, rz) [deg]. 평가용 GT 변환."""
    R = T_SP[:3, :3]
    return (float(np.degrees(np.arctan2(R[2, 1], R[2, 2]))), float(np.degrees(-np.arcsin(np.clip(R[2, 0], -1, 1)))),
            float(np.degrees(np.arctan2(R[1, 0], R[0, 0]))))


def offset_from_T(T_SP, plate_size, insert_depth):
    """판의 S 내 자세 → 명목 파지 대비 오차 dict(rx_deg, ry_deg, rz_deg, dx_mm, dy_mm, dz_mm). plate_in_S 의 역. 평가용 GT 변환."""
    from grasp_geometry import nominal_plate_in_S
    C = np.eye(4); C[:3, 3] = (0.0, PIN_Y[2], PIN_Z[2])
    O = np.linalg.inv(C) @ np.asarray(T_SP, float) @ np.linalg.inv(nominal_plate_in_S(plate_size, insert_depth)) @ C
    rx, ry, rz = angles_from_T(O)
    return {"rx_deg": rx, "ry_deg": ry, "rz_deg": rz,
            "dx_mm": float(O[0, 3] * 1e3), "dy_mm": float(O[1, 3] * 1e3), "dz_mm": float(O[2, 3] * 1e3)}


# ── robot_charge_demo 로그 → 관측·GT 표본 ─────────────────────────────────────────
GRASP_PHASES = ("close", "lift", "transit", "lower", "descend", "hold")


def samples_from_log(path, s0, phases=GRASP_PHASES, min_contact=3, last_only=False):
    """log.csv → dict(X(n,102), Y(n,5)=TARGETS 또는 None, dp, dn, sp, sn, phase, t).
    s0 = shift_from_opening(max_opening) (데모의 jaw joint 원점). 두 jaw 모두 min_contact 개 이상 닿은 행만 쓴다.
    gt_* 열이 없는 옛 로그는 Y=None. last_only 면 phase 마다 마지막 행만."""
    import csv
    rows = [r for r in csv.DictReader(open(path)) if r["phase"] in phases]
    if last_only:
        rows = [[r for r in rows if r["phase"] == ph][-1] for ph in phases if any(r["phase"] == ph for r in rows)]
    has_gt = bool(rows) and "gt_rx_deg" in rows[0]
    out = {k: [] for k in ("X", "Y", "dp", "dn", "sp", "sn", "phase", "t")}
    for r in rows:
        dp = np.array([float(r[f"pin_p{i:02d}"]) for i in range(25)])
        dn = np.array([float(r[f"pin_n{i:02d}"]) for i in range(25)])
        if ((dp > CONTACT_EPS) & (dn > CONTACT_EPS)).sum() < min_contact:
            continue
        sp, sn = s0 + float(r["jaw_p"]), s0 - float(r["jaw_n"])
        out["X"].append(features(dp, dn, sp, sn))
        if has_gt:
            out["Y"].append([float(r["gt_" + k]) for k in TARGETS])
        for k, v in (("dp", dp), ("dn", dn), ("sp", sp), ("sn", sn), ("phase", r["phase"]), ("t", float(r["t"]))):
            out[k].append(v)
    n = len(out["t"])
    return {"X": np.array(out["X"]).reshape(n, 102), "Y": np.array(out["Y"]).reshape(n, len(TARGETS)) if has_gt else None,
            "dp": np.array(out["dp"]).reshape(n, 25), "dn": np.array(out["dn"]).reshape(n, 25),
            "sp": np.array(out["sp"]), "sn": np.array(out["sn"]), "phase": out["phase"], "t": np.array(out["t"])}
