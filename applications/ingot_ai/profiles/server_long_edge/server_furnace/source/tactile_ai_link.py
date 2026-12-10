"""
촉각 각도 AI (ingot-angle-ai 브랜치 applications/ingot_ai, profile server_long_edge) ↔ furnace 장면 연결. 순수 numpy.
모델 코드는 isaac/furnace/vendor/ingot_ai 에 수정 없이 복사해 둔 것을 쓴다 (SOURCE.json: 커밋·SHA256).

프레임 (장면 축과 모델 축은 다르다. 아래 매핑은 장면 기하에서 정한 것이고 하드웨어 보정이 아니다)
  S  장면 그리퍼 (grasp_geometry): x = jaw 닫힘(판 법선), y = 핀 열, z = 몸체 쪽 +, 손가락 끝 −.
     핀 (y, z) = (16 + 12 i, −128.3 + 12 k) mm. 핀 끝 x = +shift_p (p jaw), −shift_n (n jaw)
  P  장면 판: 원점 = 판 중심, x = 두께 t, y = 긴 변 L, z = 짧은 변 W. 잡힌 긴 변 = P.z = +W/2 쪽
  G  모델 그리퍼: x = 닫힘, y = 핀 열, z = 핀 행, 원점 = 핀 배열 중심. 판은 +z 쪽에 있다고 가정
  O  모델 판: x = 두께 10, y = 긴 변 297, z = 잡힌 변에서 안쪽 105. 어댑터 입력 원점 = 판 중심
매핑
  G = Rx(180°)·(S − c),  c = ((shift_p − shift_n)/2, 16, −128.3) mm
      (장면 판은 손가락 끝 −S.z 쪽 → z 뒤집기, 오른손계 유지로 y 도 뒤집기.
       x 원점 = 두 jaw 핀 끝의 가운데: 모델은 핀 끝이 G x = ±자유 간격/2 에 대칭이라고 가정)
  O = Rx(180°)·P   (O.z = −P.z = 잡힌 변에서 안쪽)
  핀 순서: 장면 PIN_YZ (S z 오름차순 → y 오름차순) 를 G 로 옮기면 z, y 부호가 모두 바뀐다 → 모델 순서 = 장면 순서[::-1]
  좌/우: 모델 left (G −x) = S −x = n jaw, right = p jaw
  간격: 모델 gap = 핀 자유 끝 간격 + 2 × 12.5 mm (gap_definition reference_jaw_gap_mm_extension_12.5).
        장면 자유 끝 간격 = shift_p + shift_n
각도
  모델: R_GO = Ry(beta) @ Rz(gamma) @ Rx(psi). psi = 판 법선(G x) 축 면내 회전.
  장면 파지 오차 (grasp_geometry.offset_T, ZYX) 와의 관계 (작은 각): psi = rx, beta = −ry, gamma = −rz
  투입각 alpha = acos(|n_plate · z_world|): 0° = 판이 수면과 평행(눕힘), 90° = 수직. sweep 의 tilt θ 와 alpha = 90° − θ
"""
from __future__ import annotations

import hashlib
import json
import os
import sys
import time

import numpy as np

from grasp_geometry import PIN_Y, PIN_Z, plate_in_S

D = np.diag([1.0, -1.0, -1.0])                    # Rx(180°)
PROFILE = "server_long_edge"
EXT_MM = 12.5                                      # 모델 gap 정의의 핀 기준 돌출 (양쪽)
ANGLE_KEYS = ("in_plane_psi_deg", "tilt_beta_deg", "tilt_gamma_deg")


class TactileAI:
    def __init__(self, vendor_dir):
        vendor_dir = os.path.abspath(vendor_dir)
        parent = os.path.dirname(vendor_dir)
        if parent not in sys.path:
            sys.path.insert(0, parent)
        pkg = os.path.basename(vendor_dir)
        self._pkg = pkg
        mod = __import__(pkg + ".model", fromlist=["AngleModel"])
        ss = __import__(pkg + ".scene_sensor", fromlist=["write_contact_from_plate_transform"])
        sn = __import__(pkg + ".sensor", fromlist=["rotation", "PROFILES"])
        self.model_path = os.path.join(vendor_dir, "profiles", PROFILE, "models", "angle_forest.npz")
        self.model = mod.AngleModel(self.model_path)
        self.record_from_vector = mod.record_from_vector
        self.write_contact = ss.write_contact_from_plate_transform
        self.rotation = sn.rotation
        self.profile_cfg = sn.PROFILES[PROFILE]
        self.demo_gap_mm = float(self.profile_cfg["demo_gap"])
        self.model_sha256 = hashlib.sha256(open(self.model_path, "rb").read()).hexdigest()
        # 파지 위치 모델 (ingot-angle-ai 2c12d21 부터). 없으면 None — 위치는 '미구현' 으로 표시
        self.pos_model, self.pos_sha256, self.pos_version = None, None, None
        self.pos_path = os.path.join(vendor_dir, "profiles", PROFILE, "models", "position_forest.npz")
        if os.path.exists(os.path.join(vendor_dir, "position.py")) and os.path.exists(self.pos_path):
            pm = __import__(pkg + ".position", fromlist=["PositionModel"])
            self.pos_model = pm.PositionModel(self.pos_path)
            self.pos_sha256 = hashlib.sha256(open(self.pos_path, "rb").read()).hexdigest()
            self.pos_version = self.pos_model.meta.get("version")
        import inspect
        self._has_scope = "scope" in inspect.signature(self.write_contact).parameters
        try:
            self.source = json.load(open(os.path.join(vendor_dir, "SOURCE.json")))
        except OSError:
            self.source = {}
        self.version = self.model.meta.get("version")

    # ── 입력 만들기 (정답 자세는 넣지 않는다) ──────────────────────────────────────────
    def record_from_scene_pins(self, dp, dn, shift_p, shift_n):
        """Isaac PhysX 핀 관절 변위 [m] + jaw 핀 끝 위치 [m] → 모델 입력 레코드 (정답 없음)."""
        left = np.clip(np.asarray(dn, float)[::-1] * 1000.0, 0.0, 12.5)
        right = np.clip(np.asarray(dp, float)[::-1] * 1000.0, 0.0, 12.5)
        gap = (float(shift_p) + float(shift_n)) * 1000.0 + 2 * EXT_MM
        rec = self.record_from_vector(np.r_[left, right, gap], PROFILE)
        rec["source"] = "isaac_physx_pin_joints"
        rec["timestamp_unix_s"] = time.time()
        return rec

    def record_from_scene_pose(self, T_GO_m, path, rng=None, gap_mm=None, scope="angle"):
        """지시서의 어댑터 경로: 장면 상대 자세 → scene_sensor.write_contact_from_plate_transform (ray/pad-blur 합성 센서).
        gap 은 모델 demo 기준 간격 (장면 jaw 간격을 그대로 넣지 않는다). 반환 (record 또는 None, 어댑터가 돌려준 정답, 거절 이유)."""
        T = np.array(T_GO_m, float).copy()
        T[:3, 3] *= 1000.0
        kw = {"scope": scope} if self._has_scope else {}
        try:
            gt = self.write_contact(T, self.demo_gap_mm if gap_mm is None else gap_mm, path, rng=rng, profile=PROFILE, **kw)
        except ValueError as e:
            return None, None, str(e)
        rec = json.load(open(path))
        return rec, gt, None

    def estimate(self, rec):
        try:
            out = self.model.estimate(rec)
        except (ValueError, KeyError, TypeError) as e:
            out = dict(status="abstain", angles_deg=None, candidate_angles_deg=None, reasons=[str(e)], robot_command_issued=False)
        out["input_source"] = rec.get("source")
        out["source_timestamp_unix_s"] = rec.get("timestamp_unix_s")
        out["timestamp_unix_s"] = time.time()
        return out

    def synthetic_contact_unchecked(self, T_GO_m, gap_mm=None, rng=None):
        """지그 다중 측정용 합성 접촉: scene_sensor 와 같은 observe() 식이지만 학습 범위 검사를 하지 않는다.
        Codex train_sequence.generate 처럼 판 밖 빈 접촉·코너도 그대로 만든다 (다중 측정은 빈 접촉도 정보).
        정답 자세로 센서를 시뮬레이션할 뿐 AI 입력 레코드에는 정답이 없다."""
        sn = __import__(self._pkg + ".sensor", fromlist=["observe"])
        ang = angles_from_R(T_GO_m[:3, :3])
        near = np.array(near_edge_mm(T_GO_m, self.profile_cfg["length"] / 1000.0))
        gap = self.demo_gap_mm if gap_mm is None else gap_mm
        d = sn.observe([ang[k] for k in ANGLE_KEYS], near[None, 1:], gap, x_offset=near[0], profile=PROFILE)[0]
        if rng is not None:
            d = d + rng.normal(0, 0.1, 50)
        rec = self.record_from_vector(np.r_[np.clip(d, 0, 12.5), gap], PROFILE)
        rec["source"] = "synthetic_scene_ray_model_unchecked_fixture"
        rec["timestamp_unix_s"] = time.time()
        return rec

    def estimate_position(self, rec):
        """위치 모델 (좌표별 보류). 모델이 없거나 입력이 맞지 않으면 abstain."""
        if self.pos_model is None:
            return {"status": "not_implemented", "position_mm": None, "reasons": ["position model not in vendored AI copy"]}
        try:
            out = self.pos_model.estimate(rec)
        except (ValueError, KeyError, TypeError) as e:
            out = dict(status="abstain", position_mm=None, candidate_position_mm=None, reasons=[str(e)], robot_command_issued=False)
        out["input_source"] = rec.get("source")
        out["timestamp_unix_s"] = time.time()
        return out

    def R_GO(self, ang):
        return self.rotation(np.array([[ang[k] for k in ANGLE_KEYS]]))[0]


# ── 좌표 변환 ─────────────────────────────────────────────────────────────────────────
def T_GS(shift_p, shift_n):
    """S → G (4×4, m)."""
    c = np.array([(shift_p - shift_n) / 2.0, PIN_Y[2], PIN_Z[2]])
    T = np.eye(4)
    T[:3, :3] = D
    T[:3, 3] = -D @ c
    return T


def T_PO():
    T = np.eye(4)
    T[:3, :3] = D
    return T


def T_GO(T_SP, shift_p, shift_n):
    return T_GS(shift_p, shift_n) @ T_SP @ T_PO()


def angles_from_R(R):
    """R_GO → (psi, beta, gamma) deg. scene_sensor 의 분해식과 같다."""
    gamma = np.arcsin(np.clip(R[1, 0], -1, 1))
    beta = np.arctan2(-R[2, 0], R[0, 0])
    psi = np.arctan2(-R[1, 2], R[1, 1])
    return dict(zip(ANGLE_KEYS, np.degrees([psi, beta, gamma]).tolist()))


def near_edge_mm(T_GO_m, inward_m):
    """잡힌 변 중점 (G, mm) = 판 중심 − O.z × 안쪽 길이/2. 어댑터 학습 범위 x ±0.4, y ±30, z ±8 mm."""
    return ((T_GO_m[:3, 3] - T_GO_m[:3, 2] * inward_m / 2) * 1000.0).tolist()


def grasp_point_in_O_mm(T_GO_m):
    """정답 파지 위치: 핀 배열 중심(G 원점)을 판 프레임 O (원점 = 판 중심) 로 [mm]. 평가 전용."""
    Ti = np.linalg.inv(T_GO_m)
    return (Ti[:3, 3] * 1000.0).tolist()


def projected_grasp_mm(T_GO_m, inward_m):
    """위치 모델의 정답 정의 (scene_sensor 2c12d21 과 같은 식): 그리퍼 원점을 잡힌 변 중점 기준 O 축으로.
    반환 [x(두께 방향, 모델 출력 없음), y(긴 변 방향), z(안쪽)] mm."""
    near = np.array(near_edge_mm(T_GO_m, inward_m))
    return (-T_GO_m[:3, :3].T @ near).tolist()


def position_scope_ok(T_GO_m, inward_m):
    """scene_sensor scope='position' 학습 범위 (x ±0.4, y ±148.5, z −8..20 mm). 각도는 별도 (|ψ|≤75, |β|,|γ|≤10)."""
    p = projected_grasp_mm(T_GO_m, inward_m)
    return abs(p[0]) <= 0.4 and abs(p[1]) <= 148.5 and -8.0 <= p[2] <= 20.0


def angle_scope_from_position(pp):
    """측정만으로 각도 모델 지원 범위 확인 (정답 사용 안 함). 각도 모델 학습 범위: 잡힌 변 중점 기준 y ±30, z ±8 mm.
    위치 모델 좌표(그리퍼 원점의 판 위 투영)는 작은 각에서 (y, z) ≈ −(잡힌 변 중점의 G y, z) 이므로 같은 한계로 본다.
    채택된 좌표(position_mm)만 쓴다 (candidate 는 쓰지 않는다)."""
    pe = (pp or {}).get("position_mm") or {}
    y, z = pe.get("along_edge_y"), pe.get("inward_z")
    if z is not None and abs(z) > 8.0:
        return f"out: inward z {z:.1f} mm outside angle-model ±8 mm"
    if y is not None and abs(y) > 30.0:
        return f"out: along-edge y {y:.1f} mm outside angle-model ±30 mm"
    if z is not None:
        return "in: z checked" + ("" if y is not None else "; y not observable (pins unchanged along the edge)")
    return "unknown: position abstained"


def alpha_deg(n_world):
    n = np.asarray(n_world, float)
    n = n / np.linalg.norm(n)
    return float(np.degrees(np.arccos(np.clip(abs(n[2]), 0.0, 1.0))))


def plate_normal_world_from_ai(R_WS, R_GO_est):
    """알려진 그리퍼 자세 R_WS ∘ (S→G)^-1 ∘ 추정 R_GO → 판 법선 (world). 판 법선 = O.x."""
    return (R_WS @ D @ R_GO_est)[:, 0]


def T_SP_with_ai(T_SP_geo, R_GO_est, plate_size, mode="psi", geo_err=None, insert=None):
    """놓는 자세 계산용 판 자세 (S). 위치는 AI 가 추정하지 않으므로 기존 핀 기하 추정(T_SP_geo)에서 가져온다.
    mode psi : 면내 각 psi 만 AI, 기울기(ry, rz)·위치는 기하 추정 (기하 추정은 rx 를 관측 못 해 사전값 0 을 쓴다)
    mode all : 회전 3 축 모두 AI, 잡힌 변 중점 위치는 기하 추정에서 유지"""
    L, W, t = plate_size
    if mode == "psi":
        psi = np.radians(angles_from_R(R_GO_est)[ANGLE_KEYS[0]])
        err = dict(geo_err or {})
        err["rx"] = float(psi)
        return plate_in_S(plate_size, insert, err)
    R_SP = D @ R_GO_est @ D
    edge = (T_SP_geo @ np.array([0.0, 0.0, W / 2, 1.0]))[:3]
    T = np.eye(4)
    T[:3, :3] = R_SP
    T[:3, 3] = edge - R_SP @ np.array([0.0, 0.0, W / 2])
    return T


def atomic_json(path, data):
    tmp = path + ".tmp"
    with open(tmp, "w") as f:
        json.dump(data, f, indent=1, default=float, allow_nan=True)
    os.replace(tmp, path)
