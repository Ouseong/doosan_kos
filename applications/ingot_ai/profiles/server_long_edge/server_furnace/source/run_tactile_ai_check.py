"""
촉각 AI ↔ 장면 연결 오프라인 검증 (Isaac 불필요, numpy). 로봇·유체 실행 없음.

  ~/venvs/furnace_newton/bin/python isaac/furnace/run_tactile_ai_check.py --overlay isaac/furnace/config/ingot_floor.yaml

1. 축 매핑 검증: 장면 파지 오차(S 규약) → T_GO → 어댑터(ray/pad-blur 합성 센서) → AI.
   - 어댑터가 돌려준 정답각 = 이 모듈의 angles_from_R (같은 분해식) 인지
   - 장면 핀 기하 모델(grasp_geometry.pin_displacements, Isaac 물리 핀과 같은 '단면 겹침' 규칙)과
     어댑터 합성 핀의 접촉 패턴이 같은 순서·같은 쪽으로 나오는지 (순서/좌우/부호가 틀리면 여기서 어긋난다)
   - 학습 범위 안 자세에서 AI 오차 (독립 표본 = 서로 다른 자세)
2. 장면 핀 기하 입력 → AI: 실제 장면처럼 한쪽 1.9 mm 눌림 (자유 끝 간격 6.2 mm → 모델 gap 31.2 mm) 과
   간격만 모델 범위로 맞춘 경우(4 mm 눌림, gap 27 mm) — 경계가 이진(겹치면 전부 눌림)인 핀에서의 영역 차이를 본다
3. 긴 변 방향 위치 관측성: 같은 각도에서 긴 변 방향 위치만 바꿔 50 핀 입력이 변하는지
출력: output/furnace/tactile_ai/offline_check/{mapping_check.csv, scene_pin_check.csv, observability.csv, summary.json, check.png}
"""
import argparse
import csv
import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, os.path.join(HERE, "sim"))

import yaml  # noqa: E402

from grasp_geometry import MAX_OPENING, PLATE_OFFSET, PLATE_TRAVEL, pin_displacements, plate_in_S  # noqa: E402
from tactile_ai_link import ANGLE_KEYS, TactileAI, T_GO, angles_from_R, near_edge_mm  # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument("--config", default=os.path.join(HERE, "config", "default.yaml"))
ap.add_argument("--overlay", default=os.path.join(HERE, "config", "ingot_floor.yaml"))
ap.add_argument("--vendor", default=os.path.join(HERE, "vendor", "ingot_ai"))
ap.add_argument("--n", type=int, default=400)
ap.add_argument("--seed", type=int, default=20261210)
args = ap.parse_args()

cfg = yaml.safe_load(open(args.config))
for k, v in (yaml.safe_load(open(args.overlay)) or {}).items():
    cfg.setdefault(k, {}).update(v) if isinstance(v, dict) else cfg.__setitem__(k, v)
size = tuple(cfg["plate"]["size_m"])
L, W, t = size
insert = cfg["grasp"]["insert_depth_m"]
out = os.path.join(ROOT, "output", "furnace", "tactile_ai", "offline_check")
os.makedirs(out, exist_ok=True)
tmp_json = os.path.join(out, ".contact_tmp.json")
ai = TactileAI(args.vendor)
rng = np.random.default_rng(args.seed)


def opening_for_shift(s):
    return (s - PLATE_OFFSET) / PLATE_TRAVEL * MAX_OPENING


def sample_err(n):
    """학습 범위 안: psi ±30°, 기울기 ±8°, 잡힌 변 G z ±6 mm (명목 −1.5 mm), 긴 변 방향 ±25 mm."""
    return [dict(dx=0.0, dy=rng.uniform(-0.025, 0.025), dz=rng.uniform(-0.0045, 0.0045),
                 rx=np.radians(rng.uniform(-30, 30)), ry=np.radians(rng.uniform(-8, 8)), rz=np.radians(rng.uniform(-8, 8)))
            for _ in range(n)]


# ── 1 + 2: 매핑 / 장면 핀 기하 ─────────────────────────────────────────────────────────
rows, srows = [], []
for i, err in enumerate(sample_err(args.n)):
    T_SP = plate_in_S(size, insert, err)
    s_real = 0.0031                                         # Isaac 실행에서 본 한쪽 핀 끝 위치 (≈ (2.48+3.76)/2 mm)
    G = T_GO(T_SP, s_real, s_real)
    gt = angles_from_R(G[:3, :3])
    rec, gt_adapter, why = ai.record_from_scene_pose(G, tmp_json, rng=rng)
    row = {"sample": i, **{f"err_{k}": (v * 1000 if k[0] == "d" else np.degrees(v)) for k, v in err.items()},
           **{f"true_{k}": gt[k] for k in ANGLE_KEYS}, **dict(zip(("near_x_mm", "near_y_mm", "near_z_mm"), near_edge_mm(G, W)))}
    if rec is None:
        row.update(status="adapter_rejected", reasons=why)
        rows.append(row)
        continue
    row["adapter_gt_match_deg"] = float(np.max(np.abs(np.subtract(gt_adapter["ground_truth_angles_deg"], [gt[k] for k in ANGLE_KEYS]))))
    est = ai.estimate(rec)
    row.update(status=est["status"], reasons=";".join(est.get("reasons", [])), contact_count=est.get("contact_count"))
    cand = est.get("candidate_angles_deg") or {}
    for k in ANGLE_KEYS:
        row[f"est_{k}"] = cand.get(k)
        row[f"err_{k}"] = (cand[k] - gt[k]) if k in cand else None
        row[f"interval_{k}"] = (est.get("interval_halfwidth_deg") or {}).get(k)
    # 장면 핀 기하(Isaac 물리 핀과 같은 겹침 규칙) → 모델 순서로 바꾼 접촉 패턴과 어댑터 접촉 패턴 비교
    dp, dn, _, _ = pin_displacements(T_SP, size, opening_for_shift(s_real), stroke=0.012)
    scene_rec = ai.record_from_scene_pins(dp, dn, s_real, s_real)
    a_c = (np.array(rec["left_depth_mm"]) + np.array(rec["right_depth_mm"])) / 2 > 0.6
    s_c = (np.array(scene_rec["left_depth_mm"]) + np.array(scene_rec["right_depth_mm"])) / 2 > 0.6
    row["contact_pattern_agree"] = int((a_c == s_c).sum())
    row["contact_pattern_agree_unreversed_order"] = int((a_c == s_c[::-1]).sum())   # 음성 대조: 순서 뒤집기를 빼면
    rows.append(row)
    # 2a: 장면 그대로 (1.9 mm 눌림, gap ≈ 31.2 mm)
    e_real = ai.estimate(scene_rec)
    # 2b: 간격만 모델 demo 범위 (자유 끝 2 mm → 4 mm 눌림, gap 27 mm). 장면 핀의 이진 경계는 그대로
    dp2, dn2, _, _ = pin_displacements(T_SP, size, opening_for_shift(0.001), stroke=0.012)
    e_gap = ai.estimate(ai.record_from_scene_pins(dp2, dn2, 0.001, 0.001))
    for nm, e, gap in (("scene_pins_real_gap", e_real, scene_rec["gap_mm"]), ("scene_pins_model_gap", e_gap, 27.0)):
        c = e.get("candidate_angles_deg") or {}
        srows.append({"sample": i, "input": nm, "gap_mm": gap, "status": e["status"], "reasons": ";".join(e.get("reasons", [])),
                      "contact_count": e.get("contact_count"),
                      **{f"true_{k}": gt[k] for k in ANGLE_KEYS},
                      **{f"err_{k}": (c[k] - gt[k]) if k in c else None for k in ANGLE_KEYS}})

for fn, rr in (("mapping_check.csv", rows), ("scene_pin_check.csv", srows)):
    keys = []
    for r in rr:
        keys += [k for k in r if k not in keys]
    with open(os.path.join(out, fn), "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=keys)
        w.writeheader(); w.writerows(rr)


def stats(rr, accepted_only=False):
    rr = [r for r in rr if r.get("status") in ("estimate", "abstain") and r.get(f"err_{ANGLE_KEYS[0]}") is not None]
    acc = [r for r in rr if r["status"] == "estimate"]
    use = acc if accepted_only else rr
    if not use:
        return {"n": len(rr), "accepted": len(acc)}
    e = np.abs(np.array([[r[f"err_{k}"] for k in ANGLE_KEYS] for r in use], float))
    return {"n": len(rr), "accepted": len(acc), "acceptance_rate": len(acc) / max(len(rr), 1),
            "mae_deg": e.mean(0).round(3).tolist(), "median_deg": np.median(e, 0).round(3).tolist(),
            "p90_deg": np.percentile(e, 90, axis=0).round(3).tolist()}


def reasons(rr):
    c = {}
    for r in rr:
        for x in (r.get("reasons") or "").split(";"):
            if x:
                c[x] = c.get(x, 0) + 1
    return c


summary = {
    "samples": args.n, "seed": args.seed,
    "pose_range": "psi ±30°, beta/gamma ±8° (scene ry/rz), near-edge G z −1.5 ± 4.5 mm, along-edge ±25 mm, jaws symmetric",
    "adapter_rejected": sum(r.get("status") == "adapter_rejected" for r in rows),
    "adapter_gt_vs_link_max_diff_deg": float(np.nanmax([r.get("adapter_gt_match_deg", np.nan) for r in rows])),
    "contact_pattern_agree_of_25_mean": float(np.mean([r["contact_pattern_agree"] for r in rows if "contact_pattern_agree" in r])),
    "contact_pattern_agree_of_25_min": int(np.min([r["contact_pattern_agree"] for r in rows if "contact_pattern_agree" in r])),
    "negative_control_unreversed_order_agree_mean": float(np.mean([r["contact_pattern_agree_unreversed_order"] for r in rows
                                                                    if "contact_pattern_agree_unreversed_order" in r])),
    "adapter_ai_all": stats(rows), "adapter_ai_accepted": stats(rows, True), "adapter_ai_abstain_reasons": reasons(rows),
}
for nm in ("scene_pins_real_gap", "scene_pins_model_gap"):
    rr = [r for r in srows if r["input"] == nm]
    summary[nm] = {"all": stats(rr), "accepted": stats(rr, True), "abstain_reasons": reasons(rr),
                   "gap_mm_mean": float(np.mean([r["gap_mm"] for r in rr]))}

# ── 3: 긴 변 방향 위치 관측성 ─────────────────────────────────────────────────────────
orows = []
base_err = dict(dx=0.0, dz=0.0, rx=np.radians(6.0), ry=np.radians(2.0), rz=np.radians(-1.0))
ref = {}
for dy_mm in np.arange(-140, 141, 5):
    T_SP = plate_in_S(size, insert, dict(base_err, dy=0.0))
    T_SP[:3, 3] += T_SP[:3, 1] * dy_mm / 1000                # 판 자신의 긴 변(P.y) 방향으로만 민다
    G = T_GO(T_SP, 0.0031, 0.0031)
    rec, _, why = ai.record_from_scene_pose(G, tmp_json, rng=None, gap_mm=27.0)
    dp, dn, _, _ = pin_displacements(T_SP, size, opening_for_shift(0.0031), stroke=0.012)
    sc = ai.record_from_scene_pins(dp, dn, 0.0031, 0.0031)
    xa = None if rec is None else np.r_[rec["left_depth_mm"], rec["right_depth_mm"]]
    xs = np.r_[sc["left_depth_mm"], sc["right_depth_mm"]]
    if dy_mm == 0:
        ref = {"a": xa, "s": xs}
    orows.append({"along_edge_dy_mm": float(dy_mm), "adapter_ok": rec is not None, "adapter_reason": why or "",
                  "_xa": xa, "_xs": xs})
for r in orows:
    r["adapter_max_abs_change_mm"] = (float(np.max(np.abs(r.pop("_xa") - ref["a"]))) if r["adapter_ok"] else None)
    r["scene_pins_max_abs_change_mm"] = float(np.max(np.abs(r.pop("_xs") - ref["s"])))
with open(os.path.join(out, "observability.csv"), "w", newline="") as f:
    w = csv.DictWriter(f, fieldnames=list(orows[0].keys()))
    w.writeheader(); w.writerows(orows)
same = [r["along_edge_dy_mm"] for r in orows if r["scene_pins_max_abs_change_mm"] < 1e-6]
summary["along_edge_observability"] = {
    "condition": "psi 6°, ry 2°, rz −1°, nominal insertion; plate slid along its long edge only",
    "scene_pins_identical_for_dy_mm": [min(same), max(same)] if same else None,
    "adapter_in_domain_dy_mm": [min(r["along_edge_dy_mm"] for r in orows if r["adapter_ok"]),
                                max(r["along_edge_dy_mm"] for r in orows if r["adapter_ok"])],
    "adapter_input_change_in_domain_mm_max": float(max(r["adapter_max_abs_change_mm"] for r in orows if r["adapter_ok"])),
    "conclusion": "50-pin input does not change while the pin array stays inside the long edge → along-edge grasp position "
                  "is NOT observable from one grasp; report an interval, not a point",
}
summary["position_estimate"] = "not implemented in the AI model (outputs psi/beta/gamma only)"
json.dump(summary, open(os.path.join(out, "summary.json"), "w"), indent=2, default=float)
print(json.dumps(summary, indent=2, default=float))

# ── 그림 ─────────────────────────────────────────────────────────────────────────────
import matplotlib  # noqa: E402
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

fig, axs = plt.subplots(1, 4, figsize=(19, 4.4))
names = ("psi (in-plane)", "beta", "gamma")
acc = [r for r in rows if r.get("status") == "estimate"]
ab = [r for r in rows if r.get("status") == "abstain"]
for j, k in enumerate(ANGLE_KEYS[:2]):
    ax = axs[j]
    ax.scatter([r[f"true_{k}"] for r in acc], [r[f"est_{k}"] for r in acc], s=8, c="#2563eb", label=f"estimate ({len(acc)})")
    ax.scatter([r[f"true_{k}"] for r in ab], [r[f"est_{k}"] for r in ab], s=8, c="#f97316", marker="x",
               label=f"abstain, candidate shown ({len(ab)})")
    lim = 32 if j == 0 else 10
    ax.plot([-lim, lim], [-lim, lim], "k--", lw=0.8)
    ax.set_xlabel(f"scene ground truth {names[j]} [deg] (eval only)"); ax.set_ylabel("AI estimate [deg]")
    ax.set_title(f"adapter (ray/pad-blur synthetic sensor) → AI: {names[j]}", fontsize=9); ax.legend(fontsize=7); ax.grid(alpha=0.3)
ax = axs[2]
for nm, col in (("scene_pins_real_gap", "#dc2626"), ("scene_pins_model_gap", "#16a34a")):
    rr = [r for r in srows if r["input"] == nm]
    ok = [r for r in rr if r["status"] == "estimate"]
    ax.scatter([r[f"true_{ANGLE_KEYS[0]}"] for r in rr if r[f"err_{ANGLE_KEYS[0]}"] is not None],
               [r[f"true_{ANGLE_KEYS[0]}"] + r[f"err_{ANGLE_KEYS[0]}"] for r in rr if r[f"err_{ANGLE_KEYS[0]}"] is not None],
               s=6, c=col, alpha=0.6, label=f"{nm}: accepted {len(ok)}/{len(rr)}")
ax.plot([-32, 32], [-32, 32], "k--", lw=0.8)
ax.set_title("scene pin geometry (binary overlap, like Isaac pins) → AI psi", fontsize=9)
ax.set_xlabel("ground truth psi [deg]"); ax.set_ylabel("AI candidate psi [deg]"); ax.legend(fontsize=7); ax.grid(alpha=0.3)
ax = axs[3]
ax.plot([r["along_edge_dy_mm"] for r in orows], [r["scene_pins_max_abs_change_mm"] for r in orows], "o-", ms=3, label="scene pin geometry")
ax.plot([r["along_edge_dy_mm"] for r in orows if r["adapter_ok"]], [r["adapter_max_abs_change_mm"] for r in orows if r["adapter_ok"]],
        "s", ms=3, label="adapter (only inside its ±30 mm domain)")
ax.set_xlabel("plate slid along long edge [mm] (same angles)"); ax.set_ylabel("max |Δ pin depth| vs 0 mm [mm]")
ax.set_title("along-edge grasp position: is it observable?", fontsize=9); ax.legend(fontsize=7); ax.grid(alpha=0.3)
fig.suptitle("Tactile angle AI (server_long_edge, synthetic-only model) ↔ furnace scene frames — offline check, no robot / no fluid. "
             "Ground truth used only for scoring.", fontsize=10)
fig.tight_layout()
fig.savefig(os.path.join(out, "check.png"), dpi=100)
try:
    os.remove(tmp_json)
except OSError:
    pass
print("saved", out)
