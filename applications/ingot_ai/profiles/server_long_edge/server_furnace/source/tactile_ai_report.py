"""
촉각 AI 연결 평가 정리 (run_tactile_ai_batch.sh / GUI 데모 결과 → CSV·그림). 시뮬레이션 결과만 다룬다.

  ~/venvs/furnace_newton/bin/python isaac/furnace/tactile_ai_report.py --batches main wideyaw --gui output/furnace/tactile_ai/gui_runs/*

독립 실험 = seed (파지 1 회). 같은 파지의 연속 프레임은 독립 표본으로 세지 않는다:
  - 정확도는 seed 마다 '계획 프레임'(들어 올린 뒤 놓는 자세를 정하는 순간) 1 개, '놓기 직전 프레임' 1 개로 따로 계산
  - 정확도 표본은 AI 연결 off(관찰만) 실행에서 가져온다 (AI 가 로봇 경로를 바꾸지 않은 실행)
  - AI 연결 효과 = 같은 seed 의 off / psi 놓는 순간 판 자세 오차(GT, 평가 전용) 짝 비교
출력: output/furnace/tactile_ai/report/{frames_eval.csv, runs.csv, summary.json, comparison.png, timeline_<run>.png}
"""
import argparse
import csv
import glob
import json
import os

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
RCD = os.path.join(ROOT, "output", "furnace", "robot_charge_demo")

ap = argparse.ArgumentParser()
ap.add_argument("--batches", nargs="+", default=["main", "wideyaw"])
ap.add_argument("--gui", nargs="*", default=[], help="GUI 데모 보관 폴더 (isaac/ + newton/ 하위). 입수각·splash 포함")
ap.add_argument("--timeline", nargs="*", default=[], help="프레임별 정답/추정 시계열 그림을 그릴 run 폴더")
ap.add_argument("--out", default=os.path.join(ROOT, "output", "furnace", "tactile_ai", "report"))
ap.add_argument("--vendor", default=os.path.join(HERE, "vendor", "ingot_ai"),
                help="위치 모델이 들어 있는 AI 복사본 (2c12d21+). 기록된 AI 입력으로 위치 추정을 다시 계산한다")
args = ap.parse_args()
os.makedirs(args.out, exist_ok=True)
NM = ("psi", "beta", "gamma")
DOC_FIELDS = ["run_id", "frame_id", "timestamp", "profile", "input_source", "true_psi", "true_beta", "true_gamma",
              "est_psi", "est_beta", "est_gamma", "interval_psi", "interval_beta", "interval_gamma", "status",
              "true_grasp_xyz_mm", "est_grasp_xyz_mm", "target_alpha_deg", "release_alpha_deg", "entry_alpha_deg",
              "splash_height_m", "fluid_config", "seed"]
EXTRA = ["batch", "ai_link_mode", "phase", "t_sim", "reasons", "contact_count", "gap_mm", "candidate_psi", "err_psi", "err_beta",
         "err_gamma", "true_alpha_now_deg", "ai_alpha_now_deg", "angle_scope", "pos_status", "pos_reasons", "true_pos_y_mm", "true_pos_z_mm",
         "est_pos_y_mm", "est_pos_z_mm", "candidate_pos_y_mm", "candidate_pos_z_mm", "interval_pos_y_mm", "interval_pos_z_mm"]


def fnum(x):
    try:
        return float(x)
    except (TypeError, ValueError):
        return None


import sys  # noqa: E402
sys.path.insert(0, os.path.join(HERE, "sim"))
from tactile_ai_link import TactileAI, angle_scope_from_position  # noqa: E402
TAI = TactileAI(args.vendor)
INWARD_MM = 105.0


def position_posthoc(d):
    """기록된 AI 입력(tactile_inputs.jsonl, 정답 없음) → 위치 모델. 정답 위치 = 같은 frame 의 정답 각도·잡힌 변 중점으로 계산.
    scene_ray 입력은 위치 모델 학습 범위(scope position) 밖이면 보류로 둔다 (데모 코드와 같은 규칙)."""
    if TAI.pos_model is None:
        return {}
    ev = {(int(r["frame_id"]), r["input_source"]): r for r in csv.DictReader(open(os.path.join(d, "tactile_eval.csv")))}
    out = {}
    for line in open(os.path.join(d, "tactile_inputs.jsonl")):
        x = json.loads(line)
        key = (int(x["frame_id"]), x["input_source"])
        e = ev.get(key)
        if e is None:
            continue
        R = TAI.R_GO({k: float(e[f"true_{n}_deg"]) for k, n in zip(("in_plane_psi_deg", "tilt_beta_deg", "tilt_gamma_deg"), NM)})
        near = np.array(json.loads(e["true_near_edge_G_mm"]))
        gp = -R.T @ near
        in_scope = abs(gp[0]) <= 0.4 and abs(gp[1]) <= 148.5 and -8.0 <= gp[2] <= 20.0
        rec = x["record"]
        if "left_depth_mm" not in rec:
            pp = {"status": "abstain", "reasons": ["no input (adapter rejected: outside angle-model scope)"]}
        elif x["input_source"] == "scene_ray" and not in_scope:
            pp = {"status": "abstain", "reasons": ["outside position-model scope"]}
        else:
            pp = TAI.estimate_position(rec)
        pe, pc, pi = pp.get("position_mm") or {}, pp.get("candidate_position_mm") or {}, pp.get("interval_halfwidth_mm") or {}
        if x["input_source"] == "scene_ray":
            ascope = "in: adapter angle-scope" if "left_depth_mm" in rec else "out: adapter rejected"
        else:
            ascope = angle_scope_from_position(pp)
        out[key] = {"angle_scope": ascope, "pos_status": pp["status"], "pos_reasons": ";".join(pp.get("reasons", [])), "true_pos_y_mm": gp[1],
                    "true_pos_z_mm": gp[2], "est_pos_y_mm": pe.get("along_edge_y"), "est_pos_z_mm": pe.get("inward_z"),
                    "candidate_pos_y_mm": pc.get("along_edge_y"), "candidate_pos_z_mm": pc.get("inward_z"),
                    "interval_pos_y_mm": pi.get("along_edge_y"), "interval_pos_z_mm": pi.get("inward_z"),
                    "true_grasp_xyz_mm": json.dumps(np.round(gp, 2).tolist()),
                    "est_grasp_xyz_mm": json.dumps([None, pe.get("along_edge_y"), pe.get("inward_z")])}
    return out


def load_run(d, batch, newton=None):
    ev = os.path.join(d, "tactile_eval.csv")
    rj = os.path.join(d, "result.json")
    if not (os.path.exists(ev) and os.path.exists(rj)):
        return None
    res = json.load(open(rj))
    rows = list(csv.DictReader(open(ev)))
    entry = splash = None
    if newton:
        entry = ((newton.get("entry") or {}).get("alpha_deg"))
        splash = (newton.get("metrics") or {}).get("max_splash_height")
    pos = position_posthoc(d)
    fr = []
    for r in rows:
        fr.append({"run_id": r["run_id"], "frame_id": int(r["frame_id"]), "timestamp": r["timestamp_unix_s"], "profile": r["profile"],
                   "input_source": r["input_source"], **{f"true_{n}": fnum(r[f"true_{n}_deg"]) for n in NM},
                   **{f"est_{n}": fnum(r[f"est_{n}_deg"]) for n in NM}, **{f"interval_{n}": fnum(r[f"interval_{n}_deg"]) for n in NM},
                   "status": r["status"], "true_grasp_xyz_mm": r["true_grasp_xyz_mm"], "est_grasp_xyz_mm": "null",
                   "target_alpha_deg": fnum(r.get("target_alpha_deg")), "release_alpha_deg": fnum(r.get("release_alpha_deg")),
                   "entry_alpha_deg": entry, "splash_height_m": splash, "fluid_config": r.get("fluid_config"),
                   "seed": r["seed"], "batch": batch, "ai_link_mode": r.get("ai_link_mode"), "phase": r["phase"],
                   "t_sim": fnum(r["t_sim"]), "reasons": r["reasons"], "contact_count": r["contact_count"], "gap_mm": fnum(r["gap_mm"]),
                   "candidate_psi": fnum(r["candidate_psi_deg"]), **{f"err_{n}": fnum(r[f"err_{n}_deg"]) for n in NM},
                   "true_alpha_now_deg": fnum(r["true_alpha_now_deg"]), "ai_alpha_now_deg": fnum(r["ai_alpha_now_deg"]),
                   **pos.get((int(r["frame_id"]), r["input_source"]), {})})
    ta = res.get("tactile_ai") or {}
    plan, rel = ta.get("plan") or {}, ta.get("release") or {}
    g = res.get("grasp") or {}

    def pick(phase, src):
        c = [x for x in fr if x["phase"] == phase and x["input_source"] == src]
        return c[0] if c else None
    run = {"batch": batch, "run_id": ta.get("run_id"), "seed": res.get("seed"), "mode": (plan.get("link") or {}).get("mode"),
           "place_yaw_deg": (res.get("place_gt") or {}).get("yaw_deg"), "place_along_mm": 1000 * (res.get("place_gt") or {}).get("along_m", 0),
           "place_toward_mm": 1000 * (res.get("place_gt") or {}).get("toward_robot_m", 0),
           "pins_p": g.get("pins_p"), "pins_n": g.get("pins_n"), "released": res.get("released"),
           "plan_ai_used": (plan.get("link") or {}).get("used"),
           "recheck_used": (plan.get("recheck") or {}).get("used"), "recheck_reason": (plan.get("recheck") or {}).get("reason"),
           "recheck_change_deg": (plan.get("recheck") or {}).get("change_vs_plan_deg"),
           "target_alpha_deg": plan.get("target_alpha_deg"), "release_alpha_deg": rel.get("release_alpha_deg"),
           "release_angle_err_deg": rel.get("release_angle_err_deg_eval"), "release_pos_err_mm": rel.get("release_pos_err_mm_eval"),
           "entry_alpha_deg": entry, "splash_height_m": splash}
    for ph in ("plan", "release"):
        for src in ("scene_ray", "isaac_pins"):
            x = pick(ph, src)
            run[f"{ph}_{src}_status"] = x["status"] if x else None
            run[f"{ph}_{src}_true_psi"] = x["true_psi"] if x else None
            run[f"{ph}_{src}_est_psi"] = x["est_psi"] if x else None
            run[f"{ph}_{src}_cand_psi"] = x["candidate_psi"] if x else None
            for k_ in ("pos_status", "true_pos_y_mm", "true_pos_z_mm", "est_pos_y_mm", "est_pos_z_mm", "candidate_pos_y_mm",
                       "candidate_pos_z_mm"):
                run[f"{ph}_{src}_{k_}"] = x.get(k_) if x else None
    p0, p1 = pick("plan", "scene_ray"), pick("release", "scene_ray")
    run["slip_psi_plan_to_release_deg"] = (p1["true_psi"] - p0["true_psi"]) if (p0 and p1) else None
    return run, fr


runs, frames = [], []
for b in args.batches:
    for d in sorted(glob.glob(os.path.join(RCD, f"tai_{b}_s*_*"))):
        if not os.path.isdir(d):
            continue
        x = load_run(d, b)
        if x:
            runs.append(x[0]); frames += x[1]
for gd in args.gui:
    nj = os.path.join(gd, "newton", "result.json")
    x = load_run(os.path.join(gd, "isaac"), "gui", json.load(open(nj)) if os.path.exists(nj) else None)
    if x:
        runs.append(x[0]); frames += x[1]

with open(os.path.join(args.out, "frames_eval.csv"), "w", newline="") as f:
    w = csv.DictWriter(f, fieldnames=DOC_FIELDS + EXTRA)
    w.writeheader()
    for r in frames:
        w.writerow({k: r.get(k) for k in DOC_FIELDS + EXTRA})
rk = []
for r in runs:
    rk += [k for k in r if k not in rk]
with open(os.path.join(args.out, "runs.csv"), "w", newline="") as f:
    w = csv.DictWriter(f, fieldnames=rk)
    w.writeheader(); w.writerows(runs)


def acc(batch, phase, src):
    """seed 당 1 프레임, off 실행만."""
    rr = [r for r in runs if r["batch"] == batch and r["mode"] == "off" and r.get(f"{phase}_{src}_status")]
    est = [r for r in rr if r[f"{phase}_{src}_status"] == "estimate"]
    e = np.array([abs(r[f"{phase}_{src}_est_psi"] - r[f"{phase}_{src}_true_psi"]) for r in est])
    cand = [r for r in rr if r[f"{phase}_{src}_cand_psi"] is not None]
    ec = np.array([abs(r[f"{phase}_{src}_cand_psi"] - r[f"{phase}_{src}_true_psi"]) for r in cand])
    prior = np.array([abs(r[f"{phase}_{src}_true_psi"]) for r in rr])
    out = {"seeds": len(rr), "estimate": len(est), "abstain": len(rr) - len(est)}
    if len(e):
        out.update({"psi_abs_err_deg_mean": round(float(e.mean()), 2), "median": round(float(np.median(e)), 2),
                    "p90": round(float(np.percentile(e, 90)), 2), "max": round(float(e.max()), 2)})
    if len(ec):
        out["candidate_incl_abstain_psi_abs_err_mean"] = round(float(ec.mean()), 2)
    if len(prior):
        out["prior_zero_psi_abs_err_mean"] = round(float(prior.mean()), 2)
    return out


def pos_acc(batch, phase, src):
    """위치 모델: seed 당 1 프레임 (off 실행). 좌표별 채택률·채택 오차·후보 오차."""
    rr = [r for r in runs if r["batch"] == batch and r["mode"] == "off" and r.get(f"{phase}_{src}_pos_status")]
    out = {"seeds": len(rr), "status_counts": {}}
    for r in rr:
        out["status_counts"][r[f"{phase}_{src}_pos_status"]] = out["status_counts"].get(r[f"{phase}_{src}_pos_status"], 0) + 1
    for ax in ("y", "z"):
        acc_ = [abs(r[f"{phase}_{src}_est_pos_{ax}_mm"] - r[f"{phase}_{src}_true_pos_{ax}_mm"]) for r in rr
                if r.get(f"{phase}_{src}_est_pos_{ax}_mm") is not None]
        cand = [abs(r[f"{phase}_{src}_candidate_pos_{ax}_mm"] - r[f"{phase}_{src}_true_pos_{ax}_mm"]) for r in rr
                if r.get(f"{phase}_{src}_candidate_pos_{ax}_mm") is not None]
        out[f"{ax}_accepted"] = len(acc_)
        if acc_:
            out[f"{ax}_accepted_abs_err_mm_mean"] = round(float(np.mean(acc_)), 2)
            out[f"{ax}_accepted_abs_err_mm_p90"] = round(float(np.percentile(acc_, 90)), 2)
        if cand:
            out[f"{ax}_candidate_abs_err_mm_mean"] = round(float(np.mean(cand)), 2)
    gz = [r[f"{phase}_{src}_true_pos_z_mm"] for r in rr if r.get(f"{phase}_{src}_true_pos_z_mm") is not None]
    if gz:
        out["true_inward_z_mm_range"] = [round(float(min(gz)), 1), round(float(max(gz)), 1)]
    return out


def paired(batch):
    by = {}
    for r in runs:
        if r["batch"] == batch and r["release_angle_err_deg"] is not None:
            by.setdefault(r["seed"], {})[r["mode"]] = r
    pr = [(s, v["off"], v["psi"]) for s, v in sorted(by.items()) if "off" in v and "psi" in v]
    if not pr:
        return {"pairs": 0}
    a = np.array([[o["release_angle_err_deg"], p["release_angle_err_deg"], o["release_pos_err_mm"], p["release_pos_err_mm"]]
                  for _, o, p in pr])
    slip = [s for s, o, _ in pr if o.get("slip_psi_plan_to_release_deg") is not None and abs(o["slip_psi_plan_to_release_deg"]) > 3]
    return {"pairs": len(pr), "release_angle_err_deg_off_mean": round(float(a[:, 0].mean()), 2),
            "release_angle_err_deg_psi_mean": round(float(a[:, 1].mean()), 2),
            "release_angle_err_deg_off_median": round(float(np.median(a[:, 0])), 2),
            "release_angle_err_deg_psi_median": round(float(np.median(a[:, 1])), 2),
            "release_angle_err_deg_off_max": round(float(a[:, 0].max()), 2), "release_angle_err_deg_psi_max": round(float(a[:, 1].max()), 2),
            "release_pos_err_mm_off_mean": round(float(a[:, 2].mean()), 1), "release_pos_err_mm_psi_mean": round(float(a[:, 3].mean()), 1),
            "psi_better_count": int((a[:, 1] < a[:, 0] - 0.5).sum()), "psi_worse_count": int((a[:, 1] > a[:, 0] + 0.5).sum()),
            "seeds_with_inplane_slip_over_3deg_in_off_run": slip,
            "recheck_corrected_count": sum(bool(p.get("recheck_used")) for _, _, p in pr)}


summary = {"independent_unit": "seed (one grasp). Accuracy from AI-link-off runs, one frame per seed per phase",
           "position_estimate": (f"position model {TAI.pos_version} (sha256 {TAI.pos_sha256}) evaluated post hoc on the logged AI "
                                 "inputs; observation only, never used for motion" if TAI.pos_model is not None else "not implemented"),
           "ground_truth_use": "evaluation only; never in AI input records", "batches": {}}
for b in args.batches + (["gui"] if args.gui else []):
    summary["batches"][b] = {"runs": sum(r["batch"] == b for r in runs),
                             "accuracy_psi": {f"{ph}/{src}": acc(b, ph, src) for ph in ("plan", "release")
                                              for src in ("scene_ray", "isaac_pins")},
                             "position_model": {f"{ph}/{src}": pos_acc(b, ph, src) for ph in ("plan", "release")
                                                for src in ("scene_ray", "isaac_pins")},
                             "ai_link_off_vs_psi": paired(b)}
json.dump(summary, open(os.path.join(args.out, "summary.json"), "w"), indent=2, default=float)
print(json.dumps(summary, indent=2, default=float))

# ── 그림 ─────────────────────────────────────────────────────────────────────────────
import matplotlib  # noqa: E402
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
plt.rcParams.update({"font.family": ["Noto Sans CJK KR", "DejaVu Sans"], "axes.unicode_minus": False})

fig, axs = plt.subplots(1, 4, figsize=(21, 5.2))
mk = {"main": "o", "wideyaw": "s", "gui": "D"}
for ax, ph in zip(axs[:2], ("plan", "release")):
    for src, col in (("scene_ray", "#2563eb"), ("isaac_pins", "#dc2626")):
        for b in args.batches:
            rr = [r for r in runs if r["batch"] == b and r["mode"] == "off" and r.get(f"{ph}_{src}_cand_psi") is not None]
            e = [r for r in rr if r[f"{ph}_{src}_status"] == "estimate"]
            a_ = [r for r in rr if r[f"{ph}_{src}_status"] != "estimate"]
            ax.scatter([r[f"{ph}_{src}_true_psi"] for r in e], [r[f"{ph}_{src}_est_psi"] for r in e], c=col, marker=mk.get(b, "o"),
                       s=30, label=f"{src} · {b} · 추정 {len(e)}")
            ax.scatter([r[f"{ph}_{src}_true_psi"] for r in a_], [r[f"{ph}_{src}_cand_psi"] for r in a_], facecolors="none",
                       edgecolors=col, marker=mk.get(b, "o"), s=30, label=f"{src} · {b} · 보류 {len(a_)} (후보값)")
    lim = 25
    ax.plot([-lim, lim], [-lim, lim], "k--", lw=0.8)
    ax.set_xlim(-lim, lim); ax.set_ylim(-lim, lim)
    ax.set_xlabel("시뮬레이션 정답 ψ [deg] (평가 전용)"); ax.set_ylabel("AI ψ [deg]")
    ax.set_title({"plan": "같은 프레임: 들어 올린 뒤 계획 순간 (seed 당 1)", "release": "같은 프레임: 놓기 직전 (seed 당 1)"}[ph], fontsize=10)
    ax.legend(fontsize=6.5, loc="upper left"); ax.grid(alpha=0.3)
ax = axs[2]
for b in args.batches:
    by = {}
    for r in runs:
        if r["batch"] == b and r["release_angle_err_deg"] is not None:
            by.setdefault(r["seed"], {})[r["mode"]] = r["release_angle_err_deg"]
    pr = [(s, v["off"], v["psi"]) for s, v in sorted(by.items()) if "off" in v and "psi" in v]
    for s, o, p in pr:
        ax.plot([0, 1], [o, p], "-", color="#a1a1aa", lw=0.8)
    ax.scatter([0] * len(pr), [o for _, o, _ in pr], marker=mk.get(b, "o"), c="#71717a", label=f"{b}: AI 연결 off")
    ax.scatter([1] * len(pr), [p for _, _, p in pr], marker=mk.get(b, "o"), c="#ea580c", label=f"{b}: AI psi + 재확인")
ax.set_xticks([0, 1]); ax.set_xticklabels(["off (관찰만)", "psi (연결)"]); ax.set_xlim(-0.4, 1.4)
ax.set_ylabel("놓는 순간 판 자세 오차 vs 목표 [deg] (GT 평가)"); ax.set_title("AI 연결 효과 (같은 seed 짝 비교)", fontsize=10)
ax.legend(fontsize=7); ax.grid(alpha=0.3)
ax = axs[3]
ax.axis("off")
lines = []
for b, v in summary["batches"].items():
    lines.append(f"[{b}] runs {v['runs']}")
    for k, a in v["accuracy_psi"].items():
        if a.get("seeds"):
            lines.append(f" {k:22s} 추정 {a['estimate']}/{a['seeds']}  |e| 평균 {a.get('psi_abs_err_deg_mean', '--')}° "
                         f"(사전 0 사용 시 {a.get('prior_zero_psi_abs_err_mean', '--')}°)")
    p = v["ai_link_off_vs_psi"]
    if p.get("pairs"):
        lines.append(f" 놓는 순간 각도 오차 평균 off {p['release_angle_err_deg_off_mean']}° → psi {p['release_angle_err_deg_psi_mean']}° "
                     f"(최대 {p['release_angle_err_deg_off_max']}° → {p['release_angle_err_deg_psi_max']}°)")
        lines.append(f"  좋아짐 {p['psi_better_count']} / 나빠짐 {p['psi_worse_count']} / 쌍 {p['pairs']}, 재확인 보정 {p['recheck_corrected_count']} 회")
    lines.append("")
lines += [f"파지 위치: {TAI.pos_version or '미구현'} (관찰 전용, position_comparison.png)." if TAI.pos_model is not None
          else "파지 위치 추정: 미구현.", "독립 표본 = seed. 정답은 평가 전용.", "센서: scene_ray = 장면 상대자세 → 모델 합성 센서,",
          "isaac_pins = PhysX 핀 관절 (모델 학습 범위 밖 간격).", "사전 0 = AI 없이 ψ=0 으로 둘 때의 오차 (비교 기준)."]
ax.text(0, 1, "\n".join(lines), va="top", fontsize=8, family=["Noto Sans CJK KR"])
fig.suptitle("촉각 각도 AI (server_long_edge) ↔ Isaac 용해로 투입 데모 — 시뮬레이션 데이터 (실물/실로봇 검증 아님)", fontsize=12)
fig.tight_layout()
fig.savefig(os.path.join(args.out, "comparison.png"), dpi=100)

# 같은 프레임 정답 vs AI 위치 (seed 당 계획/놓기 직전 프레임, off 실행)
fp, axp = plt.subplots(1, 3, figsize=(17, 4.8))
for j, (ph, src) in enumerate((("plan", "scene_ray"), ("release", "scene_ray"), ("plan", "isaac_pins"))):
    ax = axp[j]
    rr = [r for r in runs if r["mode"] == "off" and r.get(f"{ph}_{src}_pos_status")]
    ok = [r for r in rr if r.get(f"{ph}_{src}_est_pos_z_mm") is not None]
    no = [r for r in rr if r.get(f"{ph}_{src}_est_pos_z_mm") is None]
    ax.scatter([r[f"{ph}_{src}_true_pos_z_mm"] for r in ok], [r[f"{ph}_{src}_est_pos_z_mm"] for r in ok], c="#2563eb", s=30,
               label=f"z 채택 {len(ok)}")
    ax.scatter([r[f"{ph}_{src}_true_pos_z_mm"] for r in no], [-12] * len(no), marker="x", c="#f97316", s=30,
               label=f"z 보류 {len(no)} (아래 줄에 표시)")
    ya = sum(r.get(f"{ph}_{src}_est_pos_y_mm") is not None for r in rr)
    ax.plot([-10, 22], [-10, 22], "k--", lw=0.8)
    ax.set_xlim(-12, 22); ax.set_ylim(-14, 22)
    ax.set_xlabel("시뮬레이션 정답 안쪽 z [mm] (평가 전용)"); ax.set_ylabel("AI position_mm.inward_z [mm]")
    ax.set_title(f"{ph} 프레임 · {src} — y(긴 변) 채택 {ya}/{len(rr)}", fontsize=10)
    ax.legend(fontsize=8); ax.grid(alpha=0.3)
fp.suptitle(f"파지 위치 모델 {TAI.pos_version}: 같은 프레임 정답 vs AI (seed 당 1 프레임, AI 연결 off 실행). "
            "position_mm 만 사용 (candidate 미사용). 관찰 전용 — 로봇 이동에 쓰지 않음", fontsize=10)
fp.tight_layout()
fp.savefig(os.path.join(args.out, "position_comparison.png"), dpi=100)

for d in args.timeline:
    ev = os.path.join(d, "tactile_eval.csv")
    if not os.path.exists(ev):
        continue
    rr = list(csv.DictReader(open(ev)))
    f2, ax2 = plt.subplots(figsize=(11, 4))
    for src, col in (("scene_ray", "#2563eb"), ("isaac_pins", "#dc2626")):
        x = [r for r in rr if r["input_source"] == src]
        ax2.plot([float(r["t_sim"]) for r in x], [float(r["true_psi_deg"]) for r in x], "-", color="#16a34a", lw=2,
                 label="시뮬레이션 정답 ψ (평가 전용)" if src == "scene_ray" else None)
        e = [r for r in x if r["status"] == "estimate"]
        a_ = [r for r in x if r["status"] != "estimate" and r["candidate_psi_deg"]]
        ax2.scatter([float(r["t_sim"]) for r in e], [float(r["est_psi_deg"]) for r in e], s=14, c=col, label=f"AI ψ · {src} · 추정")
        ax2.scatter([float(r["t_sim"]) for r in a_], [float(r["candidate_psi_deg"]) for r in a_], s=14, facecolors="none",
                    edgecolors=col, label=f"AI ψ · {src} · 보류(후보값)")
    ph = [(float(r["t_sim"]), r["phase"]) for r in rr if r["input_source"] == "scene_ray"]
    last = None
    for tt, p in ph:
        if p != last:
            ax2.axvline(tt, color="#d4d4d8", lw=0.8)
            ax2.text(tt + 0.01, 0.97, p, fontsize=7, rotation=90, va="top", transform=ax2.get_xaxis_transform(), color="#52525b")
            last = p
    ax2.set_xlabel("t_sim [s]"); ax2.set_ylabel("ψ [deg]"); ax2.grid(alpha=0.3); ax2.legend(fontsize=7, loc="lower left")
    ax2.set_title(f"프레임별 정답 vs AI ψ (같은 frame_id) — {os.path.relpath(d, ROOT)}", fontsize=10)
    f2.tight_layout()
    _nm = os.path.basename(os.path.normpath(d))
    if _nm == "isaac":                                            # GUI 보관 폴더: 상위 폴더 이름으로
        _nm = os.path.basename(os.path.dirname(os.path.normpath(d)))
    f2.savefig(os.path.join(args.out, f"timeline_{_nm}.png"), dpi=100)
print("saved", args.out)
