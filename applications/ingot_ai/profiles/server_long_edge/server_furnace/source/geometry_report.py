"""
기하 평면·모서리 추정기(aaa369b) vs 학습 모델 비교 정리. 정답은 평가 전용 파일에서만 읽는다.

  ~/venvs/furnace_newton/bin/python isaac/furnace/geometry_report.py
입력: output/furnace/tactile_ai/geometry/*.jsonl (단일 파지, run_geometry_observer --runs)
      output/furnace/tactile_ai/report/frames_eval.csv (같은 frame 의 정답 + 학습 모델 추정)
      output/furnace/tactile_ai/geometry/fixture/*.jsonl + robot_charge_demo/<run>/fixture_probe/truth_evaluation_only.json
출력: output/furnace/tactile_ai/geometry_report/{single_frames.csv, fixture_compare.csv, summary.json, single.png, fixture.png}
채택(accepted) = 모델이 숫자로 낸 값 (position_mm / angles_deg). 후보(candidate) 오차는 디버그 참고용으로만 따로 적는다.
"""
import csv
import glob
import json
import os

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
T = os.path.join(ROOT, "output", "furnace", "tactile_ai")
OUT = os.path.join(T, "geometry_report")
os.makedirs(OUT, exist_ok=True)
K = ("in_plane_psi_deg", "tilt_beta_deg", "tilt_gamma_deg")


def f(x):
    try:
        return float(x)
    except (TypeError, ValueError):
        return None


def stat(v):
    v = [abs(x) for x in v if x is not None]
    return {"n": len(v), "mean": round(float(np.mean(v)), 2) if v else None, "max": round(float(np.max(v)), 2) if v else None}


# ── 단일 파지 ─────────────────────────────────────────────────────────────────────
ev = {(r["run_id"], int(r["frame_id"]), r["input_source"]): r for r in csv.DictReader(open(os.path.join(T, "report", "frames_eval.csv")))}
single = []
for fn in sorted(glob.glob(os.path.join(T, "geometry", "*.jsonl"))):
    for line in open(fn):
        x = json.loads(line)
        e = ev.get((x["run_id"], x["frame_id"], x["input_source"]))
        if e is None:
            continue
        g = x["result"]
        ga, gp = g.get("angles_deg") or {}, g.get("position_mm") or {}
        ca, cp = g.get("candidate_angles_deg") or {}, g.get("candidate_position_mm") or {}
        tp = {"psi": f(e["true_psi"]), "y": f(e["true_pos_y_mm"]), "z": f(e["true_pos_z_mm"])}
        single.append({"run": os.path.basename(fn)[:-6], "run_id": x["run_id"], "frame_id": x["frame_id"], "phase": x["phase"],
                       "t_sim": x["t_sim"], "input_source": x["input_source"], "geometry_status": g.get("status"),
                       "geometry_reasons": ";".join(g.get("reasons", [])), "geometry_s": x["compute_s"],
                       "true_psi": tp["psi"], "true_y": tp["y"], "true_z": tp["z"],
                       "geo_psi": ga.get(K[0]), "geo_y": gp.get("along_edge_y"), "geo_z": gp.get("inward_z"),
                       "geo_cand_psi": ca.get(K[0]), "geo_cand_y": cp.get("along_edge_y"), "geo_cand_z": cp.get("inward_z"),
                       "geo_rmse_mm": g.get("residual_rmse_mm"),
                       "learned_angle_status": e["status"], "learned_psi": f(e["est_psi"]),
                       "learned_pos_status": e.get("pos_status"), "learned_y": f(e.get("est_pos_y_mm")), "learned_z": f(e.get("est_pos_z_mm"))})
keys = list(single[0].keys())
with open(os.path.join(OUT, "single_frames.csv"), "w", newline="") as fh:
    w = csv.DictWriter(fh, fieldnames=keys); w.writeheader(); w.writerows(single)


def err(rows, a, b):
    return [r[a] - r[b] for r in rows if r[a] is not None and r[b] is not None]


summ = {"single_grasp": {}, "fixture": {}, "notes": [
    "observation only; no model output (accepted or candidate) was used for robot motion",
    "independent unit: single grasp = seed (plan/release frames reported separately); fixture = seed (one 7-probe trial)",
    "scene_ray = synthetic sensor from the scene's true relative pose (gap 27 mm demo reference); isaac_pins = PhysX pin joints (gap ~31 mm)",
    "candidate errors are debug-only references"]}
for src in ("scene_ray", "isaac_pins"):
    for ph in ("plan", "release"):
        rr = [r for r in single if r["input_source"] == src and r["phase"] == ph and r["run"].startswith("tai_")]
        if not rr:
            continue
        st = {}
        for r in rr:
            st[r["geometry_status"]] = st.get(r["geometry_status"], 0) + 1
        summ["single_grasp"][f"{src}/{ph}"] = {
            "frames(seeds, AI-off batch runs)": len(rr), "geometry_status": st,
            "geometry_psi_accepted_abs_err": stat(err(rr, "geo_psi", "true_psi")),
            "geometry_z_accepted_abs_err": stat(err(rr, "geo_z", "true_z")),
            "geometry_y_accepted_abs_err": stat(err(rr, "geo_y", "true_y")),
            "geometry_candidate_psi_abs_err(debug)": stat(err(rr, "geo_cand_psi", "true_psi")),
            "learned_psi_accepted_abs_err": stat(err(rr, "learned_psi", "true_psi")),
            "learned_z_accepted_abs_err": stat(err(rr, "learned_z", "true_z")),
            "learned_y_accepted_abs_err": stat(err(rr, "learned_y", "true_y")),
            "geometry_compute_s_mean": round(float(np.mean([r["geometry_s"] for r in rr])), 2)}

# ── 지그 다중 측정 ───────────────────────────────────────────────────────────────────
fx = []
for fn in sorted(glob.glob(os.path.join(T, "geometry", "fixture", "*.jsonl"))):
    run = os.path.basename(fn)[:-6]
    tj = os.path.join(ROOT, "output", "furnace", "robot_charge_demo", run, "fixture_probe", "truth_evaluation_only.json")
    if not os.path.exists(tj):
        continue
    tr = json.load(open(tj))
    t0 = tr["first_probe_truth"]
    ty, tz = t0["projected_grasp_mm"][1], t0["projected_grasp_mm"][2]
    for line in open(fn):
        x = json.loads(line)
        for meth, res, sec in (("learned", x["learned_position"], x["learned_s"]), ("geometry", x["geometry"], x["geometry_s"])):
            pos, cand = res.get("position_mm") or {}, res.get("candidate_position_mm") or {}
            ang = (x.get("learned_angle") or {}).get("angles_deg") if meth == "learned" else res.get("angles_deg")
            y, z = pos.get("along_edge_y"), pos.get("inward_z")
            fx.append({"run": run, "seed": tr["seed"], "input_source": x["input_source"], "probes": x["probes"], "method": meth,
                       "status": res.get("status"), "reasons": ";".join(res.get("reasons", []))[:200], "compute_s": sec,
                       "true_y": ty, "true_z": tz, "true_psi": t0["angles_deg"][K[0]], "gripper_inplane_deg_gt": tr["gripper_inplane_deg_gt"],
                       "y": y, "z": z, "y_err": None if y is None else y - ty, "z_err": None if z is None else z - tz,
                       "cand_y_err": None if cand.get("along_edge_y") is None else cand["along_edge_y"] - ty,
                       "cand_z_err": None if cand.get("inward_z") is None else cand["inward_z"] - tz,
                       "angles_accepted": ang is not None,
                       "psi_err": None if not ang else ang[K[0]] - t0["angles_deg"][K[0]],
                       "beta_err": None if not ang else ang[K[1]] - t0["angles_deg"][K[1]],
                       "gamma_err": None if not ang else ang[K[2]] - t0["angles_deg"][K[2]]})
if fx:
    with open(os.path.join(OUT, "fixture_compare.csv"), "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=list(fx[0].keys())); w.writeheader(); w.writerows(fx)
    for src in ("scene_ray", "isaac_pins"):
        for meth in ("learned", "geometry"):
            for n in (1, 3, 7):
                rr = [r for r in fx if r["input_source"] == src and r["method"] == meth and r["probes"] == n]
                if not rr:
                    continue
                both = [r for r in rr if r["y"] is not None and r["z"] is not None]
                summ["fixture"][f"{src}/{meth}/n{n}"] = {
                    "trials": len(rr), "status": {s: sum(r["status"] == s for r in rr) for s in sorted({r["status"] for r in rr})},
                    "y_accepted": sum(r["y"] is not None for r in rr), "z_accepted": sum(r["z"] is not None for r in rr),
                    "both_accepted": len(both),
                    "y_abs_err": stat([r["y_err"] for r in rr]), "z_abs_err": stat([r["z_err"] for r in rr]),
                    "both_2d_err_mean": round(float(np.mean([np.hypot(r["y_err"], r["z_err"]) for r in both])), 2) if both else None,
                    "candidate_y_abs_err(debug)": stat([r["cand_y_err"] for r in rr]),
                    "candidate_z_abs_err(debug)": stat([r["cand_z_err"] for r in rr]),
                    "angles_accepted": sum(r["angles_accepted"] for r in rr), "psi_abs_err": stat([r["psi_err"] for r in rr]),
                    "compute_s_mean": round(float(np.mean([r["compute_s"] for r in rr])), 2)}
json.dump(summ, open(os.path.join(OUT, "summary.json"), "w"), indent=2, default=float)
print(json.dumps(summ, indent=1, default=float)[:6000])

# ── 그림 ─────────────────────────────────────────────────────────────────────────────
import matplotlib  # noqa: E402
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
plt.rcParams.update({"font.family": ["Noto Sans CJK KR", "DejaVu Sans"], "axes.unicode_minus": False})
fig, axs = plt.subplots(1, 2, figsize=(14, 5))
rr = [r for r in single if r["input_source"] == "scene_ray" and r["run"].startswith("tai_")]
for ax, (key, lab, lim) in zip(axs, (("psi", "ψ [deg]", 30), ("z", "안쪽 z [mm]", 12))):
    gacc = [r for r in rr if r[f"geo_{key}"] is not None]
    gab = [r for r in rr if r[f"geo_{key}"] is None and r[f"geo_cand_{key}"] is not None]
    lacc = [r for r in rr if r[f"learned_{key}"] is not None]
    ax.scatter([r[f"true_{key}"] for r in lacc], [r[f"learned_{key}"] for r in lacc], c="#2563eb", s=24, label=f"학습 모델 채택 {len(lacc)}")
    ax.scatter([r[f"true_{key}"] for r in gacc], [r[f"geo_{key}"] for r in gacc], c="#c026d3", marker="D", s=26,
               label=f"기하 모델 채택 {len(gacc)}")
    ax.scatter([r[f"true_{key}"] for r in gab], [r[f"geo_cand_{key}"] for r in gab], facecolors="none", edgecolors="#c026d3",
               marker="D", s=22, label=f"기하 보류 {len(gab)} (후보값, 디버그)")
    ax.plot([-lim, lim], [-lim, lim], "k--", lw=0.8); ax.set_xlim(-lim, lim); ax.set_ylim(-lim, lim)
    ax.set_xlabel(f"시뮬레이션 정답 {lab} (평가 전용)"); ax.set_ylabel(f"추정 {lab}"); ax.grid(alpha=0.3); ax.legend(fontsize=8)
    ax.set_title(f"단일 파지 · 같은 프레임 · scene_ray 입력 ({len(rr)} 프레임 = 20 seed × 계획/놓기 직전)", fontsize=9)
fig.suptitle("기하 평면·모서리 추정기 (aaa369b) vs 학습 모델 — 저장된 합성 입력, 관찰 전용 (시뮬레이션)", fontsize=11)
fig.tight_layout(); fig.savefig(os.path.join(OUT, "single.png"), dpi=100)

if fx:
    fig, axs = plt.subplots(1, 3, figsize=(18, 5))
    for meth, col, mk in (("learned", "#2563eb", "o"), ("geometry", "#c026d3", "D")):
        rr = [r for r in fx if r["input_source"] == "scene_ray" and r["method"] == meth]
        ns = (1, 3, 7)
        axs[0].plot(ns, [sum(r["y"] is not None and r["z"] is not None for r in rr if r["probes"] == n) for n in ns], mk + "-", c=col,
                    label=f"{meth}: y·z 둘 다 채택")
        axs[0].plot(ns, [sum(r["z"] is not None for r in rr if r["probes"] == n) for n in ns], mk + ":", c=col, label=f"{meth}: z 채택")
        for j, (k, lab) in enumerate((("y", "긴 변 y"), ("z", "안쪽 z"))):
            for n in ns:
                e = [abs(r[f"{k}_err"]) for r in rr if r["probes"] == n and r[f"{k}_err"] is not None]
                axs[j + 1].scatter([n + (0.12 if meth == "geometry" else -0.12)] * len(e), e, c=col, marker=mk, s=24,
                                   label=f"{meth}" if n == 1 else None)
            axs[j + 1].set_title(f"채택한 {lab} 의 절대 오차 (scene_ray, 시행별)", fontsize=10)
    nt = len({r["run"] for r in fx})
    axs[0].set_title(f"채택 횟수 / 시행 {nt} (scene_ray 입력)", fontsize=10); axs[0].set_xticks([1, 3, 7]); axs[0].legend(fontsize=7)
    for a in axs[1:]:
        a.set_xticks([1, 3, 7]); a.set_xlabel("측정 횟수"); a.set_ylabel("|오차| [mm]"); a.grid(alpha=0.3); a.legend(fontsize=8)
    axs[0].set_xlabel("측정 횟수"); axs[0].grid(alpha=0.3)
    fig.suptitle("지그 고정 잉곳 다중 측정 (첫 파지 기준 0,+48,−48,+96,−96,+144,−144 mm, 명령 이동량) — Isaac 시뮬레이션, 관찰 전용. "
                 "isaac_pins 입력(간격 ≈31 mm)은 두 모델 모두 보류", fontsize=10)
    fig.tight_layout(); fig.savefig(os.path.join(OUT, "fixture.png"), dpi=100)
print("saved", OUT)
