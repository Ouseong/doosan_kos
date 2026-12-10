"""
같은 seed·같은 이송 조건의 AI 끔/켬 비교 정리 (run_release_compare_batch.sh 결과). 정답은 평가에만 쓴다.
  ~/venvs/furnace_newton/bin/python isaac/furnace/release_compare_report.py --names slow_wide slow_main
출력: output/furnace/tactile_ai/release_compare/report/{pairs.csv, summary.json, compare.png}
"""
import argparse
import csv
import json
import os

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
RC = os.path.join(ROOT, "output", "furnace", "tactile_ai", "release_compare")
RCD = os.path.join(ROOT, "output", "furnace", "robot_charge_demo")
ap = argparse.ArgumentParser()
ap.add_argument("--names", nargs="+", default=["slow_wide", "slow_main"])
args = ap.parse_args()
OUT = os.path.join(RC, "report")
os.makedirs(OUT, exist_ok=True)


def rj(p):
    try:
        return json.load(open(p))
    except Exception:
        return None


def sane(cm):
    """Newton 발산(수치 폭주) 은 결과에서 빼고 따로 표시한다: 도가니 높이(70 cm) 를 넘는 splash 는 물리적으로 불가능."""
    return cm if cm is not None and np.isfinite(cm) and cm < 100 else None


def run_row(name, seed, mode):
    tag = f"rc_{name}_s{seed}_{mode}"
    res = rj(os.path.join(RCD, tag, "result.json"))
    if not res:
        return None
    ta = res.get("tactile_ai") or {}
    plan, rel = ta.get("plan") or {}, ta.get("release") or {}
    ev = list(csv.DictReader(open(os.path.join(RCD, tag, "tactile_eval.csv"))))
    sr = [r for r in ev if r["input_source"] == "scene_ray"]
    p0 = [r for r in sr if r["phase"] == "plan"]
    p1 = [r for r in sr if r["phase"] == "release"]
    slip = (float(p1[0]["true_psi_deg"]) - float(p0[0]["true_psi_deg"])) if (p0 and p1) else None
    st = res.get("release_state") or {}
    na, npl = rj(os.path.join(RC, f"{tag}_newton_actual.json")), rj(os.path.join(RC, f"{tag}_newton_plan.json"))
    rc = plan.get("recheck") or {}
    return {"name": name, "seed": seed, "mode": mode, "speed": res.get("speed"), "drive_s": res.get("drive_s"),
            "place_yaw_deg": (res.get("place_gt") or {}).get("yaw_deg"),
            "plan_ai_used": (plan.get("link") or {}).get("used"),
            "recheck_used": rc.get("used"), "recheck_reason": rc.get("reason"),
            "recheck_latest_status": (rc.get("decision") or {}).get("latest_status"),
            "recheck_used_frames": (rc.get("decision") or {}).get("used_frames"),
            "release_angle_err_deg": rel.get("release_angle_err_deg_eval"), "release_pos_err_mm": rel.get("release_pos_err_mm_eval"),
            "target_alpha_deg": rel.get("target_alpha_deg"), "release_alpha_deg": rel.get("release_alpha_deg"),
            "slip_inplane_psi_deg": slip, "slip_during_transport_mm": res.get("slip_during_transport_mm"),
            "release_lin_speed_m_s": float(np.linalg.norm(st["lin_vel"])) if st.get("lin_vel") else None,
            "release_ang_speed_rad_s": float(np.linalg.norm(st["ang_vel"])) if st.get("ang_vel") else None,
            "splash_actual_cm": sane(na["metrics"]["max_splash_height"] * 100) if na else None,
            "splash_plan_cm": sane(npl["metrics"]["max_splash_height"] * 100) if npl else None,
            "newton_diverged": [k for k, v in (("actual", na), ("plan", npl)) if v and sane(v["metrics"]["max_splash_height"] * 100) is None],
            "above_mass_actual_g": na["metrics"]["above_surface_mass_peak"] * 1000 if na else None,
            "over_rim_actual_g": na["metrics"]["over_rim_mass_peak"] * 1000 if na else None,
            "entry_alpha_actual_deg": (na.get("entry") or {}).get("alpha_deg") if na else None,
            "entry_alpha_plan_deg": (npl.get("entry") or {}).get("alpha_deg") if npl else None}


rows = []
for name in args.names:
    pre = f"rc_{name}_s"
    seeds = sorted({f[len(pre):].split("_")[0] for f in os.listdir(RC) if f.startswith(pre) and f.endswith("_release.json")})
    for s in seeds:
        for m in ("off", "psi"):
            r = run_row(name, int(s), m)
            if r:
                rows.append(r)
with open(os.path.join(OUT, "pairs.csv"), "w", newline="") as f:
    w = csv.DictWriter(f, fieldnames=list(rows[0].keys())); w.writeheader(); w.writerows(rows)


def pair(name):
    by = {}
    for r in rows:
        if r["name"] == name:
            by.setdefault(r["seed"], {})[r["mode"]] = r
    return [(s, v["off"], v["psi"]) for s, v in sorted(by.items()) if "off" in v and "psi" in v]


def mstat(v):
    v = [x for x in v if x is not None]
    return {"n": len(v), "mean": round(float(np.mean(v)), 2), "median": round(float(np.median(v)), 2), "max": round(float(np.max(v)), 2)} if v else None


summ = {"condition": "same seed, same transport (speed/drive_s), AI off vs psi; Newton from the ACTUAL release state (pos, quat, lin/ang vel) "
                     "and separately from the planned pose", "names": {}}
for name in args.names:
    pr = pair(name)
    if not pr:
        continue
    d = {"pairs": len(pr), "speed": pr[0][1]["speed"], "drive_s": pr[0][1]["drive_s"]}
    for k in ("release_angle_err_deg", "release_pos_err_mm", "slip_inplane_psi_deg", "splash_actual_cm", "splash_plan_cm",
              "release_ang_speed_rad_s", "release_lin_speed_m_s"):
        for m, i in (("off", 1), ("psi", 2)):
            vals = [abs(p[i][k]) if (k == "slip_inplane_psi_deg" and p[i][k] is not None) else p[i][k] for p in pr]
            d[f"{k}_{m}"] = mstat(vals)
    e = [(p[1]["release_angle_err_deg"], p[2]["release_angle_err_deg"]) for p in pr]
    d["psi_better_count"] = sum(b < a - 0.5 for a, b in e)
    d["psi_worse_count"] = sum(b > a + 0.5 for a, b in e)
    d["slip_over_3deg_seeds"] = {m: [p[0] for p in pr if p[i]["slip_inplane_psi_deg"] is not None and abs(p[i]["slip_inplane_psi_deg"]) > 3]
                                 for m, i in (("off", 1), ("psi", 2))}
    d["newton_diverged"] = [(p[0], m, p[i]["newton_diverged"]) for p in pr for m, i in (("off", 1), ("psi", 2)) if p[i]["newton_diverged"]]
    d["recheck"] = [{"seed": p[0], "used": p[2]["recheck_used"], "reason": p[2]["recheck_reason"], "latest": p[2]["recheck_latest_status"]}
                    for p in pr]
    summ["names"][name] = d
json.dump(summ, open(os.path.join(OUT, "summary.json"), "w"), indent=2, default=float)
print(json.dumps(summ, indent=1, default=float)[:5000])

import matplotlib  # noqa: E402
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
plt.rcParams.update({"font.family": ["Noto Sans CJK KR", "DejaVu Sans"], "axes.unicode_minus": False})
fig, axs = plt.subplots(1, 3, figsize=(18, 5.2))
mk = {"slow_wide": "s", "slow_main": "o"}
for name in args.names:
    pr = pair(name)
    for j, (k, lab) in enumerate((("release_angle_err_deg", "놓는 순간 전체 자세 오차 [deg]"), ("slip_inplane_psi_deg", "이송 중 면내 미끄러짐 |Δψ| [deg]"),
                                  ("splash_actual_cm", "splash 최대 높이 [cm] (Newton, 실제 놓기 상태)"))):
        ax = axs[j]
        for s, o, p in pr:
            a, b = o[k], p[k]
            if a is None or b is None:
                continue
            a, b = (abs(a), abs(b)) if j == 1 else (a, b)
            ax.plot([0, 1], [a, b], "-", color="#a1a1aa", lw=0.8)
            ax.scatter([0, 1], [a, b], c=["#71717a", "#ea580c"], marker=mk.get(name, "o"), s=30)
            if j == 2:
                ax.scatter([0.08, 1.08], [o["splash_plan_cm"], p["splash_plan_cm"]], facecolors="none", edgecolors="#2563eb",
                           marker=mk.get(name, "o"), s=26)
        ax.set_title(lab, fontsize=10); ax.set_xticks([0, 1]); ax.set_xticklabels(["AI 끔", "AI 켬 (psi + 재확인)"]); ax.set_xlim(-0.4, 1.4)
        ax.grid(alpha=0.3)
axs[0].scatter([], [], c="#71717a", marker="s", label="yaw ±12° (wide)"); axs[0].scatter([], [], c="#71717a", marker="o", label="yaw ±4° (main)")
axs[0].legend(fontsize=8)
axs[2].scatter([], [], facecolors="none", edgecolors="#2563eb", label="계획 자세로 계산 (참고)"); axs[2].legend(fontsize=8)
sp = rows[0]["speed"]; ds = rows[0]["drive_s"]
fig.suptitle(f"같은 seed·같은 이송 조건 (팔 속도 ×{sp}, 4 m 주행 {ds} s) AI 끔/켬 — Isaac PhysX + Newton (실제 놓기 상태 초기 조건). "
             "시뮬레이션, 정답은 평가 전용", fontsize=10)
fig.tight_layout(); fig.savefig(os.path.join(OUT, "compare.png"), dpi=100)
print("saved", OUT)
