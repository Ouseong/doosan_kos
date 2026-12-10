"""
발표용 V4: Newton splash 비교 영상 (선택 후보 vs splash 가 가장 큰 후보). sweep 과 같은 조건으로 다시 계산해 나란히 그린다.
  ~/venvs/furnace_newton/bin/python isaac/furnace/make_splash_compare_video.py --out output/furnace/tactile_ai/media/V4_splash_compare.mp4
조건 = output/furnace/angle_sweep/ingot_al_k2 (dx 18 mm, 150 iters, 1.3 s, 정지 상태로 놓기, 높이 = 각도별 로봇 최대, 중심에서 0.15 m).
실물 용탕 예측 아님 (등온 MPM, subgrid_thickness_k=2 조정값).
"""
import argparse
import csv
import os
import subprocess
import sys
import tempfile

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, os.path.join(HERE, "sim"))
sys.path.insert(0, HERE)

ap = argparse.ArgumentParser()
ap.add_argument("--sweep", default=os.path.join(ROOT, "output", "furnace", "angle_sweep", "ingot_al_k2", "sweep.csv"))
ap.add_argument("--overlay", default=os.path.join(HERE, "config", "ingot_floor.yaml"))
ap.add_argument("--out", required=True)
ap.add_argument("--voxel", type=float, default=0.018)
ap.add_argument("--iters", type=int, default=150)
ap.add_argument("--duration", type=float, default=1.3)
ap.add_argument("--slow", type=float, default=4.0, help="재생 배율 (4 = 4 배 느리게)")
args = ap.parse_args()

import matplotlib  # noqa: E402
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.patches import Polygon, Rectangle  # noqa: E402
import yaml  # noqa: E402
from scipy.spatial.transform import Rotation as Rot  # noqa: E402

from fluid_backend import DropSpec, PlateFluidSim, quat_rotate  # noqa: E402
from run_fluid_plate_test import load_cfg  # noqa: E402
from splash_metrics import CylinderVessel, SplashAccumulator  # noqa: E402

plt.rcParams.update({"font.family": ["Noto Sans CJK KR", "DejaVu Sans"], "axes.unicode_minus": False})
cfg = load_cfg(os.path.join(HERE, "config", "default.yaml"), "low")
for k, v in (yaml.safe_load(open(args.overlay)) or {}).items():
    cfg.setdefault(k, {}).update(v) if isinstance(v, dict) else cfg.__setitem__(k, v)
F = cfg["furnace"]
R, H, MELT, WT = F["crucible_inner_d_m"] / 2, F["crucible_depth_m"], F["melt_depth_m"], F["wall_thickness_m"]
L, W, T = cfg["plate"]["size_m"]
rows = [r for r in csv.DictReader(open(args.sweep)) if r.get("entry_wall_contact") != "True"]
rows.sort(key=lambda r: (round(float(r["above_surface_mass_peak"]), 3), float(r["max_splash_height"])))
cases = [("선택 후보 (splash 최소)", rows[0]), ("splash 최대 후보 (sweep 점수 기준)", rows[-1])]


def plate_R(ph, th):
    return Rot.from_euler("x", -th, degrees=True) * Rot.from_euler("x", 90, degrees=True) * Rot.from_euler("z", ph, degrees=True)


sims = []
for title, r in cases:
    ph, th, h, off = float(r["inplane_deg"]), float(r["tilt_deg"]), float(r["height_m"]), float(r["offset_m"])
    Rp = plate_R(ph, th)
    cz = Rp.apply(np.array([[a * L / 2, b * W / 2, c * T / 2] for a in (-1, 1) for b in (-1, 1) for c in (-1, 1)]))[:, 2].min()
    drop = DropSpec(mode="free_drop", pos=(-off, 0.0, MELT + h - float(cz)), quat=tuple((Rot.from_euler("z", -90, degrees=True) * Rp).as_quat()))
    sim = PlateFluidSim(cfg, drop, voxel=args.voxel, max_iterations=args.iters)
    mass = sim.fmodel.particle_mass.numpy()
    acc = SplashAccumulator(CylinderVessel(radius=R, rim_z=H, wall=WT, tol=0.5 * sim.voxel), mass, surface_z0=MELT)
    idx = np.random.default_rng(0).choice(len(mass), size=min(40000, len(mass)), replace=False)
    fr, peak = [], 0.0
    for _ in range(int(round(args.duration * sim.fps))):
        sim.step()
        x = sim.fs.particle_q.numpy()
        acc.update(sim.t, x, sim.fs.particle_qd.numpy())
        now = acc.series["max_z"][-1] - MELT
        peak = max(peak, now)
        p, q, _, _ = sim.plate_state()
        fr.append((x[idx][:, [0, 2]].astype(np.float32), p.copy(), q.copy(), now, peak))
    m = acc.summary()
    sims.append({"title": title, "row": r, "frames": fr, "metrics": m, "alpha": 90 - th, "inplane": ph, "h": h})
    print(f"[V4] {title}: α {90 - th:.0f}° 면내 {ph:.0f}° h {h:.2f} m → max {m['max_splash_height'] * 100:.2f} cm, "
          f"액면 위 질량 {m['above_surface_mass_peak'] * 1000:.0f} g", flush=True)


def hull(P):
    P = sorted(map(tuple, P))

    def half(seq):
        h = []
        for p in seq:
            while len(h) >= 2 and ((h[-1][0] - h[-2][0]) * (p[1] - h[-2][1]) - (h[-1][1] - h[-2][1]) * (p[0] - h[-2][0])) <= 0:
                h.pop()
            h.append(p)
        return h
    lo, up = half(P), half(list(reversed(P)))
    return np.array(lo[:-1] + up[:-1])


tmp = tempfile.mkdtemp(prefix="v4_")
fig, axs = plt.subplots(1, 2, figsize=(12.8, 7.2), dpi=100, facecolor="white")
n = len(sims[0]["frames"])
for k in range(n):
    for ax, s in zip(axs, sims):
        ax.cla(); ax.set_facecolor("white"); ax.set_aspect("equal"); ax.axis("off")
        ax.set_xlim(-R - WT - 0.05, R + WT + 0.05); ax.set_ylim(MELT - 0.25, H + 0.35)
        ax.add_patch(Rectangle((-R - WT, -WT), 2 * (R + WT), H + WT, fc="#d6d3d1", ec="#57534e", lw=1.5))
        ax.add_patch(Rectangle((-R, 0), 2 * R, H + 0.02, fc="#fafaf9", ec="none"))
        xs, p, q, now, pk = s["frames"][k]
        ax.scatter(xs[:, 0], xs[:, 1], s=1.2, c="#ea580c", linewidths=0)
        c = np.array([quat_rotate(q, [a * L / 2, b * W / 2, e * T / 2]) + p for a in (-1, 1) for b in (-1, 1) for e in (-1, 1)])[:, [0, 2]]
        ax.add_patch(Polygon(hull(c), closed=True, fc="#3f3f46", ec="#18181b", lw=1))
        ax.plot([-R, R], [MELT, MELT], color="#a8a29e", lw=0.8, ls="--")
        ax.text(0, H + 0.31, s["title"], ha="center", va="top", fontsize=15, weight="bold", color="#18181b")
        ax.text(0, H + 0.24, f"투입각 α {s['alpha']:.0f}° · 면내 {s['inplane']:.0f}° · 놓는 높이 {s['h']:.2f} m", ha="center", va="top",
                fontsize=12, color="#3f3f46")
        ax.text(0, H + 0.17, f"액면 위 튄 높이 {max(now, 0) * 100:.1f} cm (최대 {pk * 100:.1f} cm)", ha="center", va="top",
                fontsize=13, color="#c2410c", weight="bold")
    fig.text(0.5, 0.03, f"Newton MPM 시뮬레이션 · t = {k / 100:.2f} s · {args.slow:.0f}배 느리게 · 각도마다 놓는 높이가 다름(로봇 최대 높이) · "
                        "등온 MPM, k=2 조정값 — 실물 용탕 예측 아님", ha="center", fontsize=10, color="#57534e")
    fig.savefig(os.path.join(tmp, f"f_{k:04d}.png"), facecolor="white")
    fig.texts.clear()
fps = 100.0 / args.slow
os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)
subprocess.run(["ffmpeg", "-hide_banner", "-loglevel", "error", "-y", "-framerate", f"{fps}", "-i", os.path.join(tmp, "f_%04d.png"),
                "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "23", "-r", "25", "-an", args.out], check=True)
for s in sims:
    s.pop("frames")
import json  # noqa: E402
json.dump([{k: v for k, v in s.items() if k != "row"} | {"sweep_row": s["row"]} for s in sims],
          open(os.path.splitext(args.out)[0] + "_info.json", "w"), indent=1, default=float)
print("saved", args.out)
