"""
놓는 순간 판 상태(JSON) 로 Newton splash 를 계산한다 (창 없음, 배치 비교용). 실시간 창(run_splash_live.py)과 같은 설정.
입력 JSON: pos [m, Newton 도가니 좌표], quat_xyzw (판 박스 축 x=L, y=W, z=t), lin_vel [m/s, COM, world 축], ang_vel [rad/s, world 축]
  ~/venvs/furnace_newton/bin/python isaac/furnace/run_newton_release.py --state X_release.json --out X_newton_actual.json
  ~/venvs/furnace_newton/bin/python isaac/furnace/run_newton_release.py --state X_release_plan.json --out X_newton_plan.json
"""
import argparse
import json
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "sim"))
sys.path.insert(0, HERE)

ap = argparse.ArgumentParser()
ap.add_argument("--config", default=os.path.join(HERE, "config", "default.yaml"))
ap.add_argument("--overlay", default=os.path.join(HERE, "config", "ingot_floor.yaml"))
ap.add_argument("--state", nargs="+", required=True)
ap.add_argument("--out", nargs="+", required=True)
ap.add_argument("--voxel", type=float, default=0.032)
ap.add_argument("--iters", type=int, default=40)
ap.add_argument("--duration", type=float, default=2.5)
args = ap.parse_args()
assert len(args.state) == len(args.out)

import yaml  # noqa: E402

from fluid_backend import DropSpec, PlateFluidSim, quat_rotate  # noqa: E402
from run_fluid_plate_test import load_cfg  # noqa: E402
from splash_metrics import CylinderVessel, SplashAccumulator  # noqa: E402

cfg = load_cfg(args.config, "low")
for k, v in (yaml.safe_load(open(args.overlay)) or {}).items():
    cfg.setdefault(k, {}).update(v) if isinstance(v, dict) else cfg.__setitem__(k, v)
F = cfg["furnace"]
R, H, MELT, WT = F["crucible_inner_d_m"] / 2, F["crucible_depth_m"], F["melt_depth_m"], F["wall_thickness_m"]

for sp, op in zip(args.state, args.out):
    st = json.load(open(sp))
    t0 = time.time()
    sim = PlateFluidSim(cfg, DropSpec(mode="free_drop", pos=tuple(st["pos"]), quat=tuple(st["quat_xyzw"]),
                                      lin_vel=tuple(st.get("lin_vel", (0, 0, 0))), ang_vel=tuple(st.get("ang_vel", (0, 0, 0)))),
                        voxel=args.voxel, max_iterations=args.iters)
    L, W, T = sim.plate_size
    mass = sim.fmodel.particle_mass.numpy()
    acc = SplashAccumulator(CylinderVessel(radius=R, rim_z=H, wall=WT, tol=0.5 * sim.voxel), mass, surface_z0=MELT)
    entry = None
    for _ in range(int(round(args.duration * sim.fps))):
        sim.step()
        acc.update(sim.t, sim.fs.particle_q.numpy(), sim.fs.particle_qd.numpy())
        if entry is None:
            p, q, _, _ = sim.plate_state()
            zc = min(quat_rotate(q, [a * L / 2, b * W / 2, c * T / 2])[2] for a in (-1, 1) for b in (-1, 1) for c in (-1, 1)) + p[2]
            if zc <= MELT:
                entry = {"t": float(sim.t), "alpha_deg": float(np.degrees(np.arccos(min(1.0, abs(quat_rotate(q, [0, 0, 1.0])[2])))))}
    out = {"state_file": os.path.basename(sp), "initial_state": {k: st.get(k) for k in ("pos", "quat_xyzw", "lin_vel", "ang_vel")},
           "metrics": acc.summary(), "entry": entry, "voxel_m": sim.voxel, "iterations": args.iters, "sim_s": args.duration,
           "compute_wall_s": round(time.time() - t0, 1), "fluid_density": sim.fluid_density, "subgrid_thickness_k": sim.subgrid_k,
           "note": "same settings as the live window; subgrid_thickness_k is tuned — not a molten-metal prediction"}
    json.dump(out, open(op, "w"), indent=2, default=float)
    print(f"[newton] {os.path.basename(sp)}: max splash {out['metrics']['max_splash_height'] * 100:.2f} cm, "
          f"entry α {entry and round(entry['alpha_deg'], 2)} ({out['compute_wall_s']} s)", flush=True)
