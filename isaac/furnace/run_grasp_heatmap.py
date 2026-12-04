"""
핀 변위 → 히트맵 + 파지 각도 (AI 모델 + 해석식). Isaac Sim 없이 실행한다.

  # 1) robot_charge_demo 로그에서 (phase 마지막 표본). gt_rx_deg 열이 있으면 GT 도 같이 표시
  python isaac/furnace/run_grasp_heatmap.py --log output/furnace/robot_charge_demo/<tag>/log.csv --phases close hold
  # 2) 합성 파지 한 건 (각도를 지정해 모델 동작 확인)
  python isaac/furnace/run_grasp_heatmap.py --synthetic --rx 15 --ry 2 --rz -1

출력: <out>/heatmap_<phase>.png, <out>/grasp_angle.json  (기본 out = 로그 폴더 또는 output/furnace/grasp_angle_ai/synthetic)
"""

import argparse
import csv
import json
import os
import sys

import numpy as np
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, os.path.join(HERE, "sim"))
import grasp_angle_net as A  # noqa: E402
import grasp_geometry as G  # noqa: E402
import pin_heatmap as H  # noqa: E402
from grasp_estimator import estimate  # noqa: E402


def load_cfg(overlay):
    cfg = yaml.safe_load(open(os.path.join(HERE, "config", "default.yaml")))
    if overlay:
        for k, v in (yaml.safe_load(open(overlay)) or {}).items():
            cfg.setdefault(k, {}).update(v)
    return cfg


def infer(net, dp, dn, sp, sn, insert):
    """AI + 해석식. 반환 (pred, analytic)."""
    pred = net.predict(dp, dn, sp, sn)
    e = estimate(dp, dn, sp, sn, insert)
    ana = None
    if e.get("ok"):
        ana = {"rx_deg": float(np.degrees(e.get("rx_coarse", 0.0))), "ry_deg": float(np.degrees(e["ry"])),
               "rz_deg": float(np.degrees(e["rz"])), "dz_mm": float(e.get("dz", np.nan) * 1e3), "dx_mm": float(e["dx"] * 1e3),
               "thickness_mm": float(e["thickness"] * 1e3)}
    return pred, ana


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--overlay", default=os.path.join(HERE, "config", "ingot.yaml"))
    ap.add_argument("--model", default=A.DEFAULT_MODEL)
    ap.add_argument("--log", default=None, help="robot_charge_demo log.csv")
    ap.add_argument("--phases", nargs="+", default=["close", "lift", "hold"])
    ap.add_argument("--synthetic", action="store_true")
    for k in ("rx", "ry", "rz"):
        ap.add_argument(f"--{k}", type=float, default=0.0, help="합성 파지 각도 [deg]")
    ap.add_argument("--dz", type=float, default=0.0, help="합성 삽입 깊이 오차 [mm]")
    ap.add_argument("--noise", type=float, default=0.1, help="합성 핀 잡음 σ [mm]")
    ap.add_argument("--out", default=None)
    a = ap.parse_args()
    cfg = load_cfg(a.overlay)
    PS, INS = tuple(cfg["plate"]["size_m"]), cfg["grasp"]["insert_depth_m"]
    stroke = cfg["gripper"]["pin_stroke_m"]
    net = A.GraspAngleNet.load(a.model)
    mp = net.meta.get("plate_size_m")
    if mp and not np.allclose(mp, PS):
        print(f"[warn] 모델 학습 판 {mp} 과 설정 판 {list(PS)} 이 다르다. 추정값을 믿지 말 것", file=sys.stderr)
    results = {}
    if a.synthetic or not a.log:
        out = a.out or os.path.join(ROOT, "output", "furnace", "grasp_angle_ai", "synthetic")
        os.makedirs(out, exist_ok=True)
        err = dict(rx=np.deg2rad(a.rx), ry=np.deg2rad(a.ry), rz=np.deg2rad(a.rz), dz=a.dz * 1e-3)
        s = PS[2] / 2 - cfg["grasp"].get("squeeze_m", 0.003)
        dp, dn = A.pin_displacements_shift(G.plate_in_S(PS, INS, err), PS, s, s, stroke)
        rng = np.random.default_rng(0)
        dp = np.where(dp > 0, dp + rng.normal(0, a.noise * 1e-3, 25), 0)
        dn = np.where(dn > 0, dn + rng.normal(0, a.noise * 1e-3, 25), 0)
        pred, ana = infer(net, dp, dn, s, s, INS)
        gt = {"rx_deg": a.rx, "ry_deg": a.ry, "rz_deg": a.rz, "dz_mm": a.dz}
        H.save(os.path.join(out, "heatmap_synthetic.png"), dp, dn, INS, pred=pred, gt=gt, analytic=ana,
               title=f"synthetic grasp  plate {PS[0]*1e3:.0f}×{PS[1]*1e3:.0f}×{PS[2]*1e3:.0f} mm", stroke=stroke)
        results["synthetic"] = {"ai": pred, "analytic": ana, "gt": gt}
    else:
        out = a.out or os.path.dirname(os.path.abspath(a.log))
        rows = list(csv.DictReader(open(a.log)))
        s0 = G.shift_from_opening(cfg["gripper"]["max_opening_m"])
        for ph in a.phases:
            sel = [r for r in rows if r["phase"] == ph]
            if not sel:
                continue
            r = sel[-1]
            dp = np.array([float(r[f"pin_p{i:02d}"]) for i in range(25)])
            dn = np.array([float(r[f"pin_n{i:02d}"]) for i in range(25)])
            sp, sn = s0 + float(r["jaw_p"]), s0 - float(r["jaw_n"])       # run_grasp_estimator_eval 과 같은 규약
            pred, ana = infer(net, dp, dn, sp, sn, INS)
            gt = None
            if "gt_rx_deg" in r:
                gt = {k: float(r["gt_" + k]) for k in ("rx_deg", "ry_deg", "rz_deg")}
                gt["dz_mm"] = float(r.get("gt_dz_mm", "nan"))
            H.save(os.path.join(out, f"heatmap_{ph}.png"), dp, dn, INS, pred=pred, gt=gt, analytic=ana,
                   title=f"{os.path.relpath(a.log, ROOT)}  phase={ph}  t={r['t']} s", stroke=stroke)
            results[ph] = {"t": float(r["t"]), "jaw_shift_mm": [sp * 1e3, sn * 1e3], "ai": pred, "analytic": ana, "gt": gt}
    json.dump(results, open(os.path.join(out, "grasp_angle.json"), "w"), indent=2)
    for k, v in results.items():
        p = v["ai"]
        line = f"[heatmap] {k:10s} AI rx={p['rx_deg']:+6.1f}° ry={p['ry_deg']:+5.1f}° rz={p['rz_deg']:+5.1f}° dz={p['dz_mm']:+5.1f} mm  ok={p['ok']}"
        if v.get("gt"):
            line += f"   | GT rx={v['gt']['rx_deg']:+6.1f}° ry={v['gt']['ry_deg']:+5.1f}° rz={v['gt']['rz_deg']:+5.1f}°"
        print(line)
    print("[heatmap] saved to", out)


if __name__ == "__main__":
    main()
