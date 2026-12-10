"""
실행 기록(tactile_inputs/predictions.jsonl + tactile_eval.csv + result.json) 의 한 프레임 → 패널 재생 상태 (tactile_state.json).
UI 확인·발표 캡처 전용. 정답 값은 평가 전용 칸(gt_eval_only)에만 넣는다.
  ~/venvs/furnace_newton/bin/python isaac/furnace/make_panel_state_from_log.py RUN_DIR FRAME_ID OUT_DIR [--newton DIR]
"""
import argparse
import csv
import json
import os
import shutil
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "sim"))
from tactile_ai_link import ANGLE_KEYS  # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument("run_dir")
ap.add_argument("frame_id", type=int)
ap.add_argument("out_dir")
ap.add_argument("--newton", default=None, help="Newton 결과 폴더 (result.json / result_plan.json 복사)")
a = ap.parse_args()
os.makedirs(a.out_dir, exist_ok=True)
ins = [json.loads(l) for l in open(os.path.join(a.run_dir, "tactile_inputs.jsonl"))]
prd = [json.loads(l) for l in open(os.path.join(a.run_dir, "tactile_predictions.jsonl"))]
ev = {(int(r["frame_id"]), r["input_source"]): r for r in csv.DictReader(open(os.path.join(a.run_dir, "tactile_eval.csv")))}
res = json.load(open(os.path.join(a.run_dir, "result.json")))
fi = [x for x in ins if x["frame_id"] == a.frame_id]
fp = {x["input_source"]: x for x in prd if x["frame_id"] == a.frame_id}
e = ev[(a.frame_id, "scene_ray")]
NM = ("psi", "beta", "gamma")
gt = {"angles_deg": {k: float(e[f"true_{n}_deg"]) for k, n in zip(ANGLE_KEYS, NM)},
      "near_edge_G_mm": json.loads(e["true_near_edge_G_mm"]), "projected_grasp_mm": json.loads(e["true_grasp_xyz_mm"]),
      "alpha_now_deg": float(e["true_alpha_now_deg"])}
ta = res.get("tactile_ai") or {}
t_sim = fi[0]["t_sim"]
rel = ta.get("release") or {}
plan = dict(ta.get("plan") or {})
if rel and t_sim < rel.get("t_sim", 1e9) - 1e-6:
    rel = {}                                                    # 놓기 전 프레임: 실행 결과는 아직 없음
    plan.pop("recheck", None)
use_mode = (plan.get("link") or {}).get("mode")
_pf = (plan.get("link") or {}).get("frame_id")
if _pf is None or a.frame_id < _pf:
    plan = None                                                 # 계획 전 프레임
state = {"run_id": ta.get("run_id", os.path.basename(a.run_dir)), "seed": res.get("seed"), "frame_id": a.frame_id, "t_sim": t_sim,
         "timestamp_unix_s": fi[0]["timestamp_unix_s"], "phase": fi[0]["phase"], "primary_source": "scene_ray",
         "use_mode": use_mode,
         "inputs": {x["input_source"]: x["record"] for x in fi},
         "predictions": {k: v["prediction"] for k, v in fp.items()},
         "position_predictions": {k: v.get("position_prediction") for k, v in fp.items()},
         "contact": fi[0]["record"].get("contact") or next((x["record"].get("contact") for x in fi if x["record"].get("contact")), None),
         "gt_eval_only": gt, "ai_alpha_now_deg": {}, "plan": plan, "release": rel or None,
         "model": {"version": ta.get("model_version"), "sha256": ta.get("model_sha256"), "source": (ta.get("model_source") or {}).get("commit"),
                   "profile": "server_long_edge", "position_version": ta.get("position_model_version"),
                   "position_sha256": ta.get("position_model_sha256")}}
json.dump(state, open(os.path.join(a.out_dir, "tactile_state.json"), "w"), indent=1, default=float)
for f in ("result.json", "result_plan.json", "geometry_state.json"):
    try:
        os.remove(os.path.join(a.out_dir, f))
    except OSError:
        pass
if a.newton and rel:
    for f in ("result.json", "result_plan.json"):
        if os.path.exists(os.path.join(a.newton, f)):
            shutil.copy(os.path.join(a.newton, f), a.out_dir)
print(a.out_dir, state["phase"], (state["contact"] or {}).get("contact_state"), state["predictions"]["scene_ray"]["status"])
