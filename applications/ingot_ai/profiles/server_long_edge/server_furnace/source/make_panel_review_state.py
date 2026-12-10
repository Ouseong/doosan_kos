"""
패널 재생용 상태 만들기 (지그 다중 측정 결과 → tactile_state.json / geometry_state.json). UI 확인·캡처 전용.
  ~/venvs/furnace_newton/bin/python isaac/furnace/make_panel_review_state.py output/furnace/robot_charge_demo/fix_s304 OUT_DIR
핀 = 첫 측정 입력(scene_ray), 각도 = 각도 모델(첫 측정), 위치 = 학습 7 회 모델, 기하 = 7 회 기하 결과. 정답 = 평가 전용 파일.
"""
import json
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, os.path.join(HERE, "sim"))
sys.path.insert(0, os.path.join(HERE, "vendor"))
from ingot_ai.model import AngleModel  # noqa: E402
from ingot_ai.sensor import rotation  # noqa: E402

run_dir, out = sys.argv[1], sys.argv[2]
os.makedirs(out, exist_ok=True)
name = os.path.basename(os.path.normpath(run_dir))
fdir = os.path.join(run_dir, "fixture_probe")
seq = json.load(open(os.path.join(fdir, "sequence_scene_ray_n7.json")))
truth = json.load(open(os.path.join(fdir, "truth_evaluation_only.json")))
cmp_ = [json.loads(l) for l in open(os.path.join(ROOT, "output", "furnace", "tactile_ai", "geometry", "fixture", f"{name}.jsonl"))]
row = [r for r in cmp_ if r["input_source"] == "scene_ray" and r["probes"] == 7][0]
rec0 = seq["frames"][0]["contact"]
mroot = os.path.join(HERE, "vendor", "ingot_ai", "profiles", "server_long_edge", "models")
ang = AngleModel(os.path.join(mroot, "angle_forest.npz")).estimate(rec0)
t0 = truth["first_probe_truth"]
K = ("in_plane_psi_deg", "tilt_beta_deg", "tilt_gamma_deg")
R = rotation(np.array([[t0["angles_deg"][k] for k in K]]))[0]
q = np.array(t0["projected_grasp_mm"])
now = time.time()
state = {"run_id": f"{name}_review", "seed": truth["seed"], "frame_id": 7, "t_sim": 0.0, "timestamp_unix_s": now,
         "phase": "fixture probe 7", "primary_source": "scene_ray", "use_mode": "off",
         "inputs": {"scene_ray": rec0}, "predictions": {"scene_ray": ang},
         "position_predictions": {"scene_ray": row["learned_position"]},
         "position_note": "지그 7회 측정",
         "gt_eval_only": {"angles_deg": t0["angles_deg"], "near_edge_G_mm": (-R @ q).tolist(), "projected_grasp_mm": t0["projected_grasp_mm"],
                          "alpha_now_deg": None},
         "ai_alpha_now_deg": {}, "plan": None, "release": None,
         "model": {"version": ang.get("model_version"), "sha256": None, "source": "vendor ingot_ai (aaa369b)", "profile": "server_long_edge",
                   "position_version": row["learned_position"].get("model_version"), "position_sha256": None}}
json.dump(state, open(os.path.join(out, "tactile_state.json"), "w"), indent=1, default=float)
json.dump({"run_id": state["run_id"], "frame_id": 7, "results": {"scene_ray": {"result": row["geometry"], "compute_s": row["geometry_s"]}}},
          open(os.path.join(out, "geometry_state.json"), "w"), indent=1, default=float)
print(out, ang["status"], row["learned_position"]["position_mm"], row["geometry"].get("status"))
