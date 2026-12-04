"""
PhysX 데모 로그(robot_charge_demo/<tag>/log.csv)를 합성 데이터에 섞어 각도 모델을 다시 학습한다.
합성 기하 모델과 PhysX 핀의 차이가 클 때 쓴다. 기본 모델은 덮어쓰지 않고 따로 저장한다.

  python isaac/furnace/finetune_grasp_angle_physx.py                       # 잉곳 판 로그를 모두 사용
  python isaac/furnace/finetune_grasp_angle_physx.py --tag_prefix rx_sweep # 스윕 하나만
  # 새 모델로 다시 집계 / 데모 실행
  python isaac/furnace/run_ingot_angle_sweep.py --name rx_sweep --collect_only --collect_model isaac/furnace/models/grasp_angle_ingot_physx.npz
  ... run_robot_charge_demo.py ... --angle_model /kos_workspace/isaac/furnace/models/grasp_angle_ingot_physx.npz

평가는 실행(run) 단위로 나눈다: 한 실행의 표본은 서로 거의 같으므로 행 단위로 섞으면 시험 점수가 부풀려진다.
출력: isaac/furnace/models/grasp_angle_ingot_physx.npz, output/furnace/grasp_angle_ai/physx_finetune.json
"""

import argparse
import glob
import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, os.path.join(HERE, "sim"))
sys.path.insert(0, HERE)
import grasp_angle_net as A  # noqa: E402
import grasp_geometry as G  # noqa: E402
from train_grasp_angle import fit_net, load_cfg, rmse_table  # noqa: E402


def load_runs(paths, plate_lw, s0, max_abs_rx=45.0):
    """log.csv 목록 → {tag: (X, Y)}. 잉곳 판(L, W 일치)이고 gt_* 열이 있고 잡힌 표본이 있는 실행만. 건너뛴 이유도 반환."""
    runs, skipped = {}, {}
    for p in sorted(paths):
        tag = os.path.basename(os.path.dirname(p))
        rj = os.path.join(os.path.dirname(p), "result.json")
        size = json.load(open(rj)).get("plate_size_m") if os.path.exists(rj) else None
        if size is None or not np.allclose(size[:2], plate_lw):
            skipped[tag] = f"plate {size} is not the ingot plate"
            continue
        sm = A.samples_from_log(p, s0)
        if sm["Y"] is None:
            skipped[tag] = "no gt_* columns (old log)"
            continue
        ok = np.abs(sm["Y"][:, 0]) <= max_abs_rx          # 판이 떨어지거나 돌아간 행 제외
        if ok.sum() < 5:
            skipped[tag] = f"only {int(ok.sum())} grasped samples"
            continue
        runs[tag] = (sm["X"][ok], sm["Y"][ok])
    return runs, skipped


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--logs", nargs="+", default=[os.path.join(ROOT, "output", "furnace", "robot_charge_demo", "*", "log.csv")])
    ap.add_argument("--tag_prefix", default=None, help="이 접두어로 시작하는 실행만")
    ap.add_argument("--overlay", default=os.path.join(HERE, "config", "ingot.yaml"))
    ap.add_argument("--base_model", default=A.DEFAULT_MODEL)
    ap.add_argument("--model_out", default=os.path.join(HERE, "models", "grasp_angle_ingot_physx.npz"))
    ap.add_argument("--holdout_frac", type=float, default=0.3, help="시험용으로 빼 둘 실행 비율")
    ap.add_argument("--physx_frac", type=float, default=0.25, help="학습 표본 중 PhysX 표본 비율 (반복해서 맞춘다)")
    ap.add_argument("--n_synth", type=int, default=None)
    ap.add_argument("--quick", action="store_true")
    ap.add_argument("--report", default=os.path.join(ROOT, "output", "furnace", "grasp_angle_ai", "physx_finetune.json"))
    a = ap.parse_args()

    cfg = load_cfg(a.overlay)
    ac = cfg["angle_ai"]
    PS, INS = tuple(cfg["plate"]["size_m"]), cfg["grasp"]["insert_depth_m"]
    stroke = cfg["gripper"]["pin_stroke_m"]
    s0 = G.shift_from_opening(cfg["gripper"]["max_opening_m"])
    paths = [p for pat in a.logs for p in glob.glob(pat)]
    if a.tag_prefix:
        paths = [p for p in paths if os.path.basename(os.path.dirname(p)).startswith(a.tag_prefix)]
    runs, skipped = load_runs(paths, PS[:2], s0)
    print(f"[finetune] logs {len(paths)}, usable runs {len(runs)}, skipped {len(skipped)}")
    for k, v in skipped.items():
        print(f"           skip {k}: {v}")
    if len(runs) < 3:
        sys.exit("[finetune] 잡힌 잉곳 실행이 3 개 이상 필요하다 (학습 2 + 시험 1). run_ingot_angle_sweep.py 를 먼저 돌린다")

    tags = sorted(runs)
    rng = np.random.default_rng(ac["seed"])
    perm = rng.permutation(len(tags))
    n_te = min(max(1, int(round(a.holdout_frac * len(tags)))), len(tags) - 2)
    te_tags = sorted(tags[i] for i in perm[:n_te])
    tr_tags = sorted(tags[i] for i in perm[n_te:])
    Xp, Yp = (np.concatenate([runs[t][i] for t in tr_tags]) for i in (0, 1))
    Xpt, Ypt = (np.concatenate([runs[t][i] for t in te_tags]) for i in (0, 1))

    ranges = {k: ac[k] for k in ("rx_deg", "ry_deg", "rz_deg", "dx_mm", "dy_mm", "dz_mm")}
    n_synth = a.n_synth or ac["n_train"]
    Xs, Ys, _ = A.sample_grasps(n_synth, PS, INS, np.random.default_rng(ac["seed"]), ranges, stroke)
    Xst, Yst, _ = A.sample_grasps(ac["n_test"], PS, INS, np.random.default_rng(ac["seed"] + 2), ranges, stroke)
    n_target = int(a.physx_frac / (1 - a.physx_frac) * n_synth)
    idx = rng.integers(0, len(Xp), n_target)             # PhysX 표본을 반복 추출해 비율을 맞춘다
    meta = {"name": "grasp_angle_net/ingot+physx", "targets": list(A.TARGETS), "plate_size_m": list(PS), "insert_depth_m": INS,
            "ranges": ranges, "n_train": n_synth, "hidden": list(ac["hidden"]), "seed": ac["seed"],
            "observation": "geometric contact-depth model + PhysX demo logs", "features": "depth50[mm]+contact50+jaw_shift2[mm]",
            "physx": {"train_runs": tr_tags, "test_runs": te_tags, "n_rows_train": int(len(Xp)), "resampled_to": n_target}}
    net, n_epochs = fit_net(np.concatenate([Xs, Xp[idx]]), np.concatenate([Ys, Yp[idx]]), ac["hidden"], ac["seed"], meta, quick=a.quick)
    net.save(a.model_out)
    net = A.GraspAngleNet.load(a.model_out)
    base = A.GraspAngleNet.load(a.base_model)

    rep = {"model_out": os.path.relpath(a.model_out, ROOT), "base_model": os.path.relpath(a.base_model, ROOT), "epochs": n_epochs,
           "runs": {"train": tr_tags, "test": te_tags, "skipped": skipped},
           "rows": {"physx_train": int(len(Xp)), "physx_test": int(len(Xpt)), "synthetic_train": n_synth},
           "gt_range_physx_train": {k: [float(Yp[:, i].min()), float(Yp[:, i].max())] for i, k in enumerate(A.TARGETS)},
           "physx_heldout_runs": {"base_synthetic_only": rmse_table(base.forward(Xpt), Ypt), "finetuned": rmse_table(net.forward(Xpt), Ypt),
                                  "prior0": rmse_table(np.zeros_like(Ypt), Ypt)},
           "synthetic_test": {"base_synthetic_only": rmse_table(base.forward(Xst), Yst), "finetuned": rmse_table(net.forward(Xst), Yst)},
           "note": "held-out split is by run (tag); rows inside one run are near-duplicates"}
    out = a.report
    os.makedirs(os.path.dirname(os.path.abspath(out)), exist_ok=True)
    json.dump(rep, open(out, "w"), indent=2)
    print(f"[finetune] train runs {len(tr_tags)} ({len(Xp)} rows), test runs {len(te_tags)} ({len(Xpt)} rows)")
    print(f"{'RMSE':28s}" + "".join(f"{k:>9s}" for k in A.TARGETS))
    for name, tab in (("PhysX held-out | base", rep["physx_heldout_runs"]["base_synthetic_only"]),
                      ("PhysX held-out | finetuned", rep["physx_heldout_runs"]["finetuned"]),
                      ("PhysX held-out | no estimate", rep["physx_heldout_runs"]["prior0"]),
                      ("synthetic test | base", rep["synthetic_test"]["base_synthetic_only"]),
                      ("synthetic test | finetuned", rep["synthetic_test"]["finetuned"])):
        print(f"{name:28s}" + "".join(f"{tab[k]['rmse']:9.2f}" for k in A.TARGETS))
    print("[finetune] saved", a.model_out, "and", out)


if __name__ == "__main__":
    main()
