"""
잉곳 판(210 × 297 × 1 mm)을 여러 각도로 잡은 합성 핀 히트맵으로 각도 추정 모델을 학습한다.

  python isaac/furnace/train_grasp_angle.py                # 학습 + 평가 + 그림 (약 1–3 분, CPU)
  python isaac/furnace/train_grasp_angle.py --n_train 5000 --quick   # 빠른 확인

출력
  isaac/furnace/models/grasp_angle_ingot.npz               numpy 추론용 가중치 (Isaac python 에서 그대로 로드)
  output/furnace/grasp_angle_ai/metrics.json               시험셋 RMSE/MAE, 해석식·사전값 대비
  output/furnace/grasp_angle_ai/pred_vs_true.png, heatmap_examples/*.png

필요: numpy, pyyaml, scikit-learn, matplotlib (Isaac Sim 불필요). 관측은 기하 접촉 모델(grasp_angle_net)이며 PhysX 핀이 아니다.
"""

import argparse
import json
import os
import sys
import time

import numpy as np
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, os.path.join(HERE, "sim"))
import grasp_angle_net as A  # noqa: E402
from grasp_estimator import estimate  # noqa: E402


def load_cfg(overlay):
    cfg = yaml.safe_load(open(os.path.join(HERE, "config", "default.yaml")))
    for k, v in (yaml.safe_load(open(overlay)) or {}).items():
        cfg.setdefault(k, {}).update(v)
    return cfg


def fit_net(X, Y, hidden, seed, meta, quick=False):
    """표준화 + MLP 학습 → (GraspAngleNet, epoch 수). finetune_grasp_angle_physx.py 도 같이 쓴다."""
    from sklearn.neural_network import MLPRegressor
    xm, xs = X.mean(0), X.std(0) + 1e-6
    ym, ys = Y.mean(0), Y.std(0) + 1e-9
    mlp = MLPRegressor(hidden_layer_sizes=tuple(hidden), activation="relu", solver="adam", alpha=1e-5,
                       batch_size=256, learning_rate_init=1e-3, max_iter=15 if quick else 300,
                       early_stopping=True, validation_fraction=0.08, n_iter_no_change=30,
                       random_state=seed, verbose=False)
    mlp.fit((X - xm) / xs, (Y - ym) / ys)
    net = A.GraspAngleNet([w.astype(np.float32) for w in mlp.coefs_], [b.astype(np.float32) for b in mlp.intercepts_],
                          xm.astype(np.float32), xs.astype(np.float32), ym.astype(np.float32), ys.astype(np.float32), meta)
    return net, int(mlp.n_iter_)


def rmse_table(P, Y):
    e = P - Y
    return {k: {"rmse": float(np.sqrt(np.mean(e[:, i] ** 2))), "mae": float(np.mean(np.abs(e[:, i]))),
                "max_abs": float(np.abs(e[:, i]).max())} for i, k in enumerate(A.TARGETS)}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--overlay", default=os.path.join(HERE, "config", "ingot.yaml"))
    ap.add_argument("--model", default=A.DEFAULT_MODEL)
    ap.add_argument("--out", default=os.path.join(ROOT, "output", "furnace", "grasp_angle_ai"))
    ap.add_argument("--n_train", type=int, default=None)
    ap.add_argument("--quick", action="store_true", help="반복 수를 줄인다 (동작 확인용)")
    a = ap.parse_args()
    cfg = load_cfg(a.overlay)
    ac = cfg["angle_ai"]
    PS, INS = tuple(cfg["plate"]["size_m"]), cfg["grasp"]["insert_depth_m"]
    stroke = cfg["gripper"]["pin_stroke_m"]
    ranges = {k: ac[k] for k in ("rx_deg", "ry_deg", "rz_deg", "dx_mm", "dy_mm", "dz_mm")}
    n_train = a.n_train or ac["n_train"]
    os.makedirs(a.out, exist_ok=True)

    t0 = time.time()
    rng = np.random.default_rng(ac["seed"])                 # 학습/검증/시험은 서로 다른 난수 흐름 (표본 겹침 없음)
    Xtr, Ytr, _ = A.sample_grasps(n_train, PS, INS, rng, ranges, stroke)
    Xva, Yva, _ = A.sample_grasps(ac["n_val"], PS, INS, np.random.default_rng(ac["seed"] + 1), ranges, stroke)
    Xte, Yte, aux = A.sample_grasps(ac["n_test"], PS, INS, np.random.default_rng(ac["seed"] + 2), ranges, stroke)
    t_data = time.time() - t0

    t0 = time.time()
    meta = {"name": "grasp_angle_net/ingot", "targets": list(A.TARGETS), "plate_size_m": list(PS), "insert_depth_m": INS,
            "ranges": ranges, "n_train": n_train, "hidden": list(ac["hidden"]), "seed": ac["seed"],
            "observation": "geometric contact-depth model (not PhysX)", "features": "depth50[mm]+contact50+jaw_shift2[mm]"}
    net, n_epochs = fit_net(Xtr, Ytr, ac["hidden"], ac["seed"], meta, quick=a.quick)
    t_fit = time.time() - t0
    net.save(a.model)
    net = A.GraspAngleNet.load(a.model)                     # 저장한 파일로 평가 (배포 경로 그대로)

    def table(P, Y):
        e = P - Y
        return {k: {"rmse": float(np.sqrt(np.mean(e[:, i] ** 2))), "mae": float(np.mean(np.abs(e[:, i]))),
                    "p95_abs": float(np.percentile(np.abs(e[:, i]), 95)), "max_abs": float(np.abs(e[:, i]).max())}
                for i, k in enumerate(A.TARGETS)}

    Pte = net.forward(Xte)
    # 기준 1: 사전값(0). 기준 2: 해석식 grasp_estimator (rx 는 rx_coarse = 접촉 경계 행 기울기)
    Pan = np.full_like(Yte, np.nan)
    for i in range(len(Yte)):
        e = estimate(aux["dp"][i], aux["dn"][i], aux["sp"][i], aux["sn"][i], INS, noise_std=1e-4)
        if e.get("ok"):
            Pan[i] = (np.degrees(e.get("rx_coarse", 0.0)), np.degrees(e["ry"]), np.degrees(e["rz"]),
                      e.get("dz", np.nan) * 1e3, e["dx"] * 1e3)
    ok = ~np.isnan(Pan).any(1)
    rx_abs = np.abs(Yte[:, 0])
    bins = [(0, 10), (10, 20), (20, 30.01)]
    rep = {"model": os.path.relpath(a.model, ROOT), "meta": meta,
           "n": {"train": n_train, "val": ac["n_val"], "test": ac["n_test"]},
           "time_s": {"data": round(t_data, 1), "fit": round(t_fit, 1)}, "epochs": n_epochs,
           "val": table(net.forward(Xva), Yva), "test": table(Pte, Yte),
           "test_baseline_prior0": table(np.zeros_like(Yte), Yte),
           "test_baseline_analytic": {"n_ok": int(ok.sum()), "table": table(Pan[ok], Yte[ok]),
                                      "ai_on_same_samples": table(Pte[ok], Yte[ok]),
                                      "note": "rx = grasp_estimator rx_coarse (boundary-row slope); estimator itself treats rx as unobservable"},
           "test_rx_rmse_by_abs_rx_deg": {f"{lo:g}-{hi:.0f}": float(np.sqrt(np.mean((Pte[:, 0] - Yte[:, 0])[(rx_abs >= lo) & (rx_abs < hi)] ** 2)))
                                          for lo, hi in bins},
           "limits": ["synthetic geometric observation; PhysX / real Hall-sensor data not used for training or test",
                      "dy (slide along the edge) is unobservable and not predicted",
                      "valid only inside the sampled ranges"]}
    json.dump(rep, open(os.path.join(a.out, "metrics.json"), "w"), indent=2)

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    import pin_heatmap as H
    fig, axs = plt.subplots(1, 4, figsize=(15, 3.9))
    for ax, i, unit in zip(axs, range(4), ("deg", "deg", "deg", "mm")):
        ax.scatter(Yte[ok, i], Pan[ok, i], s=3, c="#adb5bd", alpha=0.5, label="analytic")
        ax.scatter(Yte[:, i], Pte[:, i], s=3, c="#1c7ed6", alpha=0.5, label="AI")
        lim = [Yte[:, i].min(), Yte[:, i].max()]
        ax.plot(lim, lim, "k-", lw=0.8)
        ax.set_ylim(lim[0] * 1.5, lim[1] * 1.5)
        k = A.TARGETS[i]
        ax.set_title(f"{k}: AI RMSE {rep['test'][k]['rmse']:.2f} / analytic {rep['test_baseline_analytic']['table'][k]['rmse']:.2f} {unit}", fontsize=9)
        ax.set_xlabel(f"true [{unit}]")
        ax.set_ylabel(f"estimated [{unit}]")
    axs[0].legend(markerscale=4, fontsize=8)
    fig.tight_layout()
    fig.savefig(os.path.join(a.out, "pred_vs_true.png"), dpi=150)
    plt.close(fig)
    ex = os.path.join(a.out, "heatmap_examples")
    os.makedirs(ex, exist_ok=True)
    for want in (-25, -10, 0, 10, 25):
        i = int(np.argmin(np.abs(Yte[:, 0] - want)))
        d = lambda v: dict(zip(A.TARGETS, map(float, v)))  # noqa: E731
        H.save(os.path.join(ex, f"rx_{want:+03d}.png"), aux["dp"][i], aux["dn"][i], INS, pred=d(Pte[i]), gt=d(Yte[i]),
               analytic=d(Pan[i]) if ok[i] else None, title=f"synthetic test sample #{i} (ingot 210×297×1 mm)", stroke=stroke)
    print(json.dumps({k: rep[k] for k in ("n", "time_s", "epochs", "test", "test_baseline_prior0", "test_rx_rmse_by_abs_rx_deg")}, indent=2))
    print("analytic:", json.dumps(rep["test_baseline_analytic"]["table"], indent=1))


if __name__ == "__main__":
    main()
