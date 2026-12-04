"""스윕 집계·PhysX 재학습 경로 시험. Isaac 없이, 기하 모델로 만든 가짜 robot_charge_demo 로그를 쓴다."""
import csv
import json
import os
import sys

import numpy as np
import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "sim"))
sys.path.insert(0, os.path.join(HERE, ".."))
import grasp_angle_net as A  # noqa: E402
import grasp_geometry as G  # noqa: E402

INGOT = (0.297, 0.210, 0.001)
INS = 0.03
S0 = G.shift_from_opening(0.067)


def write_fake_run(root, tag, rx_deg, seed=0, grasped=True, gt_cols=True, depth_scale=1.0, plate=INGOT, ry_deg=None):
    """데모와 같은 열 이름의 log.csv + result.json. depth_scale ≠ 1 은 기하 모델과 다른 '물리' 핀을 흉내 낸다."""
    rng = np.random.default_rng(seed)
    d = os.path.join(root, tag)
    os.makedirs(d, exist_ok=True)
    err = dict(rx=np.deg2rad(rx_deg), ry=np.deg2rad(rng.uniform(-2, 2) if ry_deg is None else ry_deg), rz=np.deg2rad(rng.uniform(-2, 2)),
               dx=rng.uniform(-1e-3, 1e-3), dz=rng.uniform(-5e-3, 5e-3))
    T = G.plate_in_S(plate, INS, err)
    gt = A.offset_from_T(T, plate, INS)
    rows = []
    t = 0.0
    for phase, n in (("settle", 3), ("approach", 3), ("close", 8), ("lift", 8), ("hold", 8)):
        for _ in range(n):
            t += 0.025
            closed = grasped and phase in ("close", "lift", "hold")
            sp = sn = (plate[2] / 2 - 0.003) if closed else S0
            dp, dn = A.pin_displacements_shift(T, plate, sp, sn) if closed else (np.zeros(25), np.zeros(25))
            dp = np.where(dp > 0, dp * depth_scale + rng.normal(0, 1e-4, 25), 0.0)
            dn = np.where(dn > 0, dn * depth_scale + rng.normal(0, 1e-4, 25), 0.0)
            r = {"t": round(t, 4), "phase": phase, "jaw_p": sp - S0, "jaw_n": S0 - sn,
                 **{f"pin_p{i:02d}": abs(dp[i]) for i in range(25)}, **{f"pin_n{i:02d}": abs(dn[i]) for i in range(25)}}
            if gt_cols:
                r.update({"gt_" + k: v for k, v in gt.items()})
            rows.append(r)
    with open(os.path.join(d, "log.csv"), "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader(); w.writerows(rows)
    json.dump({"plate_size_m": list(plate), "plate_lifted": grasped, "slip_during_transport_mm": 0.1,
               "grasp_rx_deg_cmd": rx_deg, "plate_lean_after_settle_deg": 0.0},
              open(os.path.join(d, "result.json"), "w"))
    return gt


def test_samples_from_log(tmp_path):
    gt = write_fake_run(str(tmp_path), "a", 12.0)
    sm = A.samples_from_log(str(tmp_path / "a" / "log.csv"), S0)
    assert sm["X"].shape == (24, 102) and sm["Y"].shape == (24, 5)       # close+lift+hold, settle/approach 는 접촉 없음
    assert np.allclose(sm["Y"][0], [gt[k] for k in A.TARGETS])
    assert np.allclose(sm["sp"], INGOT[2] / 2 - 0.003) and np.allclose(sm["sn"], INGOT[2] / 2 - 0.003)
    assert np.allclose(sm["X"][0], A.features(sm["dp"][0], sm["dn"][0], sm["sp"][0], sm["sn"][0]))
    last = A.samples_from_log(str(tmp_path / "a" / "log.csv"), S0, phases=("close", "hold"), last_only=True)
    assert last["phase"] == ["close", "hold"]
    write_fake_run(str(tmp_path), "old", 0.0, gt_cols=False)
    assert A.samples_from_log(str(tmp_path / "old" / "log.csv"), S0)["Y"] is None


@pytest.mark.skipif(not os.path.exists(A.DEFAULT_MODEL), reason="model not trained")
def test_sweep_collect_and_summarize(tmp_path, monkeypatch):
    import run_ingot_angle_sweep as SW
    monkeypatch.setattr(SW, "DEMO_OUT", str(tmp_path))
    tags = []
    for rx in (-20.0, 0.0, 20.0):
        tg = SW.tag_of("t", 1.0, 3.0, rx)
        write_fake_run(str(tmp_path), tg, rx, seed=int(rx) + 50)
        tags.append((tg, {"thickness_mm": 1.0, "squeeze_mm": 3.0, "rx_cmd_deg": rx}))
    write_fake_run(str(tmp_path), "t_fail", 0.0, grasped=False)
    tags.append(("t_fail", {"thickness_mm": 1.0, "squeeze_mm": 3.0, "rx_cmd_deg": 0.0}))
    tags.append(("t_missing", {"thickness_mm": 1.0, "squeeze_mm": 3.0, "rx_cmd_deg": 10.0}))
    write_fake_run(str(tmp_path), "t_tilted", 0.0, ry_deg=12.0)                       # 랙에서 기운 판
    tags.append(("t_tilted", {"thickness_mm": 1.0, "squeeze_mm": 3.0, "rx_cmd_deg": 0.0}))
    write_fake_run(str(tmp_path), "t_oldcode", 0.0)                                   # 새 옵션을 무시한 실행 흉내
    tags.append(("t_oldcode", {"thickness_mm": 1.0, "squeeze_mm": 3.0, "rx_cmd_deg": 15.0}))
    rows = SW.collect(tags, A.GraspAngleNet.load(), S0)
    sm = SW.summarize(rows)
    assert sm["n_runs"] == 7 and sm["n_no_log"] == 1 and sm["n_lifted"] == 5 and sm["n_config_mismatch"] == 1
    assert {r["status"] for r in rows if r["tag"] == "t_tilted"} == {"out_of_range"}
    assert sm["by_phase"]["hold"]["n_out_of_range"] == 1
    h = sm["by_phase"]["hold"]
    assert h["n"] == 3 and h["n_no_grasp"] == 1
    assert h["rmse"]["rx_deg"] < 10.0 and h["gt_rx_minus_cmd_rmse_deg"] < 1e-6
    assert [r["status"] for r in rows if r["tag"] == "t_fail"] == ["no_grasp"] * 3
    SW.plot(rows, str(tmp_path / "p.png"), "t")
    assert os.path.getsize(tmp_path / "p.png") > 1000


def test_sweep_command():
    import argparse

    import run_ingot_angle_sweep as SW
    a = argparse.Namespace(workspace="/kos_workspace", local_python=None, pin_k=5000.0, angle_model=None,
                           extra="--plate_contact_offset_mm 0.5", gpu="1", container="furnace_kos")
    tg = SW.tag_of("rx_sweep", 1.0, 3.0, -10.0)
    assert tg == "rx_sweep_t1_s3_rx-10.0"
    assert SW.tag_of("x", 1, 3, 3.0) != SW.tag_of("x", 1, 3, 3.4)
    c = SW.demo_cmd(a, 1.0, 3.0, -10.0, tg)
    assert c[:5] == ["docker", "exec", "-e", "CUDA_VISIBLE_DEVICES=1", "furnace_kos"]
    for flag, val in (("--overlay", "/kos_workspace/isaac/furnace/config/ingot.yaml"), ("--grasp_rx_deg", "-10"),
                      ("--plate_t_mm", "1"), ("--squeeze_mm", "3"), ("--plate_contact_offset_mm", "0.5"), ("--tag", tg)):
        assert c[c.index(flag) + 1] == val
    # 데모가 실제로 받는 인자인지 (오타 방지): 데모 소스의 add_argument 목록과 대조
    src = open(os.path.join(HERE, "..", "run_robot_charge_demo.py")).read()
    for flag in (x for x in c if x.startswith("--")):
        assert f'"{flag}"' in src, flag


@pytest.mark.skipif(not os.path.exists(A.DEFAULT_MODEL), reason="model not trained")
def test_finetune_improves_on_shifted_physics(tmp_path, monkeypatch):
    """핀 깊이가 기하 모델의 0.6 배로 나오는 가짜 '물리' 로그: 섞어 학습한 모델이 빼 둔 실행에서 기본 모델보다 낫다."""
    import finetune_grasp_angle_physx as FT
    for i, rx in enumerate(np.linspace(-28, 28, 15)):
        write_fake_run(str(tmp_path), f"r{i:02d}", float(rx), seed=i, depth_scale=0.6)
    write_fake_run(str(tmp_path), "other_plate", 0.0, plate=(0.5, 0.3, 0.01))
    rep_p = tmp_path / "rep.json"
    monkeypatch.setattr(sys, "argv", ["x", "--logs", str(tmp_path / "*" / "log.csv"), "--model_out", str(tmp_path / "m.npz"),
                                      "--report", str(rep_p), "--n_synth", "4000", "--quick"])
    FT.main()
    rep = json.load(open(rep_p))
    assert "other_plate" in rep["runs"]["skipped"]
    assert not set(rep["runs"]["train"]) & set(rep["runs"]["test"])
    ho = rep["physx_heldout_runs"]
    assert ho["finetuned"]["ry_deg"]["rmse"] < ho["base_synthetic_only"]["ry_deg"]["rmse"]
    assert ho["finetuned"]["rx_deg"]["rmse"] < ho["prior0"]["rx_deg"]["rmse"]
