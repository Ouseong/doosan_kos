import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "sim"))
import grasp_angle_net as A  # noqa: E402
import grasp_geometry as G  # noqa: E402

INGOT = (0.297, 0.210, 0.001)
INS = 0.03


@pytest.mark.parametrize("seed", range(10))
def test_shift_model_matches_grasp_geometry(seed):
    """jaw 이동량을 직접 받는 관측 모델이 원래 pin_displacements 와 같은 값을 낸다 (두꺼운 판, opening 규약)."""
    rng = np.random.default_rng(seed)
    PS = (0.5, 0.3, 0.01)
    err = dict(dx=rng.uniform(-0.002, 0.002), dy=rng.uniform(-0.02, 0.02), dz=rng.uniform(-0.008, 0.008),
               rx=np.deg2rad(rng.uniform(-20, 20)), ry=np.deg2rad(rng.uniform(-3, 3)), rz=np.deg2rad(rng.uniform(-3, 3)))
    T = G.plate_in_S(PS, INS, err)
    dp0, dn0, _, _ = G.pin_displacements(T, PS, 0.0)
    s = G.shift_from_opening(0.0)
    dp, dn = A.pin_displacements_shift(T, PS, s, s)
    assert np.allclose(dp, dp0) and np.allclose(dn, dn0)


def test_thin_plate_needs_overclose():
    """1 mm 판은 opening 0 (핀 끝 간격 2 mm) 에서는 닿지 않고, 더 닫아야 닿는다."""
    T = G.plate_in_S(INGOT, INS)
    s = G.shift_from_opening(0.0)
    dp, dn = A.pin_displacements_shift(T, INGOT, s, s)
    assert dp.max() == 0 and dn.max() == 0
    dp, dn = A.pin_displacements_shift(T, INGOT, INGOT[2] / 2 - 0.003, INGOT[2] / 2 - 0.003)
    assert (dp > 0).sum() >= 10 and np.allclose(dp[dp > 0], 0.003)


def test_features_and_angles_roundtrip():
    X, Y, aux = A.sample_grasps(20, INGOT, INS, np.random.default_rng(0))
    assert X.shape == (20, 102) and Y.shape == (20, 5)
    for i in range(20):
        e = aux["err"][i]
        rx, ry, rz = A.angles_from_T(G.plate_in_S(INGOT, INS, e))
        assert np.allclose([rx, ry, rz], np.degrees([e["rx"], e["ry"], e["rz"]]), atol=1e-6)
        assert np.allclose(Y[i, :3], [rx, ry, rz], atol=1e-6)
        o = A.offset_from_T(G.plate_in_S(INGOT, INS, e), INGOT, INS)
        assert np.allclose([o["rx_deg"], o["dx_mm"], o["dy_mm"], o["dz_mm"]],
                           [np.degrees(e["rx"]), e["dx"] * 1e3, e["dy"] * 1e3, e["dz"] * 1e3], atol=1e-6)


def test_no_gt_input():
    import inspect
    params = inspect.signature(A.GraspAngleNet.predict).parameters
    assert not any("pose" in p or "gt" in p for p in params)


@pytest.mark.skipif(not os.path.exists(A.DEFAULT_MODEL), reason="model not trained (run train_grasp_angle.py)")
def test_trained_model_accuracy():
    """저장된 모델: 새 난수 표본에서 rx 가 사전값(0)보다 훨씬 낫고 ry, rz 는 1° 안."""
    net = A.GraspAngleNet.load()
    X, Y, _ = A.sample_grasps(800, INGOT, INS, np.random.default_rng(987654))
    rmse = np.sqrt(np.mean((net.forward(X) - Y) ** 2, axis=0))
    prior = np.sqrt(np.mean(Y ** 2, axis=0))
    assert rmse[0] < 0.4 * prior[0], rmse           # rx
    assert rmse[1] < 1.0 and rmse[2] < 1.0, rmse    # ry, rz [deg]


@pytest.mark.skipif(not os.path.exists(A.DEFAULT_MODEL), reason="model not trained")
def test_predict_sign_of_rx():
    net = A.GraspAngleNet.load()
    s = INGOT[2] / 2 - 0.003
    for rx in (-20.0, 20.0):
        dp, dn = A.pin_displacements_shift(G.plate_in_S(INGOT, INS, dict(rx=np.deg2rad(rx))), INGOT, s, s)
        p = net.predict(dp, dn, s, s)
        assert p["ok"] and np.sign(p["rx_deg"]) == np.sign(rx) and abs(p["rx_deg"] - rx) < 8.0
