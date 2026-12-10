"""놓기 직전 재확인 판단 (tactile_ai_link.recheck_decision) 검사. 순수 함수, Isaac 불필요.
  ~/venvs/furnace_newton/bin/python -m pytest isaac/furnace/tests/test_tactile_recheck.py -q
"""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "sim"))

from tactile_ai_link import recheck_decision  # noqa: E402

NOW = 1000.0


def fr(t, psi, status="estimate", scope="in: adapter angle-scope", age=0.05):
    return {"status": status, "angles_deg": ({"in_plane_psi_deg": psi, "tilt_beta_deg": 0.0, "tilt_gamma_deg": 0.0}
                                              if status == "estimate" else None),
            "candidate_angles_deg": {"in_plane_psi_deg": psi, "tilt_beta_deg": 0.0, "tilt_gamma_deg": 0.0},
            "angle_scope": scope, "source_timestamp_unix_s": NOW - age, "t_sim": t, "reasons": [] if status == "estimate" else ["x"]}


def test_valid_latest_uses_recent_consecutive_frames():
    hist = [fr(4.3, -16.0), fr(4.4, -16.4), fr(4.5, -16.2)]
    med, info = recheck_decision(fr(4.6, -16.6), hist, NOW)
    assert med is not None and info["used_frames"] == 4
    assert abs(med["in_plane_psi_deg"] + 16.3) < 1e-6


def test_latest_abstain_blocks_even_with_good_history():
    hist = [fr(4.3, -16.0), fr(4.4, -16.4), fr(4.5, -16.2)]
    med, info = recheck_decision(fr(4.6, -16.0, status="abstain"), hist, NOW)
    assert med is None and "latest frame abstained" in info["reason"]


def test_latest_stale_blocks():
    med, info = recheck_decision(fr(4.6, -16.0, age=2.5), [fr(4.5, -16.0)], NOW)
    assert med is None and "stale" in info["reason"]


def test_future_dated_blocks():
    med, info = recheck_decision(fr(4.6, -16.0, age=-1.0), [fr(4.5, -16.0)], NOW)
    assert med is None and "stale" in info["reason"]


def test_latest_out_of_scope_blocks():
    med, info = recheck_decision(fr(4.6, -16.0, scope="out: inward z 12 mm"), [fr(4.5, -16.0)], NOW)
    assert med is None and "outside" in info["reason"]


def test_abstain_in_history_cuts_the_run():
    # 과거 정상(-1°) → 보류 → 최신 정상(-16°): 보류 이전 기록은 섞지 않는다
    hist = [fr(4.2, -1.0), fr(4.3, -1.0), fr(4.4, 0.0, status="abstain"), fr(4.5, -16.0)]
    med, info = recheck_decision(fr(4.6, -16.4), hist, NOW)
    assert info["used_frames"] == 2 and abs(med["in_plane_psi_deg"] + 16.2) < 1e-6


def test_old_frames_outside_window_ignored():
    hist = [fr(3.0, -1.0), fr(3.1, -1.0)]
    med, info = recheck_decision(fr(4.6, -16.0), hist, NOW)
    assert med is None and info["used_frames"] == 1


def test_candidate_values_never_used_when_abstain():
    latest = fr(4.6, 25.0, status="abstain")          # 후보값 25° 가 있어도
    med, _ = recheck_decision(latest, [fr(4.5, 25.0, status="abstain")], NOW)
    assert med is None
