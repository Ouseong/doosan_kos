"""판 위 그리퍼 핀 배열 영역의 회전 부호(footprint_angle_in_plate_deg) 검사. ψ 는 그리퍼 기준 판 각도 → 판 기준은 역변환(≈ −ψ).
  ~/venvs/furnace_newton/bin/python -m pytest isaac/furnace/tests/test_panel_footprint.py -q
"""
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "sim"))

from tactile_ai_link import footprint_angle_in_plate_deg  # noqa: E402


def rot(p, b=0.0, g=0.0):
    p, b, g = np.radians([p, b, g])
    rx = np.array([[1, 0, 0], [0, np.cos(p), -np.sin(p)], [0, np.sin(p), np.cos(p)]])
    ry = np.array([[np.cos(b), 0, np.sin(b)], [0, 1, 0], [-np.sin(b), 0, np.cos(b)]])
    rz = np.array([[np.cos(g), -np.sin(g), 0], [np.sin(g), np.cos(g), 0], [0, 0, 1]])
    return ry @ rz @ rx                                       # 모델 정의 R_GO = Ry(β) Rz(γ) Rx(ψ)


def test_footprint_sign_is_minus_psi():
    for psi in (-30, -11.2, 0, 7.6, 25):
        assert abs(footprint_angle_in_plate_deg(rot(psi)) + psi) < 1e-9


def test_footprint_consistent_with_edge_seen_by_gripper():
    # 그리퍼에서 본 판 가장자리 방향(O.y 를 G 로) 의 각이 +ψ 이면, 판에서 본 그리퍼 핀 열 방향은 −ψ (역변환)
    R = rot(12.0, 3.0, -2.0)
    edge_in_G = R @ np.array([0, 1.0, 0])
    a_edge = np.degrees(np.arctan2(edge_in_G[2], edge_in_G[1]))
    assert abs(footprint_angle_in_plate_deg(R) + a_edge) < 0.5
