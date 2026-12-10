"""접촉·턱 상태 판정(contact_status) 검사: 파지 전 / 양쪽 / 한쪽 / 약한 접촉 / 턱 열림. Isaac 불필요.
  ~/venvs/furnace_newton/bin/python -m pytest isaac/furnace/tests/test_tactile_contact.py -q
"""
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "sim"))

from tactile_ai_link import contact_status  # noqa: E402

T = 0.010
Z = np.zeros(25)


def pressed(n, d=0.002):
    a = np.zeros(25); a[:n] = d
    return a


def test_before_grasp_jaw_open_no_contact():
    c = contact_status(Z, Z, 0.031, 0.031, T)               # 열림 (자유 끝 간격 62 mm)
    assert c["jaw_state"] == "open" and c["contact_state"] == "none" and not c["synthetic_valid"]


def test_both_sides_closed_is_valid():
    c = contact_status(pressed(15), pressed(15), 0.0031, 0.0031, T)
    assert c["jaw_state"] == "closed" and c["contact_state"] == "both" and c["synthetic_valid"]


def test_one_side_contact_withheld_not_zero_both():
    c = contact_status(pressed(10), Z, 0.0031, 0.0031, T)
    assert c["contact_state"] == "one_side" and not c["synthetic_valid"] and c["pressed_p"] == 10 and c["pressed_n"] == 0
    assert "one_side" in c["synthetic_withheld_reason"]


def test_weak_contact_withheld():
    c = contact_status(pressed(5, 0.0004), pressed(5, 0.0004), 0.0049, 0.0049, T)
    assert c["contact_state"] == "both" and c["weak_contact"] and not c["synthetic_valid"]


def test_jaw_open_but_touching_withheld():
    c = contact_status(pressed(3), pressed(3), 0.008, 0.008, T)   # 자유 끝 간격 16 mm > 두께 + 2 mm
    assert c["jaw_state"] == "open" and not c["synthetic_valid"] and c["synthetic_withheld_reason"] == "jaw open"
