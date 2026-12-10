"""
발표용 P5: 투입각 후보 비교 (밝은 배경, 큰 글씨). 원본 = output/furnace/angle_sweep/ingot_al_k2/sweep.csv (Newton MPM 시뮬레이션).
  ~/venvs/furnace_newton/bin/python isaac/furnace/make_angle_candidates_figure.py OUT.png
"""
import csv
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
plt.rcParams.update({"font.family": ["Noto Sans CJK KR", "DejaVu Sans"], "axes.unicode_minus": False})
rows = [r for r in csv.DictReader(open(os.path.join(ROOT, "output", "furnace", "angle_sweep", "ingot_al_k2", "sweep.csv")))
        if r.get("entry_wall_contact") != "True"]
rows.sort(key=lambda r: (round(float(r["above_surface_mass_peak"]), 3), float(r["max_splash_height"])))
fig, axs = plt.subplots(1, 2, figsize=(20, 8.4), dpi=110, facecolor="white", gridspec_kw={"width_ratios": [1.15, 1]})
lab = [f"α {90 - float(r['tilt_deg']):.0f}°\n면내 {float(r['inplane_deg']):.0f}°\nh {float(r['height_m']):.2f} m" for r in rows]
col = ["#16a34a"] + ["#a8a29e"] * (len(rows) - 2) + ["#dc2626"]
for ax, key, sc, title, unit in ((axs[0], "above_surface_mass_peak", 1000, "액면 위(+2 cm)로 튄 용탕 질량 (피크)", "g"),
                                 (axs[1], "max_splash_height", 100, "최대 튐 높이", "cm")):
    v = [float(r[key]) * sc for r in rows]
    ax.bar(range(len(rows)), v, color=col, edgecolor="#44403c")
    for i, x in enumerate(v):
        ax.text(i, x + max(v) * 0.015, f"{x:.0f}" if unit == "g" else f"{x:.1f}", ha="center", va="bottom", fontsize=15, weight="bold")
    ax.set_xticks(range(len(rows))); ax.set_xticklabels(lab, fontsize=13)
    ax.set_title(title + f" [{unit}]", fontsize=20, weight="bold", pad=12)
    ax.tick_params(axis="y", labelsize=13); ax.grid(axis="y", alpha=0.3); ax.set_facecolor("white")
    for s_ in ("top", "right"):
        ax.spines[s_].set_visible(False)
fig.suptitle("인곳 투입각 후보 비교 — 왼쪽부터 sweep 점수 순 (초록 = 선택, 빨강 = splash 가장 큰 후보)", fontsize=22, weight="bold", y=0.99)
fig.text(0.5, 0.015, "Newton MPM 시뮬레이션 · dx 18 mm · 1.3 s · 정지 상태로 놓기 · 도가니 중심에서 0.15 m · 높이 h 는 각도마다 로봇 최대 높이(같은 높이 비교 아님) · "
                     "알루미늄 용탕 2375 kg/m³, 0.00126 Pa·s · k=2 조정값 — 실물 용탕 예측 아님 · 로봇이 닿지 못하는 5 조합 제외",
         ha="center", fontsize=12.5, color="#44403c")
fig.tight_layout(rect=(0, 0.05, 1, 0.94))
fig.savefig(sys.argv[1], facecolor="white")
print("saved", sys.argv[1])
