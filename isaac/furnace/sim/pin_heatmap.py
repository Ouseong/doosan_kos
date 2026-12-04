"""
핀 변위 히트맵 그림 (matplotlib, Agg). 두 jaw 의 5×5 핀 깊이 + 추정한 판 가장자리 선·각도.

draw(dp, dn, pred=..., gt=..., analytic=...) → Figure.  좌표는 그리퍼 S 프레임의 (y, z) [mm]:
가로 = y, 세로 = z (아래 = 손가락 끝, 위 = 몸체). 두 장 모두 같은 방향(+X 에서 본 모습)으로 그린다.
"""

from __future__ import annotations

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from matplotlib.patches import Rectangle  # noqa: E402

from grasp_angle_net import CONTACT_EPS, edge_line_yz  # noqa: E402
from grasp_geometry import PIN_HALF, PIN_YZ  # noqa: E402


def _panel(ax, d, title, vmax, ylabel=True):
    cmap = plt.get_cmap("inferno")
    for (y, z), v in zip(PIN_YZ * 1e3, np.asarray(d) * 1e3):
        hit = v > CONTACT_EPS * 1e3
        ax.add_patch(Rectangle((y - PIN_HALF * 1e3, z - PIN_HALF * 1e3), 2 * PIN_HALF * 1e3, 2 * PIN_HALF * 1e3,
                               facecolor=cmap(min(v / vmax, 1.0)) if hit else "#e9ecef",
                               edgecolor="#495057", linewidth=0.8))
        if hit:
            ax.text(y, z, f"{v:.1f}", ha="center", va="center", fontsize=7,
                    color="white" if v / vmax < 0.6 else "black")
    ys, zs = PIN_YZ[:, 0] * 1e3, PIN_YZ[:, 1] * 1e3
    ax.set_xlim(ys.min() - 12, ys.max() + 12)
    ax.set_ylim(zs.min() - 12, zs.max() + 12)
    ax.set_aspect("equal")
    ax.set_title(title, fontsize=10)
    ax.set_xlabel("S.y [mm]")
    if ylabel:
        ax.set_ylabel("S.z [mm]  (↓ fingertip)")


def draw(dp, dn, insert_depth, pred=None, gt=None, analytic=None, title=None, stroke=0.012):
    """pred/gt/analytic: dict(rx_deg, ry_deg, rz_deg, dz_mm[, dx_mm]). 없는 것은 생략."""
    fig, axes = plt.subplots(1, 3, figsize=(13.5, 4.3), gridspec_kw={"width_ratios": [1, 1, 1.05]})
    vmax = stroke * 1e3
    _panel(axes[0], dp, "+X jaw pin depth [mm]", vmax)
    _panel(axes[1], dn, "−X jaw pin depth [mm]", vmax, ylabel=False)
    for src, color, ls, label in ((gt, "#2b8a3e", "-", "GT"), (analytic, "#868e96", ":", "analytic"), (pred, "#1c7ed6", "--", "AI")):
        if not src:
            continue
        e = edge_line_yz(src.get("rx_deg", 0.0), src.get("dz_mm", 0.0), insert_depth) * 1e3
        for ax in axes[:2]:
            ax.plot(e[:, 0], e[:, 1], color=color, ls=ls, lw=2.0, label=f"{label} edge")
    axes[0].legend(loc="upper right", fontsize=7, framealpha=0.9)
    sm = plt.cm.ScalarMappable(cmap="inferno", norm=plt.Normalize(0, vmax))
    fig.colorbar(sm, ax=axes[:2], fraction=0.03, pad=0.02, label="pin depth [mm]")
    ax = axes[2]
    ax.axis("off")
    rows = [("", "rx°", "ry°", "rz°", "dz mm")]
    for name, src in (("AI", pred), ("analytic", analytic), ("GT", gt)):
        if src:
            rows.append((name,) + tuple(f"{src.get(k, float('nan')):+.1f}" for k in ("rx_deg", "ry_deg", "rz_deg", "dz_mm")))
    tb = ax.table(cellText=rows, loc="center", cellLoc="center", colWidths=[0.28, 0.18, 0.18, 0.18, 0.2])
    tb.auto_set_font_size(False)
    tb.set_fontsize(10)
    tb.scale(1.0, 1.7)
    for j in range(len(rows[0])):
        tb[0, j].set_facecolor("#dee2e6")
    ax.set_title("grasp angle (gripper frame S)", fontsize=10)
    if title:
        fig.suptitle(title, fontsize=11)
    return fig


def save(path, *a, **k):
    fig = draw(*a, **k)
    fig.savefig(path, dpi=150, bbox_inches="tight")
    plt.close(fig)
    return path
