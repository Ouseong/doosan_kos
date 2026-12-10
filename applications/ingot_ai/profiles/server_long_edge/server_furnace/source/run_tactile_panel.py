"""
촉각 AI · 투입각 패널 (Newton splash 창 옆에 띄우는 별도 창). 시뮬레이션 전용 — 로봇/실물 드라이버와 통신하지 않는다.

화면: 카드 4개 (핀 눌림 / 인곳 파지 위치·자세 / 투입 계획 / 실행 결과). 긴 설명은 '상세 보기' 로 접는다.
정답 값(초록)은 평가 전용. 보류 값은 숫자 대신 '보류' + 이유 한 줄. candidate 값은 화면에 쓰지 않는다.
읽는 파일 (run_robot_charge_demo.py --tactile_ai ... --live_dir 와 run_splash_live.py 가 쓰는 같은 폴더):
  tactile_state.json  Isaac 프레임: AI 입력(핀/간격), 추정, 시뮬레이션 정답(평가 전용 칸), 계획/놓기 투입각
  result.json         Newton splash 결과 (입수 직전 alpha, splash 높이, 유출량)
  sweep.csv/best.json 각도 후보 비교 결과 (run_angle_sweep.py) → 권장 투입각
버튼: 측정 저장 → 각도 후보 비교 → 시뮬레이션 미리보기 (Newton 만, 권장 각도) → 시뮬레이션 실행 (Isaac 데모 다시 시작)
      미리보기/실행은 live_dir/request.json 으로 run_splash_live.py 에 요청한다.

  DISPLAY=:2 ~/venvs/furnace_newton/bin/python isaac/furnace/run_tactile_panel.py --live_dir output/furnace/live/ingot
"""
import argparse
import csv
import json
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))

ap = argparse.ArgumentParser()
ap.add_argument("--live_dir", required=True)
ap.add_argument("--overlay", default=os.path.join(HERE, "config", "ingot_floor.yaml"))
ap.add_argument("--sweep", default=os.path.join(ROOT, "output", "furnace", "angle_sweep", "ingot_al_k2", "sweep.csv"))
ap.add_argument("--heights_csv", default=os.path.join(ROOT, "output", "furnace", "angle_sweep", "drop_heights_center.csv"))
ap.add_argument("--save_dir", default=os.path.join(ROOT, "output", "furnace", "tactile_ai", "measurements"))
ap.add_argument("--geometry", default="+1010+40")
ap.add_argument("--snapshot", default=None, help="창 없이 현재 상태를 이 PNG 로 저장하고 끝낸다")
ap.add_argument("--save", action="store_true", help="--snapshot 과 함께: ① 측정 저장 버튼과 같은 동작 (PNG + measurements.csv)")
ap.add_argument("--review", action="store_true", help="--snapshot 과 함께: 저장된 상태 재생 (오래된 데이터 배너 대신 '저장된 상태' 표시)")
ap.add_argument("--details", action="store_true", help="--snapshot 과 함께: 상세 보기 펼친 상태로")
ap.add_argument("--compare", action="store_true", help="--snapshot 과 함께: ② 각도 후보 비교 버튼과 같은 동작 (angle_candidates.png)")
args = ap.parse_args()

import matplotlib  # noqa: E402
matplotlib.use("Agg" if args.snapshot else "TkAgg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.widgets import Button  # noqa: E402
import matplotlib.patches  # noqa: E402
import yaml  # noqa: E402

plt.rcParams.update({"font.family": ["Noto Sans CJK KR", "DejaVu Sans"], "axes.unicode_minus": False, "toolbar": "None"})
D = os.path.abspath(args.live_dir)
BG, FG, DIM, ACC = "#0b0b0e", "#f4f4f5", "#a1a1aa", "#f97316"
GT_C, AI_C, WARN = "#22c55e", "#38bdf8", "#f59e0b"
KEYS = ("in_plane_psi_deg", "tilt_beta_deg", "tilt_gamma_deg")
NAMES = ("ψ 면내", "β 기울기", "γ 기울기")
PIN = np.array([-24, -12, 0, 12, 24], float)


def rjson(p):
    try:
        return json.load(open(p))
    except Exception:
        return None


def rotation(a):                                       # 모델 정의 R_GO = Ry(beta) Rz(gamma) Rx(psi) (sensor.rotation 과 같음)
    p, b, g = np.radians(a)
    rx = np.array([[1, 0, 0], [0, np.cos(p), -np.sin(p)], [0, np.sin(p), np.cos(p)]])
    ry = np.array([[np.cos(b), 0, np.sin(b)], [0, 1, 0], [-np.sin(b), 0, np.cos(b)]])
    rz = np.array([[np.cos(g), -np.sin(g), 0], [np.sin(g), np.cos(g), 0], [0, 0, 1]])
    return ry @ rz @ rx


# ── 각도 후보 비교 결과 → 권장 투입각 ─────────────────────────────────────────────────────
def load_candidates():
    if not os.path.exists(args.sweep):
        return None
    rows = list(csv.DictReader(open(args.sweep)))
    best_info = rjson(os.path.join(os.path.dirname(args.sweep), "best.json")) or {}
    ok = [r for r in rows if r.get("entry_wall_contact") != "True"]
    ok.sort(key=lambda r: (round(float(r["above_surface_mass_peak"]), 3), float(r["max_splash_height"])))
    cand = [{"inplane": float(r["inplane_deg"]), "tilt": float(r["tilt_deg"]), "alpha": 90.0 - float(r["tilt_deg"]),
             "h": float(r["height_m"]) if r.get("height_m") else None, "off": float(r["offset_m"]) if r.get("offset_m") else None,
             "mass_g": float(r["above_surface_mass_peak"]) * 1000, "max_cm": float(r["max_splash_height"]) * 100} for r in ok]
    unreach = []
    if os.path.exists(args.heights_csv):
        unreach = [(float(r["inplane_deg"]), float(r["tilt_deg"])) for r in csv.DictReader(open(args.heights_csv))
                   if not r.get("height_m")]
    fl = (yaml.safe_load(open(args.overlay)) or {}).get("fluid", {}) if args.overlay else {}
    k = ((yaml.safe_load(open(args.overlay)) or {}).get("fluid_res", {}) or {}).get("subgrid_thickness_k")
    return {"cand": cand, "unreach": unreach, "excluded_wall": len(rows) - len(ok), "best_info": best_info,
            "fluid": f"Al 용탕 ρ {fl.get('density')} kg/m³, μ {fl.get('viscosity')} Pa·s, k {k} (조정값)"}


CANDS = load_candidates()


# ── 창 ────────────────────────────────────────────────────────────────────────────────────
from matplotlib.patches import FancyBboxPatch, Rectangle  # noqa: E402

CARD, EDGE, RED, GEO_C = "#16161b", "#3f3f46", "#ef4444", "#e879f9"
fig = plt.figure("Tactile AI panel (simulation only)", figsize=(9.6, 11.6), facecolor=BG)
if not args.snapshot:
    plt.ion()
    plt.show(block=False)
    try:
        fig.canvas.manager.window.geometry(args.geometry)
        fig.canvas.manager.window.attributes("-topmost", 1)
        fig.canvas.mpl_connect("close_event", lambda _e: os._exit(0))
    except Exception:
        pass


def T(x, y, s, **kw):
    return fig.text(x, y, s, color=kw.pop("color", FG), va=kw.pop("va", "center"), **kw)


def card(x, y, w, h, title):
    fig.patches.append(FancyBboxPatch((x, y), w, h, boxstyle="round,pad=0,rounding_size=0.008", transform=fig.transFigure,
                                      fc=CARD, ec=EDGE, lw=1.2, zorder=-10))
    T(x + 0.015, y + h - 0.018, title, fontsize=12, weight="bold", color="#fafafa")


def style(ax):
    ax.set_facecolor(CARD)
    ax.tick_params(colors="#71717a", labelsize=7)
    for s_ in ax.spines.values():
        s_.set_color(EDGE)


def chip(x, y, s, fc, fg="#0b0b0e", fs=8.5, ha="left"):
    return fig.text(x, y, s, fontsize=fs, color=fg, ha=ha, va="center", weight="bold",
                    bbox=dict(boxstyle="round,pad=0.3", fc=fc, ec="none"))


# 상단: 제목, 짧은 표시(입력 종류 · Newton 기준), 상태, 이전 데이터 배너
T(0.03, 0.977, "촉각 AI", fontsize=17, weight="bold")
chip_src = chip(0.17, 0.977, "", "#a1a1aa")
chip_newton = chip(0.33, 0.977, "Newton: 계획 자세 기준", "#a1a1aa")
badge = chip(0.97, 0.977, "", "#22c55e", ha="right", fs=10)
stale = fig.text(0.5, 0.949, "", fontsize=10.5, color="#0b0b0e", ha="center", va="center", weight="bold",
                 bbox=dict(boxstyle="round,pad=0.35", fc=WARN, ec="none"))

# 카드 1: 핀 눌림
card(0.02, 0.675, 0.96, 0.255, "핀 눌림 (mm)")
VMAX = 8.0
axL = fig.add_axes([0.07, 0.69, 0.30, 0.205]); axR = fig.add_axes([0.45, 0.69, 0.30, 0.205])
ims, cell_txt, zero_dots = [], [], []
for ax, nm in ((axL, "왼쪽 jaw"), (axR, "오른쪽 jaw")):
    style(ax)
    ims.append(ax.imshow(np.zeros((5, 5)), origin="lower", vmin=0, vmax=VMAX, cmap="magma", extent=(-30, 30, -30, 30)))
    for v in np.arange(-30, 31, 12):
        ax.axhline(v, color="#52525b", lw=0.8); ax.axvline(v, color="#52525b", lw=0.8)
    ax.set_xticks([]); ax.set_yticks([])
    ax.set_title(nm, color=DIM, fontsize=9, pad=3)
    cell_txt.append([[ax.text(y, z, "", ha="center", va="center", fontsize=9, weight="bold") for y in PIN] for z in PIN])
    zero_dots.append(ax.scatter(np.zeros(0), np.zeros(0), s=10, c="#71717a"))
cax = fig.add_axes([0.77, 0.69, 0.012, 0.205])
cb = fig.colorbar(ims[0], cax=cax)
cb.ax.tick_params(colors=DIM, labelsize=7)
pin_info = T(0.83, 0.84, "", fontsize=10.5, color=FG)
pin_info2 = T(0.83, 0.80, "", fontsize=8.5, color=DIM)

# 카드 2: 인곳 파지 위치·자세
card(0.02, 0.36, 0.96, 0.305, "인곳 파지 위치·자세")
axP = fig.add_axes([0.06, 0.39, 0.46, 0.225]); style(axP)
axP.set_xlabel("긴 변 방향 y (mm)", color=DIM, fontsize=8); axP.set_ylabel("안쪽 z (mm)", color=DIM, fontsize=8)
plate_patch = Rectangle((-148.5, 0), 297, 105, fc="#26262c", ec="#a1a1aa", lw=1.2)
axP.add_patch(plate_patch)
axP.plot([-148.5, 148.5], [0, 0], color=ACC, lw=3.5, solid_capstyle="butt")
edge_lbl = axP.text(146, 2, "잡는 긴 변", color=ACC, fontsize=8, ha="right", va="bottom")
top_lbl = axP.text(-146, 0, "", color=DIM, fontsize=7, ha="left", va="top")
# 판 전체 미리보기 (297 × 105 mm, 잡는 변 = 아래 주황)
axT = fig.add_axes([0.40, 0.618, 0.11, 0.04]); axT.axis("off"); axT.set_aspect("equal")
T(0.385, 0.638, "판 전체", fontsize=7.5, color=DIM, ha="right")
axT.add_patch(Rectangle((-148.5, 0), 297, 105, fc="#26262c", ec="#a1a1aa", lw=0.8))
axT.plot([-148.5, 148.5], [0, 0], color=ACC, lw=2)
axT.set_xlim(-175, 175); axT.set_ylim(-30, 112)
zoom_box = Rectangle((-160, -20), 320, 65, fc="none", ec=DIM, lw=0.6, ls="--")
axT.add_patch(zoom_box)
gt_t, = axT.plot([], [], "o", mfc="none", mec=GT_C, mew=1.2, ms=5)
ai_t, = axT.plot([], [], "s", color=AI_C, ms=4)
gt_pt, = axP.plot([], [], "o", mfc="none", mec=GT_C, mew=2.2, ms=11, label="시뮬 정답(평가)")
ai_pt, = axP.plot([], [], "s", color=AI_C, ms=8, label="AI")
geo_pt, = axP.plot([], [], "D", color=GEO_C, ms=8, label="기하")
axP.legend(loc="upper left", fontsize=7, facecolor=CARD, edgecolor=EDGE, labelcolor=FG, ncol=3)
pos_center = axP.text(0, 22, "", color=WARN, fontsize=13, weight="bold", ha="center", va="center")
gt_out = axP.text(0, 0, "", color=GT_C, fontsize=8, ha="left", va="center")
pos_art = []


def big(x, y, label):
    T(x, y + 0.024, label, fontsize=9, color=DIM)
    v = T(x, y - 0.004, "--", fontsize=20, weight="bold")
    sub = T(x, y - 0.031, "", fontsize=8.5, color=DIM)
    return v, sub


psi_v, psi_sub = big(0.56, 0.585, "파지 면내각 ψ")
ax_psi = fig.add_axes([0.88, 0.55, 0.07, 0.07]); ax_psi.set_aspect("equal"); ax_psi.axis("off")
y_v, y_sub = big(0.56, 0.495, "파지 위치 y (긴 변)")
z_v, z_sub = big(0.76, 0.495, "파지 위치 z (안쪽)")
geo_line = T(0.56, 0.41, "", fontsize=9, color=GEO_C)
pos_note = chip(0.97, 0.647, "", "#38bdf8", ha="right", fs=8)

# 카드 3: 투입 계획
card(0.02, 0.252, 0.96, 0.103, "투입 계획")
rec_v, rec_sub = big(0.05, 0.293, "권장 투입각 α")
rec_sub.set_text("")
ax_a1 = fig.add_axes([0.17, 0.268, 0.11, 0.06]); ax_a1.axis("off")
cmd_v, cmd_sub = big(0.36, 0.293, "명령 α")
basis = T(0.58, 0.300, "", fontsize=9, color=DIM, linespacing=1.4)

# 카드 4: 실행 결과
card(0.02, 0.085, 0.96, 0.157, "실행 결과")
rel_v, rel_sub = big(0.05, 0.16, "실제 놓기 α")
ax_a2 = fig.add_axes([0.16, 0.137, 0.11, 0.06]); ax_a2.axis("off")
err_v, err_sub = big(0.31, 0.16, "전체 자세 오차 (평가)")
spl_v, spl_sub = big(0.56, 0.16, "splash 최대 높이")
rc_v, rc_sub = big(0.78, 0.16, "놓기 직전 재확인")
msg = T(0.97, 0.072, "", fontsize=8.5, color=DIM, ha="right")

# 상세 보기 (접힘)
details = fig.text(0.5, 0.52, "", fontsize=8.2, color=FG, ha="center", va="center", family=["DejaVu Sans Mono", "Noto Sans CJK KR"],
                   bbox=dict(boxstyle="round,pad=0.8", fc="#0b0b0e", ec=EDGE, alpha=0.97), zorder=20, visible=False)


def mkbtn(x, label, fn, col="#27272a", w=0.18):
    b = Button(fig.add_axes([x, 0.015, w, 0.045]), label, color=col, hovercolor="#3f3f46")
    b.label.set_color(FG); b.label.set_fontsize(11)
    b.on_clicked(fn)
    return b

def fmt(v, nd=1, unit="°"):
    return "--" if v is None else f"{v:.{nd}f}{unit}"


STATE = {"s": None, "res": None, "rel": None}


def request(action):
    if not os.path.isdir(D):
        msg.set_text("Newton 창 없음"); return
    tmp = os.path.join(D, ".request.json.tmp")
    json.dump({"action": action, "t": time.time()}, open(tmp, "w"))
    os.replace(tmp, os.path.join(D, "request.json"))
    msg.set_text({"preview": "미리보기 요청", "demo": "실행 요청"}.get(action, action))


def on_save(_e):
    s, res = STATE["s"], STATE["res"] or {}
    if not s:
        msg.set_text("저장할 프레임 없음"); return
    os.makedirs(args.save_dir, exist_ok=True)
    tag = f"{s['run_id']}_f{s['frame_id']:04d}"
    fig.savefig(os.path.join(args.save_dir, f"{tag}.png"), dpi=90, facecolor=BG)
    entry = (res.get("entry") or {}).get("alpha_deg")
    m = res.get("metrics") or {}
    fields = ["run_id", "frame_id", "timestamp", "profile", "input_source", "true_psi", "true_beta", "true_gamma",
              "est_psi", "est_beta", "est_gamma", "interval_psi", "interval_beta", "interval_gamma", "status", "reasons",
              "true_grasp_xyz_mm", "est_grasp_xyz_mm", "target_alpha_deg", "release_alpha_deg", "entry_alpha_deg",
              "splash_height_m", "fluid_config", "seed", "phase", "true_alpha_now_deg", "ai_alpha_now_deg", "png"]
    p = os.path.join(args.save_dir, "measurements.csv")
    new = not os.path.exists(p)
    with open(p, "a", newline="") as f:
        w = csv.DictWriter(f, fieldnames=fields)
        if new:
            w.writeheader()
        for src, pr in s["predictions"].items():
            est, itv, gt = pr.get("angles_deg") or {}, pr.get("interval_halfwidth_deg") or {}, s["gt_eval_only"]
            w.writerow({"run_id": s["run_id"], "frame_id": s["frame_id"], "timestamp": s["timestamp_unix_s"],
                        "profile": s["model"]["profile"], "input_source": src,
                        **{f"true_{n}": gt["angles_deg"][k] for k, n in zip(KEYS, ("psi", "beta", "gamma"))},
                        **{f"est_{n}": est.get(k) for k, n in zip(KEYS, ("psi", "beta", "gamma"))},
                        **{f"interval_{n}": itv.get(k) for k, n in zip(KEYS, ("psi", "beta", "gamma"))},
                        "status": pr["status"], "reasons": ";".join(pr.get("reasons", [])),
                        "true_grasp_xyz_mm": json.dumps(np.round(gt.get("projected_grasp_mm") or gt.get("grasp_xyz_O_mm"), 2).tolist()),
                        "est_grasp_xyz_mm": json.dumps([None, ((s.get("position_predictions") or {}).get(src, {}).get("position_mm") or {}).get("along_edge_y"),
                                                        ((s.get("position_predictions") or {}).get(src, {}).get("position_mm") or {}).get("inward_z")])
                        if (s.get("position_predictions") or {}).get(src) else "null",
                        "target_alpha_deg": (s.get("plan") or {}).get("target_alpha_deg"),
                        "release_alpha_deg": (s.get("release") or {}).get("release_alpha_deg"),
                        "entry_alpha_deg": entry, "splash_height_m": m.get("max_splash_height"),
                        "fluid_config": CANDS["fluid"] if CANDS else None, "seed": s.get("seed"), "phase": s["phase"],
                        "true_alpha_now_deg": gt["alpha_now_deg"], "ai_alpha_now_deg": s["ai_alpha_now_deg"].get(src),
                        "png": f"{tag}.png"})
    msg.set_text(f"저장됨 · {tag}")


def on_compare(_e):
    if not CANDS:
        msg.set_text("후보 비교 결과 없음"); return
    c = CANDS["cand"]
    f2, ax = plt.subplots(figsize=(8.5, 4.6), facecolor=BG)
    ax.set_facecolor(BG)
    lab = [f"α{x['alpha']:.0f}°\nφ{x['inplane']:.0f}°" for x in c]
    ax.bar(range(len(c)), [x["mass_g"] for x in c], color=[ACC if i == 0 else "#52525b" for i in range(len(c))])
    for i, x in enumerate(c):
        ax.text(i, x["mass_g"] + 8, f"{x['max_cm']:.1f} cm\nh {x['h']:.2f} m", ha="center", fontsize=7, color=FG)
    ax.set_xticks(range(len(c))); ax.set_xticklabels(lab, color=FG, fontsize=8)
    ax.set_ylabel("액면 위(+2 cm) 튄 질량 피크 [g]", color=FG); ax.tick_params(colors=DIM)
    bi = CANDS["best_info"]
    ax.set_title(f"투입각 후보 비교 (Newton MPM dx {bi.get('voxel_m', 0) * 1000:.0f} mm, {bi.get('duration_s')} s, 정지 상태 놓기, "
                 f"높이 = 각도별 로봇 최대) — 시뮬레이션 데이터", color=FG, fontsize=8.5)
    f2.text(0.01, 0.01, f"{CANDS['fluid']}. 제외: 로봇 도달 불가 {len(CANDS['unreach'])} 조합, 벽 접촉 {CANDS['excluded_wall']}. "
                        "막대 위: 최대 튐 높이 / 놓는 높이", color=DIM, fontsize=7)
    f2.tight_layout(rect=(0, 0.04, 1, 1))
    os.makedirs(args.save_dir, exist_ok=True)
    f2.savefig(os.path.join(args.save_dir, "angle_candidates.png"), dpi=100, facecolor=BG)
    if not args.snapshot:
        f2.show()
    msg.set_text(f"후보 {len(c)}개 · 최소 α {c[0]['alpha']:.0f}°")



def toggle_details(_e):
    details.set_visible(not details.get_visible())


buttons = [mkbtn(0.02, "저장", on_save), mkbtn(0.215, "후보 비교", on_compare),
           mkbtn(0.41, "미리보기", lambda _e: request("preview")),
           mkbtn(0.605, "실행", lambda _e: request("demo"), col="#9a3412"),
           mkbtn(0.80, "상세 보기", toggle_details, w=0.18)]

SHORT = (("fewer than 2", "AI 보류 지속"), ("deadband", "변화 작음"), ("IK failed", "IK 실패"),
         ("touch the melt", "용탕 접촉 위험"), ("no release target", "목표 없음"), ("stale", "오래된 측정"), ("future-dated", "오래된 측정"), ("gap_outside", "범위 밖 (간격)"),
         ("unsupported reference gap", "범위 밖 (간격)"), ("outside", "범위 밖"), ("adapter_rejected", "범위 밖"),
         ("envelope", "범위 밖"), ("insufficient", "관측 부족"), ("edge_not_visible", "관측 부족"),
         ("unobservable", "관측 부족·모호"), ("uncertain", "관측 부족"), ("interval_too_wide", "불확실 (구간 넓음)"),
         ("saturated", "핀 포화"), ("residual", "모델 불일치"), ("no input", "입력 없음"))


def short_reason(reasons, key=None):
    rs = [r for r in (reasons or []) if r]
    if key:
        rs = [r for r in rs if key in r] + [r for r in rs if key not in r]
    for r in rs:
        for pat, txt in SHORT:
            if pat in r:
                return txt
    return rs[0][:24] if rs else ""


def setv(t, v, color=FG):
    t.set_text(v); t.set_color(color)


def draw_psi(psi):
    ax_psi.cla(); ax_psi.axis("off"); ax_psi.set_xlim(-1.2, 1.2); ax_psi.set_ylim(-1.2, 1.2)
    ax_psi.add_patch(Rectangle((-0.8, -0.8), 1.6, 1.6, fc="none", ec="#52525b", lw=1))
    ax_psi.plot([-1.1, 1.1], [0, 0], color="#52525b", lw=0.8, ls=":")
    if psi is not None:
        a = np.radians(psi)
        ax_psi.plot([-1.1 * np.cos(a), 1.1 * np.cos(a)], [-1.1 * np.sin(a), 1.1 * np.sin(a)], color=AI_C, lw=2.5)
    ax_psi.text(0, -1.25, "핀 배열 위 가장자리", color=DIM, fontsize=6, ha="center", va="top")


def draw_alpha(ax, a, col):
    ax.cla(); ax.axis("off"); ax.set_xlim(-1.3, 1.3); ax.set_ylim(-0.6, 1.2)
    ax.fill_between([-1.3, 1.3], -0.6, 0, color="#c2410c", alpha=0.55)
    ax.plot([-1.3, 1.3], [0, 0], color="#fdba74", lw=1.2)
    if a is not None:
        r = np.radians(a)
        ax.plot([0, 1.1 * np.cos(r)], [0.05, 0.05 + 1.1 * np.sin(r)], color=col, lw=4, solid_capstyle="round")
        th = np.linspace(0, r, 20)
        ax.plot(0.45 * np.cos(th), 0.05 + 0.45 * np.sin(th), color=DIM, lw=1)
    ax.text(-1.25, -0.5, "용탕 수면", color="#fde68a", fontsize=6, va="bottom")


def redraw():
    s = rjson(os.path.join(D, "tactile_state.json"))
    res = rjson(os.path.join(D, "result.json"))
    plan_src = (rjson(os.path.join(D, "plan_release.json")) or {}).get("source", "")
    STATE.update(s=s, res=res)
    m, entry = (res or {}).get("metrics") or {}, (res or {}).get("entry") or {}
    best = CANDS["cand"][0] if CANDS else None
    setv(rec_v, f"{best['alpha']:.0f}°" if best else "-- (비교 필요)")
    basis.set_text(f"면내 φ {best['inplane']:.0f}° · 높이 {best['h']:.2f} m\n후보 {len(CANDS['cand'])}개 중 splash 최소 ({best['max_cm']:.1f} cm)"
                   if best else "후보 비교 필요")
    draw_alpha(ax_a1, best["alpha"] if best else None, ACC)
    setv(spl_v, fmt(m["max_splash_height"] * 100, 1, " cm") if m else "--")
    spl_sub.set_text((f"입수 α {fmt(entry.get('alpha_deg'))} · 밖 {fmt(m.get('over_rim_mass_peak', 0) * 1000, 0, ' g')}"
                      if m else "") + (" · 미리보기" if plan_src.startswith("preview") else ""))
    for a_ in pos_art:
        a_.remove()
    pos_art.clear()
    if not s:
        setv(badge, " 대기 "); badge.get_bbox_patch().set_facecolor("#a1a1aa"); stale.set_visible(False)
        return
    age = time.time() - s["timestamp_unix_s"]
    src = s["primary_source"]
    pr, gt, rec = s["predictions"][src], s["gt_eval_only"], s["inputs"][src]
    pp = (s.get("position_predictions") or {}).get(src) or {}
    chip_src.set_text("합성 센서" if src == "scene_ray" else "PhysX 핀")
    if args.review:
        stale.set_text(" 저장된 상태 재생 (실시간 아님) "); stale.get_bbox_patch().set_facecolor("#a1a1aa"); stale.set_visible(True)
    elif age > 1.0:
        stale.set_text(f" 이전 데이터 · {age:.0f} s 전 측정 "); stale.get_bbox_patch().set_facecolor(WARN); stale.set_visible(True)
    else:
        stale.set_visible(False)
    ok = pr["status"] == "estimate"
    badge.set_text(" 추정 " if ok else " 보류 "); badge.get_bbox_patch().set_facecolor("#22c55e" if ok else WARN)
    # 카드 1: 핀
    shown = src
    if "left_depth_mm" not in rec:
        oth = [k for k in s["inputs"] if "left_depth_mm" in s["inputs"][k]]
        if oth:
            shown, rec = oth[0], s["inputs"][oth[0]]
    if "left_depth_mm" in rec:
        for j, key in enumerate(("left_depth_mm", "right_depth_mm")):
            M = np.array(rec[key]).reshape(5, 5)
            ims[j].set_data(M)
            zy, zz = [], []
            for i in range(5):
                for k in range(5):
                    v = M[i, k]
                    tt = cell_txt[j][i][k]
                    if v > 0.3:
                        tt.set_text(f"{v:.1f}"); tt.set_color("#0b0b0e" if v > VMAX * 0.55 else "#fafafa")
                    else:
                        tt.set_text(""); zy.append(PIN[k]); zz.append(PIN[i])
            zero_dots[j].set_offsets(np.c_[zy, zz] if zy else np.zeros((0, 2)))
        dep = (np.array(rec["left_depth_mm"]) + np.array(rec["right_depth_mm"])) / 2
        pin_info.set_text(f"눌린 핀 {int((dep > 0.6).sum())} / 25")
        pin_info2.set_text(f"간격 {rec['gap_mm']:.1f} mm" + ("" if shown == src else "\nPhysX 핀 표시\n(합성 입력 범위 밖)"))
    pos_note.set_text(s.get("position_note") or ""); pos_note.set_visible(bool(s.get("position_note")))
    # 카드 2: 위치 그림
    gp = gt.get("projected_grasp_mm")
    pe = pp.get("position_mm") or {}
    y, z = pe.get("along_edge_y"), pe.get("inward_z")
    hw = pp.get("interval_halfwidth_mm") or {}
    xs, zs = [-160, 160], [-20, 45]
    if gp:
        gt_pt.set_data([gp[1]], [gp[2]])
        xs += [gp[1]]; zs += [gp[2]]
        out = abs(gp[1]) > 149.5 or gp[2] < -1.0 or gp[2] > 106
        gt_out.set_text(f"  판 밖 (z {gp[2]:.1f})" if out else ""); gt_out.set_position((gp[1], gp[2]))
    axP.set_xlim(min(xs) - 15, max(xs) + 15); axP.set_ylim(min(zs) - 6, max(zs) + 12)
    top_lbl.set_text(f"↑ 판은 z = 105 mm 까지"); top_lbl.set_position((-146, max(zs) + 10))
    zoom_box.set_bounds(min(xs) - 15, min(zs) - 6, max(xs) - min(xs) + 30, max(zs) - min(zs) + 18)
    gt_t.set_data([gp[1]], [gp[2]]) if gp else gt_t.set_data([], [])
    if y is not None and z is not None:
        ai_pt.set_data([y], [z]); ai_t.set_data([y], [z]); pos_center.set_text("")
    else:
        ai_pt.set_data([], []); ai_t.set_data([], [])
        if z is not None:
            hz = hw.get("inward_z", 0)
            pos_art.append(axP.add_patch(Rectangle((-148.5, z - hz), 297, 2 * hz, fc=AI_C, alpha=0.35, ec=AI_C, lw=1)))
            pos_art.append(axP.text(0, z + hz + 1, "AI: z 만 확정 → y 방향 띠", color=AI_C, fontsize=8, ha="center", va="bottom"))
            pos_center.set_text("")
        elif y is not None:
            hy = hw.get("along_edge_y", 0)
            pos_art.append(axP.add_patch(Rectangle((y - hy, 0), 2 * hy, 105, fc=AI_C, alpha=0.35, ec=AI_C, lw=1)))
            pos_center.set_text("")
        else:
            pos_center.set_text("위치 미확정")
    # 카드 2: 숫자
    est, itv = pr.get("angles_deg") or {}, pr.get("interval_halfwidth_deg") or {}
    if ok:
        setv(psi_v, f"{est[KEYS[0]]:+.1f}°")
        psi_sub.set_text(f"±{itv.get(KEYS[0], 0):.1f}°   정답 {gt['angles_deg'][KEYS[0]]:+.1f}°")
        draw_psi(est[KEYS[0]])
    else:
        setv(psi_v, "보류", WARN); psi_sub.set_text(f"{short_reason(pr.get('reasons'))}   정답 {gt['angles_deg'][KEYS[0]]:+.1f}°")
        draw_psi(None)
    psi_sub.set_color(DIM)
    if pp.get("status") in (None, "not_implemented"):
        setv(y_v, "--", DIM); setv(z_v, "--", DIM); y_sub.set_text("위치 모델 없음"); z_sub.set_text("")
    else:
        for vv, ss, val, key, gi in ((y_v, y_sub, y, "along_edge_y", 1), (z_v, z_sub, z, "inward_z", 2)):
            g_ = f"정답 {gp[gi]:+.1f}" if gp else ""
            if val is None:
                setv(vv, "보류", WARN); ss.set_text(f"{short_reason(pp.get('reasons'), key)}   {g_}")
            else:
                setv(vv, f"{val:+.1f} mm"); ss.set_text(f"±{hw.get(key, 0):.1f}   {g_}")
    # 기하 (관찰 전용; 현재 프레임 결과만 표시)
    gs = rjson(os.path.join(D, "geometry_state.json"))
    geo_pt.set_data([], [])
    if gs and gs.get("run_id") == s["run_id"]:
        g = (((gs.get("results") or {}).get(src) or {}).get("result")) or {}
        lag = s["frame_id"] - gs["frame_id"]
        if lag:
            geo_line.set_text(f"기하: 이전 프레임 결과 ({lag} 전) — 표시 안 함"); geo_line.set_color(DIM)
        else:
            ga, gpos = g.get("angles_deg"), g.get("position_mm") or {}
            gy, gz = gpos.get("along_edge_y"), gpos.get("inward_z")
            r_ = short_reason(g.get("reasons"))
            geo_line.set_text(f"기하: ψ {('%+.1f°' % ga[KEYS[0]]) if ga else '보류'} · y {('%+.1f' % gy) if gy is not None else '보류'}"
                              f" · z {('%+.1f mm' % gz) if gz is not None else '보류'}" + (f"  ({r_})" if r_ else ""))
            geo_line.set_color(GEO_C)
            if gy is not None and gz is not None:
                geo_pt.set_data([gy], [gz])
            elif gz is not None:
                pos_art.extend(axP.plot([-148.5, 148.5], [gz, gz], color=GEO_C, lw=2, ls=":"))
    else:
        geo_line.set_text("기하: 결과 없음"); geo_line.set_color(DIM)
    # 카드 3/4
    rel, plan = s.get("release") or {}, s.get("plan") or {}
    cmd = rel.get("target_alpha_deg") or plan.get("target_alpha_deg")
    cand = plan.get("candidate") or {}
    setv(cmd_v, fmt(cmd)); cmd_sub.set_text(f"면내 φ {cand['inplane_deg']:.0f}° · 높이 {cand['height_m']:.2f} m" if cand else "")
    ra = rel.get("release_alpha_deg")
    setv(rel_v, fmt(ra, 1)); rel_sub.set_text(f"명령 대비 {ra - cmd:+.1f}°" if (ra is not None and cmd) else "")
    draw_alpha(ax_a2, ra, AI_C)
    te = rel.get("release_angle_err_deg_eval")
    if te is None:
        setv(err_v, "--", DIM); err_sub.set_text("")
    else:
        bad = te > 5.0
        setv(err_v, f"{te:.1f}°", RED if bad else FG)
        err_sub.set_text((f"α 정상 · 면내 회전 오차" if (bad and ra is not None and cmd and abs(ra - cmd) < 1)
                          else "목표 판 자세 대비") + f" · 위치 {fmt(rel.get('release_pos_err_mm_eval'), 0, ' mm')}")
        err_sub.set_color(RED if bad else DIM)
    rc = plan.get("recheck")
    if rc:
        if rc.get("used"):
            setv(rc_v, f"보정 {rc['change_vs_plan_deg']:.0f}°"); rc_sub.set_text("hold 중 AI 중앙값")
        else:
            setv(rc_v, "보정 안 함", WARN); rc_sub.set_text(short_reason([rc.get("reason", "")]) or rc.get("reason", "")[:24])
    else:
        setv(rc_v, "--", DIM); rc_sub.set_text("")
    # 상세 보기
    mm_ = s.get("model") or {}
    details.set_text("\n".join([
        f"run {s['run_id']}   frame {s['frame_id']}   phase {s['phase']}   t_sim {s['t_sim']:.2f} s",
        f"angle model {mm_.get('version')}  {str(mm_.get('sha256'))[:16]}",
        f"position model {mm_.get('position_version')}  {str(mm_.get('position_sha256'))[:16]}",
        f"AI source commit {mm_.get('source')}",
        f"input {rec.get('source')}   gap {rec.get('gap_mm', 0):.1f} mm (모델 학습 23.5–30.5)",
        f"angle reasons: {', '.join(pr.get('reasons', [])) or '-'}"[:110],
        f"position reasons: {', '.join(pp.get('reasons', [])) or '-'}"[:110],
        f"angle scope: {pr.get('angle_scope', '-')}"[:110],
        f"live dir: {os.path.relpath(D, ROOT)}",
        "ψ: R_GO = Ry(β)Rz(γ)Rx(ψ) 의 면내각 (모델 G 좌표)",
        "α: 판 평면과 수면 사이 각 (0° 눕힘, 90° 수직)",
        "위치: 그리퍼 원점의 판 중앙면 투영 (잡는 변 중점 기준)",
        "Newton splash 는 계획 놓는 자세에서 시작, k=2 조정값 — 실물 예측 아님"]))


redraw()
if args.snapshot:
    if args.save:
        on_save(None)
    if args.compare:
        on_compare(None)
    details.set_visible(args.details)
    redraw()
    fig.savefig(args.snapshot, dpi=90, facecolor=BG)
    sys.exit(0)
while True:
    try:
        redraw()
    except Exception as ex:                                    # 쓰는 중인 파일 등 — 다음 주기에 다시
        msg.set_text(f"갱신 오류: {ex}"[:60])
    plt.pause(0.3)
