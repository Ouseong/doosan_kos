"""
촉각 AI · 투입각 패널 (Newton splash 창 옆에 띄우는 별도 창). 시뮬레이션 전용 — 로봇/실물 드라이버와 통신하지 않는다.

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

# ── 창 ───────────────────────────────────────────────────────────────────────────────────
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
T = lambda x, y, s, **kw: fig.text(x, y, s, color=kw.pop("color", FG), va=kw.pop("va", "top"), **kw)  # noqa: E731
T(0.03, 0.985, "촉각 AI · 투입각 패널", fontsize=17, weight="bold")
T(0.97, 0.983, "시뮬레이션 전용 · 로봇 명령 없음", fontsize=9, color=WARN, ha="right")
hdr = T(0.03, 0.955, "", fontsize=8.5, color=DIM)

# A. 핀 히트맵 2 개 + 접촉 분포
T(0.03, 0.93, "A. 파지 정보 — 핀 깊이 [mm] (모델 G 좌표: 가로 y 열, 세로 z 행)", fontsize=11, weight="bold", color=ACC)
axL = fig.add_axes([0.05, 0.665, 0.27, 0.235])
axR = fig.add_axes([0.37, 0.665, 0.27, 0.235])
axC = fig.add_axes([0.70, 0.665, 0.27, 0.235])
ims, txts = [], []
for ax, nm in ((axL, "왼쪽 jaw (G −x, 장면 n)"), (axR, "오른쪽 jaw (G +x, 장면 p)")):
    im = ax.imshow(np.zeros((5, 5)), origin="lower", vmin=0, vmax=12.5, cmap="magma", extent=(-30, 30, -30, 30))
    ax.set_title(nm, color=DIM, fontsize=8.5)
    ax.set_xticks(PIN); ax.set_yticks(PIN); ax.tick_params(colors=DIM, labelsize=6.5)
    for s in ax.spines.values():
        s.set_color("#3f3f46")
    ims.append(im)
    txts.append([[ax.text(y, z, "", ha="center", va="center", fontsize=6.5, color="w") for y in PIN] for z in PIN])
axC.set_facecolor("#111114"); axC.set_xlim(-34, 34); axC.set_ylim(-34, 34); axC.set_aspect("equal")
axC.set_title("접촉 분포 · 판 가장자리", color=DIM, fontsize=8.5)
axC.tick_params(colors=DIM, labelsize=6.5)
for s in axC.spines.values():
    s.set_color("#3f3f46")
YY, ZZ = np.meshgrid(PIN, PIN)
dots = axC.scatter(YY.ravel(), ZZ.ravel(), s=np.full(25, 8.0), c="#71717a")
gt_line, = axC.plot([], [], "--", color=GT_C, lw=1.6, label="시뮬레이션 정답 (평가 전용)")
ai_arrow = [None]
axC.plot([], [], "-", color=AI_C, lw=2, label="AI 추정 (ψ 방향; z 채택 시 가장자리 선)")
axC.legend(loc="lower center", bbox_to_anchor=(0.5, -0.42), fontsize=7, facecolor=BG, edgecolor="#3f3f46", labelcolor=FG)
a_info = T(0.05, 0.638, "", fontsize=8.5, color=DIM)

# B / C / D 텍스트
T(0.03, 0.585, "B. AI 자세 · 파지 위치 추정", fontsize=11, weight="bold", color=ACC)
axP = fig.add_axes([0.665, 0.405, 0.31, 0.155])
axP.set_facecolor("#111114")
axP.set_title("판 위 파지 위치 (긴 변 297 mm, 잡힌 변 = 아래)", color=DIM, fontsize=8)
axP.tick_params(colors=DIM, labelsize=6.5)
for _s in axP.spines.values():
    _s.set_color("#3f3f46")
axP.add_patch(matplotlib.patches.Rectangle((-148.5, 0), 297, 105, fc="#27272a", ec="#a1a1aa", lw=1))
axP.set_xlim(-160, 160); axP.set_ylim(-20, 60); axP.set_xlabel("y 긴 변 방향 [mm]", color=DIM, fontsize=7)
axP.set_ylabel("z 안쪽 [mm]", color=DIM, fontsize=7)
gt_pt, = axP.plot([], [], "o", color=GT_C, ms=7, label="시뮬레이션 정답 (평가 전용)")
ai_pt, = axP.plot([], [], "s", color=AI_C, ms=6, label="AI 추정 (채택 좌표)")
pos_art = []
pos_note = axP.text(0, 28, "", ha="center", fontsize=7.5, color=WARN)
axP.legend(loc="upper right", fontsize=6.2, facecolor=BG, edgecolor="#3f3f46", labelcolor=FG)
b_txt = T(0.05, 0.56, "", fontsize=8.6, family=["DejaVu Sans Mono", "Noto Sans CJK KR"], linespacing=1.3)
T(0.03, 0.385, "C. 투입 계획", fontsize=11, weight="bold", color=ACC)
c_txt = T(0.05, 0.36, "", fontsize=9.2, linespacing=1.35)
T(0.03, 0.215, "D. 실행 결과", fontsize=11, weight="bold", color=ACC)
d_txt = T(0.05, 0.19, "", fontsize=9.2, linespacing=1.35)
T(0.03, 0.072, "각도 정의: α = 판 평면과 수면 사이 각 = acos|n_판·z_수직| (0° 눕힘, 90° 수직). "
               "ψ/β/γ: R_GO = Ry(β)Rz(γ)Rx(ψ), G = 모델 그리퍼 좌표 (로봇 RPY·두산 ZYZ 아님)", fontsize=7.2, color=DIM)
msg = T(0.03, 0.012, "", fontsize=8.5, color=WARN, va="bottom")


# E. 버튼
def mkbtn(x, label, fn, col="#27272a"):
    b = Button(fig.add_axes([x, 0.025, 0.225, 0.035]), label, color=col, hovercolor="#3f3f46")
    b.label.set_color(FG); b.label.set_fontsize(10)
    b.on_clicked(fn)
    return b


def fmt(v, nd=1, unit="°"):
    return "--" if v is None else f"{v:.{nd}f}{unit}"


STATE = {"s": None, "res": None, "rel": None}


def request(action):
    if not os.path.isdir(D):
        msg.set_text("live 폴더 없음 — bash isaac/furnace/demo_ingot.sh 로 Newton 창부터 시작"); return
    tmp = os.path.join(D, ".request.json.tmp")
    json.dump({"action": action, "t": time.time()}, open(tmp, "w"))
    os.replace(tmp, os.path.join(D, "request.json"))
    msg.set_text(f"요청 보냄: {action} (Newton 창이 처리; 창이 없으면 무시됨)")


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
    msg.set_text(f"저장: {os.path.relpath(p, ROOT)} + {tag}.png")


def on_compare(_e):
    if not CANDS:
        msg.set_text("각도 후보 비교 결과 없음 (run_angle_sweep.py 먼저) — 권장각 '-- / 비교 필요'"); return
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
    msg.set_text(f"후보 {len(c)} 개 비교 → 최소: α {c[0]['alpha']:.0f}° (φ {c[0]['inplane']:.0f}°). "
                 f"그림: {os.path.relpath(os.path.join(args.save_dir, 'angle_candidates.png'), ROOT)}")


buttons = [mkbtn(0.03, "① 측정 저장", on_save), mkbtn(0.265, "② 각도 후보 비교", on_compare),
           mkbtn(0.50, "③ 시뮬레이션 미리보기", lambda _e: request("preview")),
           mkbtn(0.735, "④ 시뮬레이션 실행", lambda _e: request("demo"), col="#9a3412")]


def redraw():
    s = rjson(os.path.join(D, "tactile_state.json"))
    res = rjson(os.path.join(D, "result.json"))
    STATE.update(s=s, res=res)
    if CANDS:
        b0 = CANDS["cand"][0]
        bi = CANDS["best_info"]
        rec_line = (f"권장 α {b0['alpha']:.0f}° (tilt {b0['tilt']:.0f}°) + 면내 φ {b0['inplane']:.0f}° — 후보 {len(CANDS['cand'])} 개 중 최소\n"
                    f"   근거: 액면 위 튄 질량 {b0['mass_g']:.0f} g, 최대 {b0['max_cm']:.1f} cm · 정지 상태 놓기, h {b0['h']:.2f} m, "
                    f"중심에서 {b0['off']:.2f} m\n"
                    f"   Newton MPM dx {bi.get('voxel_m', 0) * 1000:.0f} mm, {bi.get('duration_s')} s · {CANDS['fluid']}\n"
                    f"   지표: 액면 위 질량 피크(1 g 단위) → 최대 높이. 높이는 각도마다 다름(로봇 최대)")
    else:
        rec_line = "권장 α -- / 비교 필요 (각도 후보 비교 결과 없음)"
    if not s:
        hdr.set_text(f"live: {os.path.relpath(D, ROOT)} — 데모 대기 중 (tactile_state.json 없음)")
        b_txt.set_text("(파지 후 표시)")
        c_txt.set_text(rec_line)
        m, entry = (res or {}).get("metrics") or {}, (res or {}).get("entry") or {}
        plan_src = (rjson(os.path.join(D, "plan_release.json")) or {}).get("source", "")
        if m:
            d_txt.set_text(("※ 미리보기: 로봇 없이 권장 후보를 Newton 에서 놓음\n" if plan_src.startswith("preview") else "") +
                           f"입수 직전 α {fmt(entry.get('alpha_deg'), 2)} (Newton) · splash 최대 높이 "
                           f"{fmt(m.get('max_splash_height', 0) * 100, 1, ' cm')} · 액면 위 튄 질량 피크 "
                           f"{fmt(m.get('above_surface_mass_peak', 0) * 1000, 0, ' g')} · 용기 밖(rim 위) "
                           f"{fmt(m.get('over_rim_mass_peak', 0) * 1000, 1, ' g')}\n"
                           "Newton 실시간 dx 32 mm, k=2 조정값 — 실물 용탕 예측 아님")
        else:
            d_txt.set_text("--")
        return
    age = time.time() - s["timestamp_unix_s"]
    src = s["primary_source"]
    pr, gt = s["predictions"][src], s["gt_eval_only"]
    rec = s["inputs"][src]
    hdr.set_text(f"run {s['run_id']} · frame {s['frame_id']} · {s['phase']} · t_sim {s['t_sim']:.2f} s · "
                 f"갱신 {age:.1f} s 전{' (오래됨)' if age > 1.0 else ''} · 모델 {s['model']['version']} "
                 f"{s['model']['sha256'][:10]}")
    # A
    shown_src = src
    if "left_depth_mm" not in rec:                               # 기본 입력이 거절되면 다른 입력(PhysX 핀)을 '참고' 로 보인다
        oth = [k for k in s["inputs"] if k != src and "left_depth_mm" in s["inputs"][k]]
        if oth:
            shown_src, rec = oth[0], s["inputs"][oth[0]]
    if "left_depth_mm" in rec:
        for im, key, tt in ((ims[0], "left_depth_mm", txts[0]), (ims[1], "right_depth_mm", txts[1])):
            M = np.array(rec[key]).reshape(5, 5)                   # 행 = z 오름차순, 열 = y 오름차순
            im.set_data(M)
            for i in range(5):
                for j in range(5):
                    tt[i][j].set_text(f"{M[i, j]:.1f}"); tt[i][j].set_color("w" if M[i, j] < 7 else "k")
        dep = (np.array(rec["left_depth_mm"]) + np.array(rec["right_depth_mm"])) / 2
        dots.set_sizes(8 + 40 * dep); dots.set_color(np.where(dep > 0.6, ACC, "#52525b"))
        a_info.set_text((f"※ {src} 입력 거절 → {shown_src} 참고 표시 · " if shown_src != src else "") +
                        f"입력: {rec.get('source')} · 활성 핀 {int((dep > 0.6).sum())} / 25 · gap {rec['gap_mm']:.1f} mm "
                        f"(모델 정의: 핀 자유 끝 간격 + 2×12.5) · 학습 간격 23.5–30.5 mm")
    else:
        a_info.set_text(f"입력 {src}: 어댑터 거절 — {rec.get('adapter_rejected')}")
    ny, nz = gt["near_edge_G_mm"][1], gt["near_edge_G_mm"][2]
    R = rotation([gt["angles_deg"][k] for k in KEYS])
    e = R[1:, 1] / max(np.linalg.norm(R[1:, 1]), 1e-9)
    gt_line.set_data([ny - 60 * e[0], ny + 60 * e[0]], [nz - 60 * e[1], nz + 60 * e[1]])
    if ai_arrow[0] is not None:
        ai_arrow[0].remove(); ai_arrow[0] = None
    zin = (((s.get("position_predictions") or {}).get(src) or {}).get("position_mm") or {}).get("inward_z")
    if pr.get("angles_deg") and zin is not None:                  # ψ + 안쪽 z 둘 다 채택 → AI 가 본 가장자리 선 (y 는 쓰지 않음)
        ps = np.radians(pr["angles_deg"][KEYS[0]])
        c0 = np.array([zin * np.sin(ps), -zin * np.cos(ps)])
        dd = np.array([np.cos(ps), np.sin(ps)])
        ai_arrow[0], = axC.plot([c0[0] - 60 * dd[0], c0[0] + 60 * dd[0]], [c0[1] - 60 * dd[1], c0[1] + 60 * dd[1]], "-",
                                color=AI_C, lw=1.8)
    elif pr.get("angles_deg"):
        ps = np.radians(pr["angles_deg"][KEYS[0]])
        ai_arrow[0] = axC.annotate("", xy=(-14 + 26 * np.cos(ps), 28 + 26 * np.sin(ps)), xytext=(-14, 28),
                                   arrowprops=dict(arrowstyle="->", color=AI_C, lw=2))
    # B
    lines = [f"입력 {src} → {'추정' if pr['status'] == 'estimate' else '보류 (abstain)'}",
             f"각도 모델 지원 범위: {str(pr.get('angle_scope', '미확인 (이전 기록)'))[:58]}"]
    est, cand, itv = pr.get("angles_deg") or {}, pr.get("candidate_angles_deg") or {}, pr.get("interval_halfwidth_deg") or {}
    lines.append(f"{'':9s}{'AI 추정':>9s}{'±90%':>7s}{'시뮬정답':>9s}{'오차':>7s}")
    for k, nm in zip(KEYS, NAMES):
        v = est.get(k)
        g = gt["angles_deg"][k]
        lines.append(f"{nm:7s}{fmt(v):>10s}{fmt(itv.get(k)):>8s}{fmt(g):>9s}{fmt(None if v is None else v - g):>8s}")
    if pr["status"] != "estimate":
        lines.append(f"보류 이유: {', '.join(pr.get('reasons', []))[:60]}")
        if cand:
            lines.append("  (보류 중 후보값은 제어에 쓰지 않음)")
    other = [k for k in s["predictions"] if k != src][0]
    po = s["predictions"][other]
    lines.append(f"참고 {other}: {po['status']}" + (f" ({', '.join(po.get('reasons', []))[:45]})" if po["status"] != "estimate" else
                                                   " ψ " + fmt((po.get('angles_deg') or {}).get(KEYS[0]))))
    lines.append("(정답 = 평가 전용, AI 입력에 없음)")
    pp = (s.get("position_predictions") or {}).get(src)
    gp = gt.get("projected_grasp_mm")
    for a_ in pos_art:
        a_.remove()
    pos_art.clear()
    gt_pt.set_data([gp[1]], [gp[2]]) if gp else gt_pt.set_data([], [])
    if not pp or pp.get("status") == "not_implemented":
        lines.append("파지 위치 추정: 미구현 (AI 복사본에 위치 모델 없음)")
        ai_pt.set_data([], []); pos_note.set_text("AI 위치: 미구현")
    else:
        pe, pc, pi = pp.get("position_mm") or {}, pp.get("candidate_position_mm") or {}, pp.get("interval_halfwidth_mm") or {}
        y, z = pe.get("along_edge_y"), pe.get("inward_z")
        lines.append(f"파지 위치 (모델 v1, 관찰 전용 · 로봇 이동에 안 씀): {pp['status']}")
        lines.append(f"  y 긴 변 {fmt(y, 1, ' mm') if y is not None else '보류'}"
                     f"{'' if y is None else ' ±' + fmt(pi.get('along_edge_y'), 1, '')} · "
                     f"z 안쪽 {fmt(z, 1, ' mm') if z is not None else '보류'}"
                     f"{'' if z is None else ' ±' + fmt(pi.get('inward_z'), 1, '')}"
                     + (f" · 정답 y {gp[1]:+.1f}, z {gp[2]:+.1f}" if gp else ""))
        if pp["status"] != "estimate":
            lines.append(f"  보류: {', '.join(pp.get('reasons', []))[:58]}")
        if y is not None and z is not None:
            ai_pt.set_data([y], [z]); pos_note.set_text("")
        else:
            ai_pt.set_data([], [])
            if z is not None:                                     # y 보류: 점 대신 알려진 z 띠 (y=0 으로 대체하지 않음)
                pos_art.append(axP.axhspan(z - pi.get("inward_z", 0), z + pi.get("inward_z", 0), color=AI_C, alpha=0.35))
                pos_note.set_text("AI: z 만 채택 (y 보류 → 띠로 표시)")
            elif y is not None:
                pos_art.append(axP.axvspan(y - pi.get("along_edge_y", 0), y + pi.get("along_edge_y", 0), color=AI_C, alpha=0.35))
                pos_note.set_text("AI: y 만 채택 (z 보류 → 띠로 표시)")
            else:
                pos_note.set_text("AI 위치 보류")
    b_txt.set_text("\n".join(lines))
    # C
    link = (s.get("plan") or {}).get("link") or {}
    cand_ = (s.get("plan") or {}).get("candidate") or {}
    ai_now = s["ai_alpha_now_deg"].get(src)
    c_lines = [f"현재 α: AI 추정 기반 {fmt(ai_now)} · 시뮬 정답 {fmt(gt['alpha_now_deg'])} (그리퍼 자세 R_WS ∘ 추정 R_GO)", rec_line]
    if cand_:
        c_lines.append(f"이번 실행 명령: φ {cand_['inplane_deg']:.0f}°, tilt {cand_['tilt_deg']:.0f}° → α "
                       f"{fmt((s.get('plan') or {}).get('target_alpha_deg'))}, h {cand_['height_m']:.2f} m")
    if link:
        c_lines.append(f"AI 연결 ({link.get('mode')}): {'사용' if link.get('used') else '미사용'}"
                       + (" — 보류/오래된 입력, 기존 핀 기하 추정 경로" if link.get("mode") != "off" and not link.get("used") else ""))
    c_txt.set_text("\n".join(c_lines))
    # D
    rel = s.get("release") or {}
    plan_src = (rjson(os.path.join(D, "plan_release.json")) or {}).get("source", "")
    m = (res or {}).get("metrics") or {}
    entry = (res or {}).get("entry") or {}
    d_lines = [f"명령 α {fmt(rel.get('target_alpha_deg') or (s.get('plan') or {}).get('target_alpha_deg'))} · "
               f"실제 릴리스 α {fmt(rel.get('release_alpha_deg'), 2)} (PhysX 판 법선, 놓는 순간) · "
               f"입수 직전 α {fmt(entry.get('alpha_deg'), 2)} (Newton)",
               f"놓는 순간 목표 대비 (평가): 각도 {fmt(rel.get('release_angle_err_deg_eval'), 2)}, "
               f"위치 {fmt(rel.get('release_pos_err_mm_eval'), 1, ' mm')}",
               f"splash 최대 높이 {fmt(m.get('max_splash_height', None) and m['max_splash_height'] * 100, 1, ' cm')} · "
               f"액면 위 튄 질량 피크 {fmt(m.get('above_surface_mass_peak', None) and m['above_surface_mass_peak'] * 1000, 0, ' g')} · "
               f"용기 밖(rim 위) 질량 피크 {fmt(None if m.get('over_rim_mass_peak') is None else m['over_rim_mass_peak'] * 1000, 1, ' g')}",
               "Newton 은 계획 놓는 자세에서 시작 (실시간 dx 32 mm, k=2 조정값) — 실물 용탕 예측 아님"]
    if plan_src.startswith("preview"):
        d_lines.insert(0, "※ 지금 Newton 화면은 미리보기 (로봇 없이 권장 후보를 놓음). 아래 로봇 값은 지난 실행")
    rc = (s.get("plan") or {}).get("recheck")
    if rc:
        d_lines.insert(1, f"놓기 직전 AI 재확인: {'보정함' if rc.get('used') else '보정 안 함'} — {rc.get('reason')}"
                          + (f" (계획 대비 {rc['change_vs_plan_deg']:.1f}°, 추정 {rc.get('estimate_frames')}/{rc.get('frames')} 프레임)"
                             if rc.get("change_vs_plan_deg") is not None else ""))
    if not m:
        d_lines[-2] = "splash: Newton 결과 전/계산 중"
    d_txt.set_text("\n".join(d_lines))


redraw()
if args.snapshot:
    if args.save:
        on_save(None)
    if args.compare:
        on_compare(None)
    redraw()
    fig.savefig(args.snapshot, dpi=90, facecolor=BG)
    print(msg.get_text())
    sys.exit(0)
while True:
    try:
        redraw()
    except Exception as ex:                                    # 쓰는 중인 파일 등 — 다음 주기에 다시
        msg.set_text(f"갱신 오류: {ex}"[:120])
    plt.pause(0.3)
