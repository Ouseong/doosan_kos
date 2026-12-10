"""
발표용 영상 합성 (데스크톱 캡처 없음): 왼쪽 = Isaac 매체 카메라 프레임(--media_dir), 오른쪽 = 같은 시점 패널(기록 재생) 또는
지그 측정 진행 그림, 아래 = 조건·단계 자막. 1280x720, H.264, 음성 없음.

  ~/venvs/furnace_newton/bin/python isaac/furnace/make_media_video.py --kind run --media_dir M --run_dir R --newton_dir N \
      --title "..." --info "..." --out V1.mp4
  ~/venvs/furnace_newton/bin/python isaac/furnace/make_media_video.py --kind fixture --media_dir M --run_dir R --final_panel P.png ...
"""
import argparse
import json
import os
import subprocess
import sys
import tempfile

import numpy as np
from PIL import Image, ImageDraw, ImageFont

HERE = os.path.dirname(os.path.abspath(__file__))
ap = argparse.ArgumentParser()
ap.add_argument("--kind", choices=("run", "fixture"), required=True)
ap.add_argument("--media_dir", required=True)
ap.add_argument("--run_dir", required=True)
ap.add_argument("--newton_dir", default=None)
ap.add_argument("--final_panel", default=None, help="fixture: 마지막에 보여 줄 결과 그림 (PNG)")
ap.add_argument("--title", required=True)
ap.add_argument("--info", required=True)
ap.add_argument("--out", required=True)
ap.add_argument("--fps", type=float, default=15)
ap.add_argument("--hold_s", type=float, default=3.0)
ap.add_argument("--crf", type=int, default=26)
args = ap.parse_args()

FONT = "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"
FONTB = "/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc"
f_t = ImageFont.truetype(FONTB if os.path.exists(FONTB) else FONT, 26)
f_i = ImageFont.truetype(FONT, 17)
f_p = ImageFont.truetype(FONTB if os.path.exists(FONTB) else FONT, 24)
PH = {"settle": "준비", "approach": "인곳으로 접근", "reach": "인곳으로 접근", "close": "잡기", "lift": "들어 올리기",
      "reorient": "세우기", "drive": "용해로로 이동 (4 m)", "raise": "용해로 위로 들어 올리기", "hold": "정지",
      "recheck": "놓기 직전 AI 재확인", "release": "놓기", "after": "놓은 뒤", "transit": "이동", "lower": "내리기",
      "measure": "핀 측정", "open": "놓기", "retreat": "물러나기", "move": "다음 위치로"}
log = json.load(open(os.path.join(args.media_dir, "media_log.json")))
frames = [x for x in log if "frame" in x]
tmp = tempfile.mkdtemp(prefix="media_")


def phase_name(ph):
    base = ph.rstrip("0123456789")
    tail = ph[len(base):]
    return PH.get(base, ph) + (f" · 측정 위치 {int(tail) + 1}/7" if tail else "")


# 오른쪽 그림 준비
right = {}
if args.kind == "run":
    st_dir = os.path.join(tmp, "states")
    cmd = [sys.executable, os.path.join(HERE, "make_panel_state_from_log.py"), args.run_dir, "all", st_dir]
    if args.newton_dir:
        cmd += ["--newton", args.newton_dir]
    subprocess.run(cmd, check=True, stdout=subprocess.DEVNULL)
    ids = sorted({x["tactile_frame_id"] for x in frames if x.get("tactile_frame_id")})
    seq = [{"state_dir": os.path.join(st_dir, f"f_{i:04d}"), "out": os.path.join(tmp, f"panel_{i:04d}.png")} for i in ids]
    json.dump(seq, open(os.path.join(tmp, "seq.json"), "w"))
    subprocess.run([sys.executable, os.path.join(HERE, "run_tactile_panel.py"), "--live_dir", seq[0]["state_dir"], "--snapshot",
                    os.path.join(tmp, "dummy.png"), "--review", "--sequence", os.path.join(tmp, "seq.json"), "--dpi", "60.4"],
                   check=True, stdout=subprocess.DEVNULL)
    right = {i: os.path.join(tmp, f"panel_{i:04d}.png") for i in ids}
else:
    truth = json.load(open(os.path.join(args.run_dir, "fixture_probe", "truth_evaluation_only.json")))
    probes = truth["probes"]
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Rectangle
    plt.rcParams.update({"font.family": ["Noto Sans CJK KR", "DejaVu Sans"], "axes.unicode_minus": False})

    def fixture_fig(cur, done):
        fig = plt.figure(figsize=(5.8, 7.0), dpi=100, facecolor="#16161b")
        fig.text(0.05, 0.95, "지그 고정 인곳 · 7 위치 측정", color="#fafafa", fontsize=17, weight="bold", va="top")
        fig.text(0.05, 0.895, "이동량 = 첫 측정 기준 지그 축 명령값 (정답 아님)", color="#a1a1aa", fontsize=10.5, va="top")
        ax = fig.add_axes([0.05, 0.42, 0.9, 0.42]); ax.axis("off"); ax.set_xlim(-230, 230); ax.set_ylim(-45, 120)
        ax.add_patch(Rectangle((-148.5, 0), 297, 105, fc="#5b5b66", ec="#d4d4d8", lw=1.2))
        ax.plot([-148.5, 148.5], [0, 0], color="#f97316", lw=4)
        y0 = truth["first_probe_truth"]["projected_grasp_mm"][1]
        for p in probes:
            yy = y0 + p["offset_mm"]
            on = p["probe_id"] in done
            c = "#38bdf8" if p["probe_id"] == cur else ("#22c55e" if on else "#52525b")
            ax.add_patch(Rectangle((yy - 28.5, -28.5), 57, 57, fc=c, alpha=0.55 if on or p["probe_id"] == cur else 0.2, ec=c, lw=1.5))
            ax.text(yy, -38, f"{p['probe_id'] + 1}", color="#fafafa", fontsize=10, ha="center", va="top")
        ax.text(0, 60, "인곳 (위에서 본 모습)", color="#f4f4f5", fontsize=10, ha="center")
        ax.text(0, 112, "정사각형 = 핀 배열 위치 (평가용 정답 기준으로 그림)", color="#a1a1aa", fontsize=9, ha="center")
        lines = []
        for p in probes:
            if p["probe_id"] in done:
                t_ = p.get("truth") or {}
                lines.append(f"{p['probe_id'] + 1}. {p['offset_mm']:+.0f} mm  눌린 핀 {t_.get('pins_p', 0)}/{t_.get('pins_n', 0)}")
        fig.text(0.07, 0.38, "\n".join(lines) or "측정 대기", color="#e4e4e7", fontsize=12, va="top", family=["DejaVu Sans Mono", "Noto Sans CJK KR"],
                 linespacing=1.45)
        return fig

    t_meas = {x["snapshot"]: x["t_sim"] for x in log if "snapshot" in x}
    meas_t = sorted((v, int(k.split("probe")[1].split("_")[0])) for k, v in t_meas.items() if k.endswith("_closeup"))
    cache = {}
    for x in frames:
        done = tuple(pid for tt, pid in meas_t if tt <= x["t_sim"] + 1e-6)
        ph = x["phase"]
        base = ph.rstrip("0123456789")
        cur = int(ph[len(base):]) if ph[len(base):] else None
        key = (cur, done)
        if key not in cache:
            fig = fixture_fig(cur, done)
            pth = os.path.join(tmp, f"fx_{len(cache):03d}.png")
            fig.savefig(pth, facecolor=fig.get_facecolor()); plt.close(fig)
            cache[key] = pth
        x["_right"] = cache[key]

# 합성
W, H = 1280, 720
out_frames = []
for j, x in enumerate(frames):
    can = Image.new("RGB", (W, H), (11, 11, 14))
    iso = Image.open(os.path.join(args.media_dir, "frames", f"f_{x['frame']:05d}.png")).convert("RGB").resize((704, 396))
    can.paste(iso, (0, 40))
    rp = right.get(x.get("tactile_frame_id")) if args.kind == "run" else x["_right"]
    if rp and os.path.exists(rp):
        pim = Image.open(rp).convert("RGB")
        pim = pim.resize((int(pim.width * 700 / pim.height), 700))
        can.paste(pim, (W - pim.width - 4, 10))
    d = ImageDraw.Draw(can)
    d.text((12, 6), args.title, font=f_t, fill=(250, 250, 250))
    d.text((12, 446), "현재 단계: " + phase_name(x["phase"]), font=f_p, fill=(249, 115, 22))
    d.text((12, 486), f"t = {x['t_sim']:.1f} s (시뮬레이션 시간)", font=f_i, fill=(212, 212, 216))
    yy = 516
    for line in args.info.split("|"):
        d.text((12, yy), line.strip(), font=f_i, fill=(161, 161, 170)); yy += 26
    pth = os.path.join(tmp, f"c_{j:05d}.png")
    can.save(pth)
    out_frames.append(pth)
last = Image.open(out_frames[-1])
if args.kind == "fixture" and args.final_panel:
    fin = Image.new("RGB", (W, H), (11, 11, 14))
    pim = Image.open(args.final_panel).convert("RGB")
    sc = min((W - 20) / pim.width, (H - 20) / pim.height)
    pim = pim.resize((int(pim.width * sc), int(pim.height * sc)))
    fin.paste(pim, ((W - pim.width) // 2, (H - pim.height) // 2))
    last = fin
for k in range(int(args.hold_s * args.fps)):
    pth = os.path.join(tmp, f"c_{len(out_frames):05d}.png")
    last.save(pth); out_frames.append(pth)
os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)
subprocess.run(["ffmpeg", "-hide_banner", "-loglevel", "error", "-y", "-framerate", f"{args.fps}", "-i", os.path.join(tmp, "c_%05d.png"),
                "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", str(args.crf), "-an", args.out], check=True)
print("saved", args.out, len(out_frames), "frames")
