"""
UI 확대 영상·PNG (실행 기록 재생, 데스크톱 캡처 없음). 패널을 고해상도로 렌더한 뒤 장면에 필요한 카드만 잘라 크게 보여 준다.
  ~/venvs/furnace_newton/bin/python isaac/furnace/make_ui_zoom_media.py --out_dir output/furnace/tactile_ai/media
입력 (기존 실행 기록, 다시 실행하지 않음):
  V1 = output/furnace/robot_charge_demo/media_V1_s202 (+ media_build/V1_s202/newton), V2 = media_V2_s206 프레임 57,
  지그 7회 = media_build/V3_fix304/review
"""
import argparse
import json
import os
import subprocess
import sys
import tempfile

from PIL import Image, ImageDraw, ImageFont

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
RC = os.path.join(ROOT, "output", "furnace", "robot_charge_demo")
MB = os.path.join(ROOT, "output", "furnace", "tactile_ai", "media_build")
ap = argparse.ArgumentParser()
ap.add_argument("--out_dir", required=True)
ap.add_argument("--fps", type=float, default=15)
args = ap.parse_args()
os.makedirs(args.out_dir, exist_ok=True)
tmp = tempfile.mkdtemp(prefix="uizoom_")
PY = sys.executable
FONT = "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"
FONTB = "/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc" if os.path.exists("/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc") else FONT
F = lambda s, b=False: ImageFont.truetype(FONTB if b else FONT, s)  # noqa: E731
K = ("in_plane_psi_deg", "tilt_beta_deg", "tilt_gamma_deg")
# 패널 그림 안 카드 위치 (figure 비율, 아래=0). run_tactile_panel.py 의 card() 배치와 같다
CROPS = {"pins_grasp": (0.355, 0.935), "grasp_plan_result": (0.080, 0.670)}
PANEL_DPI = 220

# 1) V1 모든 프레임 상태 (Newton 결과 포함)
v1_states = os.path.join(tmp, "v1")
subprocess.run([PY, os.path.join(HERE, "make_panel_state_from_log.py"), os.path.join(RC, "media_V1_s202"), "all", v1_states,
                "--newton", os.path.join(MB, "V1_s202", "newton")], check=True, stdout=subprocess.DEVNULL)
scenes = [
    ("장면 1 · 파지 전 → 핀 눌림 → 각도·위치 추정", range(10, 41), "pins_grasp", 8, 1.5),
    ("장면 2 · 깊이만 확정 → 긴 변 방향 위치 보류", range(140, 161), "pins_grasp", 8, 2.0),
    ("장면 3 · 놓기 직전 AI 재확인 → 보정 결과", range(212, 232), "grasp_plan_result", 6, 4.0),
    ("장면 4 · 놓은 뒤 핀 0 → 파지 없음", range(232, 246), "pins_grasp", 6, 2.5),
]
seq, plan = [], []
for title, ids, crop, fps_scene, hold in scenes:
    for i in ids:
        out = os.path.join(tmp, f"p_{i:04d}.png")
        if not any(s["out"] == out for s in seq):
            seq.append({"state_dir": os.path.join(v1_states, f"f_{i:04d}"), "out": out})
        plan.append((title, i, crop, fps_scene))
    plan.append((title, ids[-1], crop, -hold))
# PNG 용 상태: 정상(지그 7회), 일부 보류(V1 150), 전체 보류(V2 57), 파지 없음(V1 240)
subprocess.run([PY, os.path.join(HERE, "make_panel_state_from_log.py"), os.path.join(RC, "media_V2_s206"), "57", os.path.join(tmp, "v2_57")],
               check=True, stdout=subprocess.DEVNULL)
png_cases = [("normal", os.path.join(MB, "V3_fix304", "review"), "정상 추정 · 지그 7회 측정 (seed 304)"),
             ("partial_depth_only", os.path.join(v1_states, "f_0150"), "일부 보류 · 깊이만 확정 (seed 202, 이동 중)"),
             ("abstain", os.path.join(tmp, "v2_57"), "전체 보류 · 범위 밖 (seed 206, 놓기 직전)"),
             ("no_grasp", os.path.join(v1_states, "f_0240"), "파지 없음 · 그리퍼 열림 (seed 202, 놓은 뒤)")]
for n, d, _ in png_cases:
    seq.append({"state_dir": d, "out": os.path.join(tmp, f"png_{n}.png")})
json.dump(seq, open(os.path.join(tmp, "seq.json"), "w"))
subprocess.run([PY, os.path.join(HERE, "run_tactile_panel.py"), "--live_dir", seq[0]["state_dir"], "--snapshot", os.path.join(tmp, "d.png"),
                "--review", "--sequence", os.path.join(tmp, "seq.json"), "--dpi", str(PANEL_DPI)], check=True, stdout=subprocess.DEVNULL)


def crop(path, key):
    im = Image.open(path).convert("RGB")
    lo, hi = CROPS[key]
    return im.crop((0, int((1 - hi) * im.height), im.width, int((1 - lo) * im.height)))


def badge(d, xy, text, size=20):
    f = F(size, True)
    x, y = xy
    w = d.textlength(text, font=f)
    d.rounded_rectangle((x - 10, y - 6, x + w + 10, y + size + 10), radius=8, fill=(161, 161, 170))
    d.text((x, y), text, font=f, fill=(11, 11, 14))


def key_numbers(state_dir):
    s = json.load(open(os.path.join(state_dir, "tactile_state.json")))
    cs = s.get("contact") or {}
    pr = s["predictions"][s["primary_source"]]
    pp = (s.get("position_predictions") or {}).get(s["primary_source"]) or {}
    gt = s["gt_eval_only"]
    out = []
    jaw, cst = cs.get("jaw_state"), cs.get("contact_state")
    out.append(("접촉", {"both": "양쪽 접촉", "one_side": "한쪽 접촉", "none": "접촉 없음"}.get(cst, "-") +
                (" · 그리퍼 열림" if jaw == "open" else "")))
    holding = cst == "both" and jaw != "open"
    if holding:
        a = pr.get("angles_deg")
        out.append(("잡은 각도 ψ", (f"{a[K[0]]:+.1f}°" if a else "보류") + f"  (정답 {gt['angles_deg'][K[0]]:+.1f}°)"))
        pe = pp.get("position_mm") or {}
        gp = gt.get("projected_grasp_mm") or [0, 0, 0]
        out.append(("긴 변 위치 y", ("보류" if pe.get("along_edge_y") is None else f"{pe['along_edge_y']:+.1f} mm") + f"  (정답 {gp[1]:+.1f})"))
        out.append(("깊이 z", ("보류" if pe.get("inward_z") is None else f"{pe['inward_z']:+.1f} mm") + f"  (정답 {gp[2]:+.1f})"))
    else:
        out.append(("AI 추정", "파지 없음 → 추정 안 함"))
    rel = s.get("release") or {}
    rc = (s.get("plan") or {}).get("recheck")
    if rc:
        out.append(("놓기 직전 재확인", f"보정 {rc['change_vs_plan_deg']:.1f}°" if rc.get("used") else "보정 안 함"))
    if rel.get("release_angle_err_deg_eval") is not None:
        out.append(("놓는 순간 자세 오차", f"{rel['release_angle_err_deg_eval']:.1f}° (평가)"))
    return s, out


W, H = 1280, 720
frames = []
fps_out = args.fps
for title, i, ck, fsc in plan:
    st_dir = os.path.join(v1_states, f"f_{i:04d}")
    s, nums = key_numbers(st_dir)
    can = Image.new("RGB", (W, H), (11, 11, 14))
    d = ImageDraw.Draw(can)
    img = crop(os.path.join(tmp, f"p_{i:04d}.png"), ck)
    sc = min(880 / img.width, (H - 70) / img.height)
    img = img.resize((int(img.width * sc), int(img.height * sc)))
    can.paste(img, (8, 62))
    d.text((14, 12), title, font=F(28, True), fill=(250, 250, 250))
    x0 = 8 + img.width + 18
    badge(d, (x0, 72), "실행 기록 재생 · 시뮬레이션", 18)
    d.text((x0, 116), f"seed 202 · t = {s['t_sim']:.1f} s", font=F(18), fill=(161, 161, 170))
    d.text((x0, 142), "합성 센서 입력 · AI 켬 · 낮은 이송 속도", font=F(16), fill=(161, 161, 170))
    y = 186
    for lab, val in nums:
        d.text((x0, y), lab, font=F(17), fill=(161, 161, 170)); y += 24
        col = (245, 158, 11) if ("보류" in val or "안 함" in val or "없음" in val) else (250, 250, 250)
        d.text((x0, y), val, font=F(24, True), fill=col); y += 42
    d.text((x0, H - 52), "정답 = 평가용 (AI 입력 아님)", font=F(15), fill=(113, 113, 122))
    d.text((x0, H - 30), "코드 0210f38 · 실물 아님", font=F(15), fill=(113, 113, 122))
    n_rep = int(round(fps_out / fsc)) if fsc > 0 else int(round(-fsc * fps_out))
    pth = os.path.join(tmp, f"c_{len(frames):05d}.png")
    can.save(pth)
    frames += [pth] * max(1, n_rep)
for j, pth in enumerate(frames):
    os.link(pth, os.path.join(tmp, f"v_{j:05d}.png")) if not os.path.exists(os.path.join(tmp, f"v_{j:05d}.png")) else None
out_mp4 = os.path.join(args.out_dir, "V5_ui_zoom_seed202.mp4")
subprocess.run(["ffmpeg", "-hide_banner", "-loglevel", "error", "-y", "-framerate", str(fps_out), "-i", os.path.join(tmp, "v_%05d.png"),
                "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "22", "-an", out_mp4], check=True)
print("saved", out_mp4, len(frames), "frames")

# 확대 PNG: 핀 눌림 + 파지 위치 카드 (패널 dpi 220, 업스케일 없음), 위에 제목과 '실행 기록 재생'
for n, _, cap in png_cases:
    img = crop(os.path.join(tmp, f"png_{n}.png"), "pins_grasp")
    can = Image.new("RGB", (img.width, img.height + 90), (11, 11, 14))
    can.paste(img, (0, 90))
    d = ImageDraw.Draw(can)
    d.text((20, 18), cap, font=F(34, True), fill=(250, 250, 250))
    badge(d, (img.width - 420, 26), "실행 기록 재생 · 시뮬레이션", 24)
    can.save(os.path.join(args.out_dir, f"P6_ui_zoom_{n}.png"))
    print("saved", f"P6_ui_zoom_{n}.png", can.size)
