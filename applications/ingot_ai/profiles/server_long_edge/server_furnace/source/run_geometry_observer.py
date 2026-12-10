"""
평면·모서리 기하 추정기 (ingot-angle-ai aaa369b geometric_pose.py) 를 Isaac 루프 밖 별도 프로세스에서 실행한다.
관찰 전용 — 로봇 명령/동작 연결 없음. candidate_* 는 디버그 값이며 어디에도 쓰지 않는다.

  # 저장된 AI 입력(tactile_inputs.jsonl, 정답 없음)에 실행 → 같은 run_id/frame_id/시각으로 geometry_predictions.jsonl
  ~/venvs/furnace_newton/bin/python isaac/furnace/run_geometry_observer.py --runs output/furnace/robot_charge_demo/tai_main_s1*_off
  # 실시간: live 폴더의 최신 프레임만 처리해 geometry_state.json (패널이 현재 프레임과 비교해 오래된 결과를 표시)
  ~/venvs/furnace_newton/bin/python isaac/furnace/run_geometry_observer.py --watch output/furnace/live/ingot
  # 지그 다중 측정: fixture_probe 시퀀스(1/3/7) 에 학습 모델과 기하 모델을 같은 입력으로 → fixture_compare.jsonl
  ~/venvs/furnace_newton/bin/python isaac/furnace/run_geometry_observer.py --fixture output/furnace/robot_charge_demo/fix_*
필요: numpy, scipy (호스트 venv). Isaac 환경에는 설치하지 않는다.
"""
import argparse
import glob
import hashlib
import json
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "sim"))


def run_name(d):
    n = os.path.basename(os.path.normpath(d))
    return os.path.basename(os.path.dirname(os.path.normpath(d))) if n == "isaac" else n
ap = argparse.ArgumentParser()
ap.add_argument("--vendor", default=os.path.join(HERE, "vendor", "ingot_ai"))
ap.add_argument("--runs", nargs="*", default=[])
ap.add_argument("--phases", nargs="+", default=["plan", "release"])
ap.add_argument("--watch", default=None)
ap.add_argument("--fixture", nargs="*", default=[])
ap.add_argument("--out_dir", default=os.path.join(os.path.dirname(os.path.dirname(HERE)), "output", "furnace", "tactile_ai", "geometry"),
                help="결과 폴더 (실행 폴더는 컨테이너 uid 소유라 따로 쓴다)")
args = ap.parse_args()

sys.path.insert(0, os.path.dirname(os.path.abspath(args.vendor)))
_pkg = os.path.basename(os.path.abspath(args.vendor))
GeometricPose = __import__(_pkg + ".geometric_pose", fromlist=["GeometricPose"]).GeometricPose
GEO_SHA = hashlib.sha256(open(os.path.join(args.vendor, "geometric_pose.py"), "rb").read()).hexdigest()
GEO = GeometricPose()


def run_geometry(record):
    t0 = time.time()
    try:
        r = GEO.estimate(record)
    except (ValueError, KeyError, TypeError) as e:          # 범위 밖 입력(예: PhysX gap 31 mm)은 보류로
        r = dict(status="abstain", angles_deg=None, position_mm=None, T_G_plate_center_mm=None,
                 robot_command_issued=False, reasons=[str(e)])
    return r, round(time.time() - t0, 3)


def atomic(path, data):
    tmp = path + ".tmp"
    json.dump(data, open(tmp, "w"), indent=1, default=float)
    os.replace(tmp, path)


# ── 1. 저장된 입력 (오프라인) ─────────────────────────────────────────────────────────
for d in args.runs:
    src = os.path.join(d, "tactile_inputs.jsonl")
    if not os.path.exists(src):
        continue
    out = []
    for line in open(src):
        x = json.loads(line)
        if x["phase"] not in args.phases:
            continue
        rec = x["record"]
        if "left_depth_mm" not in rec:
            r, dt = dict(status="abstain", angles_deg=None, position_mm=None, reasons=["no input (adapter rejected)"]), 0.0
        else:
            r, dt = run_geometry(rec)
        out.append({"run_id": x["run_id"], "frame_id": x["frame_id"], "t_sim": x["t_sim"], "phase": x["phase"],
                    "source_timestamp_unix_s": x["timestamp_unix_s"], "input_source": x["input_source"],
                    "compute_s": dt, "geometry_sha256": GEO_SHA, "result": r})
    os.makedirs(args.out_dir, exist_ok=True)
    with open(os.path.join(args.out_dir, f"{run_name(d)}.jsonl"), "w") as f:
        for o in out:
            f.write(json.dumps(o, default=float) + "\n")
    print(f"[geometry] {d}: {len(out)} frames", flush=True)

# ── 2. 지그 다중 측정 비교 ───────────────────────────────────────────────────────────
if args.fixture:
    mod = __import__(_pkg + ".model", fromlist=["AngleModel"])
    pos = __import__(_pkg + ".position", fromlist=["PositionModel"])
    seqm = __import__(_pkg + ".sequential_position", fromlist=["SequentialPosition"])
    root = os.path.join(args.vendor, "profiles", "server_long_edge", "models")
    ANG = mod.AngleModel(os.path.join(root, "angle_forest.npz"))
    POS = pos.PositionModel(os.path.join(root, "position_forest.npz"))
    SEQ = seqm.SequentialPosition()
for d in args.fixture:
    fdir = os.path.join(d, "fixture_probe")
    if not os.path.isdir(fdir):
        continue
    rows = []
    for fn in sorted(glob.glob(os.path.join(fdir, "sequence_*_n*.json"))):
        seq = json.load(open(fn))
        src, n = seq["input_source"], len(seq["frames"])
        t0 = time.time()
        if n == 1:                                           # 학습: 단일 위치 모델 + 각도 모델
            c = seq["frames"][0]["contact"]
            try:
                lp = POS.estimate(c)
            except (ValueError, KeyError, TypeError) as e:
                lp = dict(status="abstain", position_mm=None, reasons=[str(e)])
            try:
                la = ANG.estimate(c)
            except (ValueError, KeyError, TypeError) as e:
                la = dict(status="abstain", angles_deg=None, reasons=[str(e)])
        else:                                                # 학습: 고정 스케줄 다중 측정 모델 (위치만)
            try:
                lp = SEQ.estimate(seq)
            except (ValueError, KeyError, TypeError) as e:
                lp = dict(status="abstain", position_mm=None, reasons=[str(e)])
            la = None
        lt = round(time.time() - t0, 3)
        g, gt_ = run_geometry(seq)
        for k_ in ("contact_points_G_mm",):
            g.pop(k_, None)
        rows.append({"run_dir": os.path.basename(os.path.normpath(d)), "sequence_file": os.path.basename(fn),
                     "input_source": src, "probes": n, "learned_position": lp, "learned_angle": la, "learned_s": lt,
                     "geometry": g, "geometry_s": gt_, "geometry_sha256": GEO_SHA})
        print(f"[fixture] {os.path.basename(os.path.normpath(d))} {src} n={n}: learned {lp.get('status')} "
              f"{lp.get('position_mm')} | geometry {g.get('status')} {g.get('position_mm')} ({gt_} s)", flush=True)
    os.makedirs(os.path.join(args.out_dir, "fixture"), exist_ok=True)
    with open(os.path.join(args.out_dir, "fixture", f"{run_name(d)}.jsonl"), "w") as f:
        for r in rows:
            f.write(json.dumps(r, default=float) + "\n")

# ── 3. 실시간 관찰 (최신 프레임만) ────────────────────────────────────────────────────
if args.watch:
    D = os.path.abspath(args.watch)
    last = None
    print(f"[geometry] watch {D}", flush=True)
    while True:
        try:
            s = json.load(open(os.path.join(D, "tactile_state.json")))
        except Exception:
            time.sleep(0.3)
            continue
        key = (s.get("run_id"), s.get("frame_id"))
        if key == last:
            time.sleep(0.2)
            continue
        last = key
        res = {}
        for src, rec in (s.get("inputs") or {}).items():
            if "left_depth_mm" in rec:
                r, dt = run_geometry(rec)
            else:
                r, dt = dict(status="abstain", angles_deg=None, position_mm=None, reasons=["no input (adapter rejected)"]), 0.0
            r.pop("contact_points_G_mm", None)
            res[src] = {"result": r, "compute_s": dt}
        atomic(os.path.join(D, "geometry_state.json"),
               {"run_id": s.get("run_id"), "frame_id": s.get("frame_id"), "phase": s.get("phase"), "t_sim": s.get("t_sim"),
                "source_timestamp_unix_s": s.get("timestamp_unix_s"), "computed_at_unix_s": time.time(),
                "geometry_sha256": GEO_SHA, "results": res,
                "note": "observation only; candidate_* never used for motion; latest frame only (frames skipped while busy)"})
