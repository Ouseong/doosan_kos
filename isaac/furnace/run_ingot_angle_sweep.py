"""
잉곳 판 파지 각도 스윕: run_robot_charge_demo.py 를 rx (× 판 두께 × jaw 추가 닫힘) 조합으로 연속 실행하고,
각 실행의 log.csv 에서 AI 각도와 GT 를 모아 한 표로 만든다. 호스트에서 실행한다 (Isaac 은 컨테이너 안에서 돈다).

  # 0) 명령만 확인
  python isaac/furnace/run_ingot_angle_sweep.py --dry_run
  # 1) 먼저 한 건: 1 mm 판이 잡히는지 (rx 0). 안 잡히면 2) 로
  python isaac/furnace/run_ingot_angle_sweep.py --name smoke --rx 0
  # 2) 얇은 판 대비: 두께·닫힘 조합 비교 (rx 0 만)
  python isaac/furnace/run_ingot_angle_sweep.py --name thin --rx 0 --thickness_mm 1 2 3 --squeeze_mm 2 3 4
  # 3) 각도 스윕 (기본 rx −30…+30, 10° 간격)
  python isaac/furnace/run_ingot_angle_sweep.py --name rx_sweep
  # 4) 이미 돌린 로그만 다시 집계 (Isaac 불필요, Mac 에서도 됨)
  python isaac/furnace/run_ingot_angle_sweep.py --name rx_sweep --collect_only

출력: output/furnace/ingot_angle_sweep/<name>/{summary.csv, summary.json, angle_vs_gt.png, runs.json}
각 실행의 로그·히트맵은 output/furnace/robot_charge_demo/<tag>/ (tag = <name>_t<두께>_s<닫힘>_rx<각도>).
이미 log.csv 가 있는 조합은 건너뛴다 (--force 로 다시 실행).
"""

import argparse
import csv
import itertools
import json
import os
import shlex
import subprocess
import sys
import time

import numpy as np
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, os.path.join(HERE, "sim"))
import grasp_angle_net as A  # noqa: E402
import grasp_geometry as G  # noqa: E402

DEMO_OUT = os.path.join(ROOT, "output", "furnace", "robot_charge_demo")
PHASES = ("close", "lift", "hold")


def tag_of(name, t, s, rx):
    return f"{name}_t{t:g}_s{s:g}_rx{rx:+05.1f}"


def demo_cmd(a, t, s, rx, tag):
    """컨테이너 안(또는 --local_python)에서 데모 한 건을 돌리는 명령 (list)."""
    ws = a.workspace if not a.local_python else ROOT
    args = [f"{ws}/isaac/furnace/run_robot_charge_demo.py", "--headless", "--tag", tag,
            "--overlay", f"{ws}/isaac/furnace/config/ingot.yaml", "--pin_k", f"{a.pin_k:g}",
            "--plate_t_mm", f"{t:g}", "--squeeze_mm", f"{s:g}", "--grasp_rx_deg", f"{rx:g}"]
    if a.angle_model:
        args += ["--angle_model", a.angle_model]
    args += shlex.split(a.extra)
    if a.local_python:
        return [a.local_python] + args
    return ["docker", "exec", "-e", f"CUDA_VISIBLE_DEVICES={a.gpu}", a.container, "/isaac-sim/python.sh"] + args


RANGE_MARGIN_DEG = 1.0


def out_of_range(gt, net):
    """GT 각도가 모델 학습 범위 밖인가 (판이 랙에서 기울었거나 미끄러진 경우). 모델 meta 의 ranges 를 쓴다."""
    rg = (net.meta.get("ranges") if net is not None else None) or {"rx_deg": 30.0, "ry_deg": 5.0, "rz_deg": 5.0}
    return [k for k in ("rx_deg", "ry_deg", "rz_deg") if k in gt and abs(gt[k]) > rg[k] + RANGE_MARGIN_DEG]


def collect(tags, net, s0):
    """각 tag 의 log.csv → phase 별 (AI, GT) 행. AI 는 로그의 핀 변위로 여기서 다시 계산한다 (모델을 바꿔 재집계 가능).
    status: ok | no_log | no_grasp (두 jaw 3 핀 미만) | config_mismatch (데모가 요청한 판·각도로 돌지 않음)
            | out_of_range (GT 각도가 학습 범위 밖: RMSE 에서 뺀다)"""
    rows = []
    for tg, meta in tags:
        d = os.path.join(DEMO_OUT, tg)
        logp = os.path.join(d, "log.csv")
        base = {"tag": tg, **meta, "status": "ok", "plate_lifted": "", "slip_mm": ""}
        if not os.path.exists(logp):
            rows.append({**base, "status": "no_log", "phase": ""})
            continue
        rj = os.path.join(d, "result.json")
        if os.path.exists(rj):
            res = json.load(open(rj))
            base.update({"plate_lifted": res.get("plate_lifted", ""), "slip_mm": round(res.get("slip_during_transport_mm", float("nan")), 2),
                         "lean_deg": res.get("plate_lean_after_settle_deg", "")})
            size = res.get("plate_size_m")
            # 옛 데모(새 옵션을 무시한 실행)는 plate_size_m 이 없다
            if (size is None or abs(size[2] * 1e3 - meta["thickness_mm"]) > 1e-6
                    or abs(res.get("grasp_rx_deg_cmd", float("nan")) - meta["rx_cmd_deg"]) > 1e-6):
                base["status"] = "config_mismatch"
        for ph in PHASES:
            sm = A.samples_from_log(logp, s0, phases=(ph,), min_contact=0, last_only=True)
            if not len(sm["t"]):
                continue
            n_c = int(((sm["dp"][0] > A.CONTACT_EPS) & (sm["dn"][0] > A.CONTACT_EPS)).sum())
            r = {**base, "phase": ph, "n_contact_both": n_c, "jaw_shift_p_mm": round(sm["sp"][0] * 1e3, 3), "jaw_shift_n_mm": round(sm["sn"][0] * 1e3, 3)}
            if base["status"] != "ok":
                pass
            elif n_c < 3:
                r["status"] = "no_grasp"                      # 두 jaw 에 3 핀 미만: 판을 못 잡았거나 놓침
            if net is not None and r["status"] in ("ok",):
                p = net.forward(sm["X"])[0]
                r.update({"ai_" + k: round(float(v), 3) for k, v in zip(A.TARGETS, p)})
            if sm["Y"] is not None:
                r.update({"gt_" + k: round(float(v), 3) for k, v in zip(A.TARGETS, sm["Y"][0])})
                bad = out_of_range({k: float(v) for k, v in zip(A.TARGETS, sm["Y"][0])}, net)
                if bad and r["status"] == "ok":
                    r["status"] = "out_of_range"
                    r["out_of_range"] = ",".join(bad)
            rows.append(r)
    return rows


def summarize(rows):
    """phase 별 RMSE (AI − GT). 잡힌(status ok) 실행만."""
    out = {"n_runs": len({r["tag"] for r in rows}), "n_no_log": len({r["tag"] for r in rows if r["status"] == "no_log"}),
           "n_lifted": len({r["tag"] for r in rows if str(r.get("plate_lifted")) == "True"}),
           "n_config_mismatch": len({r["tag"] for r in rows if r["status"] == "config_mismatch"}), "by_phase": {}}
    for ph in PHASES:
        sel = [r for r in rows if r.get("phase") == ph and r["status"] == "ok" and "ai_rx_deg" in r and "gt_rx_deg" in r]
        ng = len([r for r in rows if r.get("phase") == ph and r["status"] == "no_grasp"])
        no = len([r for r in rows if r.get("phase") == ph and r["status"] == "out_of_range"])
        if not sel:
            out["by_phase"][ph] = {"n": 0, "n_no_grasp": ng, "n_out_of_range": no}
            continue
        e = {k: np.array([r["ai_" + k] - r["gt_" + k] for r in sel]) for k in A.TARGETS}
        cmd = np.array([r["rx_cmd_deg"] for r in sel])
        gt = np.array([r["gt_rx_deg"] for r in sel])
        out["by_phase"][ph] = {"n": len(sel), "n_no_grasp": ng, "n_out_of_range": no,
                               "rmse": {k: float(np.sqrt(np.mean(v ** 2))) for k, v in e.items()},
                               "max_abs": {k: float(np.abs(v).max()) for k, v in e.items()},
                               "gt_rx_minus_cmd_rmse_deg": float(np.sqrt(np.mean((gt - cmd) ** 2)))}
    return out


def plot(rows, path, title):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, axs = plt.subplots(1, len(PHASES), figsize=(4.6 * len(PHASES), 4.3), squeeze=False)
    for ax, ph in zip(axs[0], PHASES):
        sel = [r for r in rows if r.get("phase") == ph and r["status"] == "ok" and "ai_rx_deg" in r and "gt_rx_deg" in r]
        ax.plot([-35, 35], [-35, 35], "k-", lw=0.8)
        if sel:
            combos = sorted({(r["thickness_mm"], r["squeeze_mm"]) for r in sel})
            for t, s in combos:
                q = [r for r in sel if (r["thickness_mm"], r["squeeze_mm"]) == (t, s)]
                ax.scatter([r["gt_rx_deg"] for r in q], [r["ai_rx_deg"] for r in q], s=36, label=f"t {t:g} mm, squeeze {s:g} mm")
            ax.legend(fontsize=7)
        ax.set_title(f"phase = {ph}  (n = {len(sel)})", fontsize=10)
        ax.set_xlabel("GT rx [deg] (PhysX plate pose)")
        ax.set_ylabel("AI rx [deg]")
        ax.set_xlim(-35, 35); ax.set_ylim(-45, 45); ax.grid(alpha=0.3)
    fig.suptitle(title, fontsize=11)
    fig.tight_layout()
    fig.savefig(path, dpi=150)
    plt.close(fig)


def check_mount(a):
    """컨테이너의 --workspace 가 이 리포인지 확인 (서버에는 ~/Desktop/doosan_kos 와 마운트된 worktree ~/doosan_kos 가 따로 있다).
    아니면 데모가 다른 코드로 돌고 로그도 다른 곳에 쌓이므로 멈춘다."""
    import uuid
    name = f".mount_check_{uuid.uuid4().hex[:8]}"
    host = os.path.join(ROOT, "output", name)
    os.makedirs(os.path.dirname(host), exist_ok=True)
    open(host, "w").close()
    try:
        rc = subprocess.run(["docker", "exec", a.container, "test", "-f", f"{a.workspace}/output/{name}"],
                            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=60).returncode
    except FileNotFoundError:
        sys.exit("[sweep] docker 가 없다. 컨테이너 안에서 직접 돌리려면 --local_python 을 쓴다")
    finally:
        os.remove(host)
    if rc != 0:
        sys.exit(f"[sweep] 컨테이너 {a.container} 의 {a.workspace} 가 이 리포({ROOT})가 아니다.\n"
                 f"        마운트된 리포(서버 기준 ~/doosan_kos)에서 이 스크립트를 실행하거나 --container/--workspace 를 맞춘다.\n"
                 f"        확인: docker inspect {a.container} | grep -A2 kos_workspace")


def kill_in_container(a):
    """docker exec 를 죽여도 컨테이너 안의 Isaac 은 계속 돈다 → 직접 끝내고 기다린다."""
    if a.local_python:
        return
    subprocess.run(["docker", "exec", a.container, "pkill", "-f", "run_robot_charge_demo.py"], timeout=60)
    for _ in range(60):
        if subprocess.run(["docker", "exec", a.container, "pgrep", "-f", "run_robot_charge_demo.py"],
                          stdout=subprocess.DEVNULL, timeout=60).returncode != 0:
            return
        time.sleep(2)
    subprocess.run(["docker", "exec", a.container, "pkill", "-9", "-f", "run_robot_charge_demo.py"], timeout=60)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--name", default="rx_sweep")
    ap.add_argument("--rx", type=float, nargs="+", default=[-30, -20, -10, 0, 10, 20, 30], help="파지 각도 rx [deg]")
    ap.add_argument("--thickness_mm", type=float, nargs="+", default=[1.0])
    ap.add_argument("--squeeze_mm", type=float, nargs="+", default=[3.0])
    ap.add_argument("--pin_k", type=float, default=5000.0)
    ap.add_argument("--extra", default="", help="데모에 그대로 넘길 추가 인자 (예: \"--plate_contact_offset_mm 0.5\" 또는 \"--attach_fallback\")")
    ap.add_argument("--gpu", default="1")
    ap.add_argument("--container", default="furnace_kos")
    ap.add_argument("--workspace", default="/kos_workspace", help="컨테이너 안에서 이 리포가 마운트된 경로")
    ap.add_argument("--local_python", default=None, help="docker 대신 이 python 으로 직접 실행 (예: /isaac-sim/python.sh)")
    ap.add_argument("--angle_model", default=None, help="데모에 넘길 모델 경로 (컨테이너 기준). 집계는 --collect_model 을 쓴다")
    ap.add_argument("--collect_model", default=A.DEFAULT_MODEL, help="집계 때 AI 각도를 다시 계산할 모델 (호스트 경로)")
    ap.add_argument("--timeout_s", type=float, default=1800.0)
    ap.add_argument("--dry_run", action="store_true")
    ap.add_argument("--collect_only", action="store_true")
    ap.add_argument("--force", action="store_true", help="log.csv 가 있어도 다시 실행")
    a = ap.parse_args()

    combos = list(itertools.product(a.thickness_mm, a.squeeze_mm, a.rx))
    tags = [(tag_of(a.name, t, s, rx), {"thickness_mm": t, "squeeze_mm": s, "rx_cmd_deg": rx}) for t, s, rx in combos]
    out = os.path.join(ROOT, "output", "furnace", "ingot_angle_sweep", a.name)
    if len({t for t, _ in tags}) != len(tags):
        sys.exit("[sweep] 조합이 같은 tag 로 겹친다 (rx·두께·닫힘 값 중복). 값을 확인한다")
    runs = []
    if not a.collect_only and not a.dry_run and not a.local_python:
        check_mount(a)
    if not a.collect_only:
        for (t, s, rx), (tg, _) in zip(combos, tags):
            cmd = demo_cmd(a, t, s, rx, tg)
            logp = os.path.join(DEMO_OUT, tg, "log.csv")
            if a.dry_run:
                print(shlex.join(cmd))
                continue
            if os.path.exists(logp) and not a.force:
                print(f"[sweep] skip {tg} (log.csv 있음)")
                runs.append({"tag": tg, "skipped": True})
                continue
            print(f"[sweep] run  {tg}", flush=True)
            t0 = time.time()
            os.makedirs(out, exist_ok=True)
            with open(os.path.join(out, f"{tg}.stdout.log"), "w") as f:      # .log 는 .gitignore 대상
                try:
                    rc = subprocess.run(cmd, stdout=f, stderr=subprocess.STDOUT, timeout=a.timeout_s).returncode
                except subprocess.TimeoutExpired:
                    rc = "timeout"
                    kill_in_container(a)
                except FileNotFoundError as e:
                    sys.exit(f"[sweep] 실행 파일 없음: {e}. docker 가 없으면 --local_python 을 쓴다")
            runs.append({"tag": tg, "returncode": rc, "seconds": round(time.time() - t0, 1), "cmd": shlex.join(cmd)})
            print(f"[sweep]      rc={rc} {runs[-1]['seconds']} s  log_ok={os.path.exists(logp)}", flush=True)
        if a.dry_run:
            return
    os.makedirs(out, exist_ok=True)
    cfg = yaml.safe_load(open(os.path.join(HERE, "config", "default.yaml")))
    s0 = G.shift_from_opening(cfg["gripper"]["max_opening_m"])
    net = A.GraspAngleNet.load(a.collect_model) if os.path.exists(a.collect_model) else None
    rows = collect(tags, net, s0)
    cols = ["tag", "thickness_mm", "squeeze_mm", "rx_cmd_deg", "phase", "status", "out_of_range", "plate_lifted", "lean_deg", "slip_mm", "n_contact_both",
            "jaw_shift_p_mm", "jaw_shift_n_mm"] + [p + k for k in A.TARGETS for p in ("ai_", "gt_")]
    with open(os.path.join(out, "summary.csv"), "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=cols, restval="")
        w.writeheader(); w.writerows(rows)
    sm = summarize(rows)
    sm["collect_model"] = os.path.relpath(a.collect_model, ROOT) if net is not None else None
    sm["note"] = "GT = PhysX plate pose in gripper frame (offset_from_T). AI recomputed from logged pin displacements."
    json.dump(sm, open(os.path.join(out, "summary.json"), "w"), indent=2)
    if runs:
        json.dump(runs, open(os.path.join(out, "runs.json"), "w"), indent=2)
    plot(rows, os.path.join(out, "angle_vs_gt.png"), f"ingot angle sweep '{a.name}': AI vs PhysX GT")
    print(json.dumps(sm, indent=2))
    hold = {r["tag"]: r for r in rows if r.get("phase") == "hold"}
    print(f"\n{'tag':34s} {'status':15s} lifted  lean°  rx_cmd   gt_rx   ai_rx")
    for tg, meta in tags:
        r = hold.get(tg) or next((x for x in rows if x["tag"] == tg), {})
        f = lambda k: f"{r[k]:+7.1f}" if isinstance(r.get(k), (int, float)) else "    -  "  # noqa: E731
        print(f"{tg:34s} {r.get('status', '?'):15s} {str(r.get('plate_lifted', '')):6s} {f('lean_deg')} {meta['rx_cmd_deg']:+7.1f} {f('gt_rx_deg')} {f('ai_rx_deg')}")
    print("[sweep] saved to", out)


if __name__ == "__main__":
    main()
