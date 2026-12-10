#!/usr/bin/env bash
# 촉각 AI 연결 데모를 화면 녹화하고 결과를 보관한다 (시뮬레이션 전용).
#   DISPLAY=:2 bash isaac/furnace/record_tactile_demo.sh SEED [SECONDS]
# 전제: Newton 창 + 패널이 --wait 로 떠 있음 (bash isaac/furnace/demo_ingot.sh --wait).
# 출력: output/furnace/tactile_ai/gui_runs/<run>/{screen.mp4, isaac/, newton/, panel_final.png, screen_*.png}
set -u
SEED="$1"; SECS="${2:-130}"; YAW="${3:-4.0}"     # YAW = 잉곳 yaw 랜덤 범위 ± [deg] (배치 wideyaw 재현은 12)
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT="$(cd "$HERE/../.." && pwd)"
DISP="${DISPLAY:-:2}"
LIVE="$ROOT/output/furnace/live/ingot"
RUN="gui_seed${SEED}_yaw${3:-4}_$(date +%Y%m%d_%H%M%S)"
OUT="$ROOT/output/furnace/tactile_ai/gui_runs/$RUN"
mkdir -p "$OUT/isaac" "$OUT/newton"
SIZE="$(DISPLAY=$DISP xdpyinfo | awk '/dimensions/{print $2}')"
ffmpeg -hide_banner -loglevel error -y -f x11grab -framerate 15 -video_size "$SIZE" -i "$DISP" \
  -t "$SECS" -c:v libx264 -preset veryfast -crf 30 -pix_fmt yuv420p "$OUT/screen.mp4" &
FF=$!
sleep 1
echo "{\"action\": \"demo\", \"seed\": $SEED, \"place_yaw\": $YAW}" > "$LIVE/.request.json.tmp" && mv "$LIVE/.request.json.tmp" "$LIVE/request.json"   # Newton 창이 다시 시작하며 Isaac 데모를 띄운다
wait $FF
cp "$ROOT/output/furnace/robot_charge_demo/ingot_drive_gui/"{result.json,tactile_eval.csv,tactile_inputs.jsonl,tactile_predictions.jsonl,grasp_heatmap.png,log.csv} "$OUT/isaac/" 2>/dev/null
cp "$ROOT/output/furnace/robot_charge_demo/ingot_drive_gui.log" "$OUT/isaac/" 2>/dev/null
cp "$LIVE/"{result.json,timeseries.csv,plan_release.json,release.json,actual_release.json,tactile_state.json,geometry_state.json} "$OUT/newton/" 2>/dev/null
for t in 45 70 95; do
  ffmpeg -hide_banner -loglevel error -y -ss "$t" -i "$OUT/screen.mp4" -frames:v 1 "$OUT/screen_t${t}.png"
done
ffmpeg -hide_banner -loglevel error -y -f x11grab -video_size "$SIZE" -i "$DISP" -frames:v 1 "$OUT/screen_final.png"
~/venvs/furnace_newton/bin/python "$HERE/run_tactile_panel.py" --live_dir "$LIVE" --snapshot "$OUT/panel_final.png"
echo "$OUT"
