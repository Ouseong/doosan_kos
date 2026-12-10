#!/usr/bin/env bash
# 같은 seed·같은 이송 조건으로 AI 끔/켬 비교 (헤드리스, 시뮬레이션만). 놓는 순간 실제 상태 + 계획 상태로 Newton 을 각각 계산.
#   bash isaac/furnace/run_release_compare_batch.sh NAME "SEEDS" YAW SPEED DRIVE_S
#   예) bash isaac/furnace/run_release_compare_batch.sh slow_wide "201 202" 12 1 5
set -u
NAME="$1"; SEEDS="$2"; YAW="$3"; SPEED="$4"; DRIVE_S="$5"
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT="$(cd "$HERE/../.." && pwd)"
OUT="$ROOT/output/furnace/tactile_ai/release_compare"
mkdir -p "$OUT"; chmod 777 "$OUT"
NEWTON_PIDS=()
run() {   # seed mode gpu
  local tag="rc_${NAME}_s$1_$2"
  docker exec -e CUDA_VISIBLE_DEVICES=$3 furnace_kos /isaac-sim/python.sh /kos_workspace/isaac/furnace/run_robot_charge_demo.py \
    --overlay /kos_workspace/isaac/furnace/config/ingot_floor.yaml --pick floor --pin_k 5000 --tag "$tag" --seed "$1" \
    --place_err 0.020 0.008 "$YAW" --speed "$SPEED" --drive_m 4 --drive_s "$DRIVE_S" --drop_height 0.3 --drop_offset 0.15 --release \
    --angle_json /kos_workspace/output/furnace/angle_sweep/ingot_al_k2/sweep.csv --headless \
    --tactile_ai /kos_workspace/isaac/furnace/vendor/ingot_ai --tactile_ai_use "$2" --run_id "$tag" \
    --release_json "/kos_workspace/output/furnace/tactile_ai/release_compare/${tag}_release.json" > "$OUT/$tag.log" 2>&1
  echo "$tag isaac exit $?" >> "$OUT/batch.log"
}
newton() {   # tag
  CUDA_VISIBLE_DEVICES=1 ~/venvs/furnace_newton/bin/python "$HERE/run_newton_release.py" \
    --state "$OUT/$1_release.json" "$OUT/$1_release_plan.json" --out "$OUT/$1_newton_actual.json" "$OUT/$1_newton_plan.json" \
    > "$OUT/$1_newton.log" 2>&1
  echo "$1 newton exit $?" >> "$OUT/batch.log"
}
wait_built() { for _ in $(seq 1 240); do grep -q "^\[demo\] IK" "$1" 2>/dev/null && return; sleep 1; done; }
echo "release compare $NAME seeds [$SEEDS] yaw ±$YAW speed $SPEED drive_s $DRIVE_S start $(date -Is)" >> "$OUT/batch.log"
for s in $SEEDS; do
  run "$s" off 0 & p1=$!
  wait_built "$OUT/rc_${NAME}_s${s}_off.log"
  run "$s" psi 1 & p2=$!
  wait $p1 $p2
  ( newton "rc_${NAME}_s${s}_off"; newton "rc_${NAME}_s${s}_psi" ) & NEWTON_PIDS+=($!)
done
wait "${NEWTON_PIDS[@]}"
echo "release compare $NAME done $(date -Is)" >> "$OUT/batch.log"
