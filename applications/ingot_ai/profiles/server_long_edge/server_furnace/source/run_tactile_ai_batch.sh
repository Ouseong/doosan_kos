#!/usr/bin/env bash
# 촉각 AI 연결 평가 배치 (헤드리스, furnace_kos 컨테이너, 시뮬레이션만). seed 하나 = 독립 파지 1 회.
# 같은 seed 를 AI 연결 off(관찰만) / psi(놓는 자세 + 놓기 직전 재확인) 두 번 돌려 놓는 순간 오차를 비교한다.
#   bash isaac/furnace/run_tactile_ai_batch.sh NAME "SEEDS..." [YAW_DEG]
#   예) bash isaac/furnace/run_tactile_ai_batch.sh main "101 102 103" 4
# GPU 0, 1 에 나눠 돌리되, 두 실행이 같은 usd/generated 파일을 동시에 다시 쓰지 않도록 앞 실행의 장면 생성("[demo] IK")을 기다린다.
set -u
NAME="$1"; SEEDS="$2"; YAW="${3:-4.0}"
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT="$(cd "$HERE/../.." && pwd)"
OUT="$ROOT/output/furnace/tactile_ai/batch_$NAME"
mkdir -p "$OUT"
SWEEP=/kos_workspace/output/furnace/angle_sweep/ingot_al_k2/sweep.csv
run() {   # $1 seed $2 mode $3 gpu
  local tag="tai_${NAME}_s$1_$2"
  docker exec -e CUDA_VISIBLE_DEVICES=$3 furnace_kos /isaac-sim/python.sh /kos_workspace/isaac/furnace/run_robot_charge_demo.py \
    --overlay /kos_workspace/isaac/furnace/config/ingot_floor.yaml --pick floor --pin_k 5000 --tag "$tag" --seed "$1" \
    --place_err 0.020 0.008 "$YAW" --speed 5 --drive_m 4 --drive_s 1.67 --drop_height 0.3 --drop_offset 0.15 --release \
    --angle_json "$SWEEP" --headless --tactile_ai /kos_workspace/isaac/furnace/vendor/ingot_ai --tactile_ai_use "$2" \
    --run_id "$tag" > "$OUT/$tag.log" 2>&1
  echo "$tag exit $?" >> "$OUT/batch.log"
}
wait_built() { for _ in $(seq 1 240); do grep -q "^\[demo\] IK" "$1" 2>/dev/null && return; sleep 1; done; }
echo "batch $NAME seeds [$SEEDS] yaw ±$YAW deg start $(date -Is)" >> "$OUT/batch.log"
for s in $SEEDS; do
  run "$s" off 0 &
  p1=$!
  wait_built "$OUT/tai_${NAME}_s${s}_off.log"
  run "$s" psi 1 &
  p2=$!
  wait $p1 $p2
done
echo "batch $NAME done $(date -Is)" >> "$OUT/batch.log"
