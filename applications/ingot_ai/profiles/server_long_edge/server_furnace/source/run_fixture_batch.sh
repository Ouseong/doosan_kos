#!/usr/bin/env bash
# 지그 고정 다중 측정 배치 (헤드리스, 시뮬레이션만). seed 하나 = 독립 시행 1 회 (탐침 7 위치).
#   bash isaac/furnace/run_fixture_batch.sh "301 302 ..."
# GPU 0/1 번갈아, 앞 실행의 장면 생성("[demo] IK")을 기다린 뒤 다음 실행 (usd/generated 동시 쓰기 방지).
set -u
SEEDS="$1"
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT="$(cd "$HERE/../.." && pwd)"
OUT="$ROOT/output/furnace/tactile_ai/fixture_batch"
mkdir -p "$OUT"
run() {
  docker exec -e CUDA_VISIBLE_DEVICES=$2 furnace_kos /isaac-sim/python.sh /kos_workspace/isaac/furnace/run_robot_charge_demo.py \
    --overlay /kos_workspace/isaac/furnace/config/ingot_floor.yaml --pick floor --pin_k 5000 --tag "fix_s$1" --seed "$1" \
    --speed 2 --headless --tactile_ai /kos_workspace/isaac/furnace/vendor/ingot_ai --fixture_probe --run_id "fix_s$1" \
    > "$OUT/fix_s$1.log" 2>&1
  echo "fix_s$1 exit $?" >> "$OUT/batch.log"
}
wait_built() { for _ in $(seq 1 240); do grep -q "^\[demo\] IK" "$1" 2>/dev/null && return; sleep 1; done; }
echo "fixture batch seeds [$SEEDS] start $(date -Is)" >> "$OUT/batch.log"
set -- $SEEDS
while [ $# -gt 0 ]; do
  run "$1" 0 & p1=$!; wait_built "$OUT/fix_s$1.log"; shift
  if [ $# -gt 0 ]; then run "$1" 1 & p2=$!; shift; wait $p1 $p2; else wait $p1; fi
done
echo "fixture batch done $(date -Is)" >> "$OUT/batch.log"
