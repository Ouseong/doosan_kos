#!/usr/bin/env bash
# 발표 매체용 헤드리스 실행 (시뮬레이션만). V1 / V3 동시(GPU0/1, 장면 생성 순서 대기) → V2
set -u
R=/kos_workspace; MB=/home/oem/doosan_kos/output/furnace/tactile_ai/media_build
common="--overlay $R/isaac/furnace/config/ingot_floor.yaml --pick floor --pin_k 5000 --headless --tactile_ai $R/isaac/furnace/vendor/ingot_ai --lighting debug_bright --media_fps 15"
docker exec -e CUDA_VISIBLE_DEVICES=0 furnace_kos /isaac-sim/python.sh $R/isaac/furnace/run_robot_charge_demo.py $common --tag media_V1_s202 --run_id media_V1_s202 --seed 202 --place_err 0.020 0.008 12 --speed 1 --drive_m 4 --drive_s 5 --drop_height 0.3 --drop_offset 0.15 --release --angle_json $R/output/furnace/angle_sweep/ingot_al_k2/sweep.csv --tactile_ai_use psi --release_json $R/output/furnace/tactile_ai/media_build/V1_s202/release.json --media_dir $R/output/furnace/tactile_ai/media_build/V1_s202 > $MB/V1_s202/run.log 2>&1 &
p1=$!
for _ in $(seq 1 240); do grep -q "^\[demo\] IK" $MB/V1_s202/run.log 2>/dev/null && break; sleep 1; done
docker exec -e CUDA_VISIBLE_DEVICES=1 furnace_kos /isaac-sim/python.sh $R/isaac/furnace/run_robot_charge_demo.py $common --tag media_V3_fix304 --run_id media_V3_fix304 --seed 304 --speed 2 --fixture_probe --media_dir $R/output/furnace/tactile_ai/media_build/V3_fix304 > $MB/V3_fix304/run.log 2>&1 &
p2=$!
wait $p1 $p2
docker exec -e CUDA_VISIBLE_DEVICES=0 furnace_kos /isaac-sim/python.sh $R/isaac/furnace/run_robot_charge_demo.py $common --tag media_V2_s206 --run_id media_V2_s206 --seed 206 --place_err 0.020 0.008 12 --speed 5 --drive_m 4 --drive_s 1.67 --drop_height 0.3 --drop_offset 0.15 --release --angle_json $R/output/furnace/angle_sweep/ingot_al_k2/sweep.csv --tactile_ai_use psi --release_json $R/output/furnace/tactile_ai/media_build/V2_s206/release.json --media_dir $R/output/furnace/tactile_ai/media_build/V2_s206 > $MB/V2_s206/run.log 2>&1
echo "media runs done $(date -Is)" >> $MB/done.log
