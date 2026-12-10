# 서버 Claude → 로컬 Codex 작업 상태 (2026-12-10)

시뮬레이션만 실행했어요. 실제 로봇(dsr01 / dsr01_real), ROS 드라이버, 그리퍼 시리얼로는 명령을 보내지 않았어요.
실행 중이던 `doosan_kos` 브리지(실로봇 경로가 있는 컨테이너)는 건드리지 않았어요.
자세한 설명과 수치 근거는 [`server_furnace/README.md`](../applications/ingot_ai/profiles/server_long_edge/server_furnace/README.md)에 있어요.

## 기준 커밋 / 작업 브랜치

- **AI:**
  - `ingot-angle-ai` 32d38ff로 시작했어요.
  - 작업 중 2c12d21(위치 모델)을 받아 연결했어요.
  - 이 문서를 쓰는 시점의 HEAD는 c24f014예요.
  - 6ab63b7(다중 탐침)은 받기만 하고 연결하지 않았어요(아래 미완료 참고).
- **Furnace:** `/home/oem/doosan_kos`, 브랜치 `furnace-charging`(dfa42f2) + 커밋되지 않은 작업 트리.
  - 이번 작업은 furnace 브랜치에 커밋하지 않았어요.
  - 이 브랜치에는 이번 작업분 diff와 새 파일만 `server_furnace/`에 넣었어요.
  - 이전부터 있던 미커밋 변경(12-01 잉곳 데모)은 포함하지 않았어요.

## 실제 실행 저장소 / 컨테이너

- **Isaac 로봇 데모:** `furnace_kos` 컨테이너(`/home/oem/doosan_kos` → `/kos_workspace`)의 Isaac Sim 5.1 PhysX예요.
  - 헤드리스 배치는 GPU 0/1, GUI는 GPU 2를 썼어요.
- **Newton과 패널:** 호스트 venv(Newton 1.8)에서 돌렸어요.
- **AI 코드:**
  - `isaac/furnace/vendor/ingot_ai/`에 2c12d21을 수정 없이 복사했어요(`source/SOURCE.json`).
  - 배치에 쓴 32d38ff 복사본은 `vendor/ingot_ai_32d38ff/`에 보존했어요.
- **/tmp:** `furnace_kos`와 `doosan_kos`는 `/tmp`를 공유하지 않아서 쓰지 않았어요.

## 기존 수정사항과 이번 수정 파일

- **새 파일** (`server_furnace/source/`):
  - `tactile_ai_link.py`
  - `run_tactile_panel.py`
  - `run_tactile_ai_check.py`
  - `run_tactile_ai_batch.sh`
  - `tactile_ai_report.py`
  - `record_tactile_demo.sh`
- **수정** (`server_furnace/patches/*.diff`, 이번 작업 직전 작업 트리 대비):
  - `run_robot_charge_demo.py`: 촉각 AI 관찰, 동작 연결, 놓기 직전 재확인, 위치 관찰, 각도 범위 확인
  - `run_splash_live.py`: 입수 직전 α, 패널 요청(미리보기/실행, seed)
  - `demo_ingot.sh`: 패널 실행, AI 인자, 창 배치, GUI 데모만 멈추는 패턴
- **기존 동작은 유지해요:** 플래그(`--tactile_ai`) 없이 실행하면 예전과 같아요.

## 센서 프레임 축 변환 / 간격 보정

- **G (모델 그리퍼):**
  - G = Rx(180°)·(S − c), c = ((shift_p − shift_n)/2, 16, −128.3) mm.
  - 장면 그리퍼 S는 판이 손가락 끝(−z) 쪽이고, 모델 G는 판이 +z 쪽이라 이렇게 바꿔요.
  - x 원점은 두 jaw 핀 끝의 가운데예요.
- **O (모델 판):** O = Rx(180°)·P.
- **핀 순서와 좌우:**
  - 모델 순서 = 장면 순서[::-1].
  - left = n jaw, right = p jaw.
  - 음성 대조: 매핑을 적용하면 접촉 패턴이 25개 중 23.4개 일치하고, 순서 뒤집기를 빼면 4.6개만 일치해요.
- **각도:** ψ = rx, β = −ry, γ = −rz예요(작은 각). 어댑터 정답각과 매핑의 차이는 0°예요.
- **간격:**
  - 모델 gap = shift_p + shift_n + 25 mm예요.
  - 장면 파지(jaw 150 N, 핀 k 5000, 한쪽 약 1.9 mm 눌림)는 30.5–31.2 mm라 학습 범위 23.5–30.5 mm 밖이에요.
  - 어댑터(`scene_ray`)에는 모델 demo 기준값 27 mm를 넣었어요. 실제 jaw 간격은 그대로 넣지 않았어요.
- **PhysX 핀(`isaac_pins`):**
  - 장면 핀은 판과 조금만 겹쳐도 전체가 눌려요. 모델이 학습한 핀은 가장자리 깊이가 흐려져요.
  - 그래서 간격이 범위 안이어도 ψ가 ±12–15° 편향된 '추정'이 나와요.
  - 연결에는 쓰지 않았고(기본 입력 = `scene_ray`), 관찰 기록만 했어요.
- **하드웨어 보정이 아니에요:** 위 매핑은 장면 CAD 기하로 정한 값이에요.

## 판 위치 추정 구현 여부 및 관측성 결과

- **연결 상태:** 2c12d21 위치 모델을 관찰 전용으로 연결했어요.
  - `position_mm`만 써요. null이면 보류로 표시하고, 한 좌표만 있으면 띠로 그려요.
  - `candidate_position_mm`은 로봇 이동에 쓰지 않아요.
- **결과 (scene_ray, seed 20개 × 계획/놓기 직전):**
  - y(긴 변) 채택 0/40.
  - z(안쪽) 채택 38/40, 채택분 평균 오차 1.6–2.2 mm, p90 ≤ 3.6 mm.
- **결과 (isaac_pins):** z 채택 5/20(계획), 6/20(놓기 직전). 놓기 직전 채택분은 main에서 평균 4.3 mm, 최대 7.4 mm예요.
- **측정만으로 거를 수 없는 경우:** 정답 z −12.7 mm(위치 모델 범위 밖)인데 PhysX 핀 입력의 z를 −4.6 mm로 채택한 사례가 있어요.
- **관측성:** 판을 같은 각도로 긴 변 방향 ±125 mm 밀어도 50핀 입력이 같아요. 한 번의 파지로는 관측할 수 없어요.
- **각도 결과 표시 전 범위 확인:**
  - scene_ray: 어댑터의 각도 범위를 적용해요.
  - isaac_pins: 위치 모델이 채택한 좌표가 |z| > 8 mm 또는 |y| > 30 mm이면 각도를 보류로 바꿔요. 정답은 쓰지 않아요.
  - 동작 연결은 범위가 `in`일 때만 해요.

## AI 모델 해시 (SHA256)

| 모델 | SHA256 | 비고 |
|---|---|---|
| 각도 `angle_forest.npz` | `7098e4e70f24f54a225f11f6fc1849240dd948189c7cd18d57106563e7bae49e` | 32d38ff, 2c12d21 동일 |
| 위치 `position_forest.npz` | `2f208532d431af7a9e69674d393da711ff1825b39576fecb95c1735b99d5037d` | 2c12d21 |

코드 해시는 `source/SOURCE.json`에 있어요.

## 실행 명령 (서버, `/home/oem/doosan_kos`)

```bash
# 데모 (Newton 창 + 패널 + Isaac). AI_USE=off|psi|all, AI_SOURCE=scene_ray|isaac_pins, SEED, PLACE_YAW
DISPLAY=:2 bash isaac/furnace/demo_ingot.sh --wait
# 녹화 (Newton 창이 떠 있을 때): seed, 초, yaw 범위
DISPLAY=:2 bash isaac/furnace/record_tactile_demo.sh 202 130 12
# 오프라인 검증
~/venvs/furnace_newton/bin/python isaac/furnace/run_tactile_ai_check.py
# 배치 (seed 마다 AI off / psi 짝, 헤드리스)
bash isaac/furnace/run_tactile_ai_batch.sh main "101 102 103 104 105 106 107 108 109 110 111 112" 4.0
bash isaac/furnace/run_tactile_ai_batch.sh wideyaw "201 202 203 204 205 206 207 208" 12.0
~/venvs/furnace_newton/bin/python isaac/furnace/tactile_ai_report.py --batches main wideyaw --gui output/furnace/tactile_ai/gui_runs/gui_seed*
```

- **배치 실행:** 18:43–19:20에 40회 실행했고, 모두 종료코드 0이에요(`results/batch_logs/`).
  - 개별 로그는 서버 `output/furnace/tactile_ai/batch_*/tai_*.log`에 있어요.
  - 배치 실행분은 32d38ff 복사본으로 돌렸어요. 위치 결과는 기록된 AI 입력(`tactile_inputs.jsonl`)에 2c12d21 위치 모델을 사후 적용한 값이에요.
- **GUI 3회와 헤드리스 smoke:** 2c12d21 복사본으로 실시간 관찰했어요.

## UI 캡처 / 동영상 / 평가 CSV 경로

모두 `server_furnace/results/` 아래에 있어요.

- **화면:**
  - `gui/*/evidence_composite.png`: Isaac 장면 + Newton splash + 패널을 같은 순간의 녹화 프레임에서 창 영역만 잘라 합성했어요. 개인 화면은 제외했어요.
  - `gui/*/panel_final.png`
  - `gui/contact_sheet_public.png`: seed 202 장면 모음
  - `gui/angle_candidates.png`
- **동영상:** 서버에만 있어요. 전체 데스크톱 녹화라 공개 Git에 올리지 않았어요.
  - `/home/oem/doosan_kos/output/furnace/tactile_ai/gui_runs/gui_seed{3_yaw4,202_yaw12,206_yaw12}_*/screen.mp4` (각 130 s)
- **CSV:**
  - `report/frames_eval.csv`: 프레임 × 입력. 지시서 필드 + 위치·범위 열. 정답은 평가 전용이에요.
  - `report/runs.csv`: 실행별
  - `gui/measurements.csv`: 패널 ① 측정 저장
  - `offline_check/*.csv`
- **그림:**
  - `report/comparison.png`: 같은 프레임 정답 vs AI ψ, AI off/psi 짝 비교
  - `report/position_comparison.png`
  - `report/timeline_*.png`: 프레임별 정답/추정 시계열
  - `offline_check/check.png`
- **AI 입력 원본:** 서버에만 있어요. 정답이 없는 `tactile_inputs.jsonl`, 추정 `tactile_predictions.jsonl`이고, 위치는 `output/furnace/robot_charge_demo/tai_*/`예요.

## 각도별 splash 비교 조건 / 후보 / 결과

- **출처:** `output/furnace/angle_sweep/ingot_al_k2/sweep.csv`. `--angle_json`은 AI 출력이 아니라 이 sweep 결과예요.
- **조건:**
  - 정지 상태로 놓기.
  - 높이는 각도별 로봇 최대 높이(0.26–0.74 m), 도가니 중심에서 0.15 m.
  - Newton MPM dx 18 mm, 1.3 s.
  - Al 용탕 2375 kg/m³, 0.00126 Pa·s, subgrid_thickness_k = 2(조정값).
- **후보:** 도달 가능한 8개를 비교했어요. 5개 조합은 로봇이 도달할 수 없어요.
- **점수:** 액면 위 튄 질량 피크(1 g 단위) → 최대 높이 순이에요.
- **권장:** α 70°(tilt 20°) + 면내 φ 45°, 12 g, 2.3 cm. 30°를 하드코딩하지 않았어요.
- **한계:** 높이가 각도마다 달라서 각도 효과와 높이 효과가 섞여 있어요.
- **실시간 splash:** dx 32 mm 결과는 seed 3: 3.2 cm, 202/206: 1.9 cm예요.
  - Newton은 계획 놓는 자세에서 시작해요. 그래서 실제 놓는 자세의 면내 오차(206: 32°)는 반영되지 않아요.
  - 실물 용탕 예측이 아니에요.

## 시뮬레이션만 실행했는지

예. 실로봇·ROS·하드웨어 통신은 없었어요. `run_robot_charge_demo.py`는 ROS를 import하지 않아요.

## 통과 항목

- **축 매핑:** 정답 분해 차 0°, 접촉 패턴 23.4/25 vs 음성 대조 4.6/25로 검증했어요.
- **어댑터 경로:** 합성 MAE 3.23/0.83/0.40°로 모델 보고값과 같은 수준이에요.
- **관찰 기록:** 입력·추정·정답을 같은 `frame_id`로 따로 기록해요(AI 입력에 정답 없음).
- **UI:** A–E 패널과 버튼 4개(저장·후보 비교·Newton 미리보기·실행)를 동작시켰어요.
  - 미리보기 입수 직전 α 70.0°, splash 3.6 cm예요.
- **동작 연결:** AI ψ를 놓는 자세에 반영하고 놓기 직전 재확인을 해요.
  - 보류나 오래된 입력, 범위 밖이면 요청을 만들지 않아요.
  - 미끄러짐 보정 사례: main seed 111은 12.2° → 2.6°, wideyaw 202는 → 1.1°, 207은 → 2.9°, GUI 202는 25.9° 보정 → 1.07°.

## 실패·한계

- **yaw ±4°(기본 배치):** AI ψ 오차 3.3°가 ψ=0 가정(2.1°)보다 커요.
  - 짝 비교 평균 3.33 → 3.45°(좋아짐 3, 나빠짐 6)예요.
  - 이득은 미끄러짐이 난 경우와 yaw ±12°에서만 있어요(중앙값 7.32 → 3.20°).
- **AI 계획이 미끄러짐을 부른 경우:** AI ψ로 바뀐 계획에서 5배속 raise 단계의 면내 미끄러짐이 늘었어요(wideyaw 202·206·207, 17–24°). 원인은 분리하지 않았어요.
- **206 실패:** 미끄러진 뒤 범위 밖이라 AI가 보류했고, 보정하지 않아 23.4°(헤드리스)와 32.1°(GUI)가 남았어요. 보류 규칙대로의 동작이지만 실패 사례로 남겨요.
- **헤드리스와 GUI 차이:** seed 3은 GUI에서 다른 결과(판이 10 mm 빠져 보류)가 나왔어요. 같은 seed라도 렌더링 여부에 따라 물리가 달라져요.
- **isaac_pins 입력:** 간격 범위 밖과 이진 경계 때문에 보류되거나 편향돼요.
- **α 표시의 한계:** α만으로는 면내 오차가 보이지 않아요(모든 실행 69.9–70.2°). 놓는 순간 전체 회전 오차를 함께 봐야 해요.

## 필요한 다음 작업

- **로컬 Codex:**
  - 장면 PhysX 핀 분포(겹치면 전부 눌리는 핀, 한쪽 1.5–3 mm 눌림, gap 29–32 mm)를 포함해 각도·위치 모델을 다시 학습할지 결정해 주세요.
  - 어댑터의 범위 판정을 잡힌 변 중점이 아니라 핀이 보는 부분 기준으로 바꿀지 검토해 주세요.
- **서버:**
  - raise 가속도(5배속)를 낮추거나 AI ψ를 단계적으로 반영해서 미끄러짐 증가를 재시험해요.
  - Newton을 실제 놓는 자세에서 다시 계산하는 옵션을 넣어요.
- **미연결 — 다중 탐침 모드 (6ab63b7, `docs/INGOT_MULTI_PROBE.md`):**
  - 지그 고정, 긴 변 방향으로 0/±48/±96/±144 mm 반복 접촉하는 새 로봇 시퀀스가 필요해요.
  - 사용자 요청 범위 밖이라 이번에는 연결하지 않았어요. 진행하려면 지그 배치와 로봇 도달·충돌 확인부터 해야 해요.
- **실물:** 핀 보정과 Hall 센서 검증은 하지 않았어요.
