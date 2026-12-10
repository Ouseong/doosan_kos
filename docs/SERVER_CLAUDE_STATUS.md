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

---

# 추가: 기하 추정기 (aaa369b) + 지그 다중 측정 + 패널 재구성 (2026-12-10 저녁)

시뮬레이션만 실행했어요. 기존 furnace 수정사항과 실행 중인 브리지는 유지했어요. 모델 결과(채택값·후보값)는 로봇 이동에 쓰지 않았어요.
파일 위치: [`server_furnace/geometry_aaa369b/`](../applications/ingot_ai/profiles/server_long_edge/server_furnace/geometry_aaa369b/).

## 적용 커밋과 해시

- `aaa369b`를 받았어요.
- 예제 2개 실행: 단일 1.6 s, 7회 5.7 s. `unittest`는 19개 모두 통과했어요.
- 서버 복사본에는 `geometric_pose.py`, `sequential_position.py`, `sequence_{3,5,7}.npz`만 추가했어요.
  - SHA는 Codex `hashes.json`과 일치해요. `source/SOURCE.json`에 기록했어요.
  - 기존 파일은 2c12d21과 같아요.

## 실행 명령 (서버 `/home/oem/doosan_kos`)

```bash
# 단일 파지: 저장된 입력에 기하 추정 (Isaac 밖, 호스트 venv SciPy)
~/venvs/furnace_newton/bin/python isaac/furnace/run_geometry_observer.py --runs output/furnace/robot_charge_demo/tai_main_s*_off output/furnace/robot_charge_demo/tai_wideyaw_s*_off output/furnace/tactile_ai/gui_runs/gui_seed*/isaac
# 실시간 관찰 (demo_ingot.sh 가 함께 띄움, 최신 프레임만)
~/venvs/furnace_newton/bin/python isaac/furnace/run_geometry_observer.py --watch output/furnace/live/ingot
# 지그 다중 측정 (헤드리스 Isaac, seed = 독립 시행)
bash isaac/furnace/run_fixture_batch.sh "301 302 303 304 305 306 307 308 309 310 311 312"
~/venvs/furnace_newton/bin/python isaac/furnace/run_geometry_observer.py --fixture output/furnace/robot_charge_demo/fix_s3*
~/venvs/furnace_newton/bin/python isaac/furnace/geometry_report.py
```

- 배치는 12회 모두 종료코드 0이에요(`results/fixture_batch.log`). 표의 13번째 시행은 smoke 실행(seed 1)이에요.

## 입력 출처와 측정 ID

- **scene_ray:** 장면의 정답 상대 자세로 만든 합성 센서 입력(gap 27 mm)이에요.
  - 지그 시나리오에서는 판 밖 빈 접촉도 만들어요. 학습 범위 검사를 하지 않는다는 점은 Codex `train_sequence`와 같아요.
- **isaac_pins:** PhysX 핀 관절 입력(gap 약 31 mm)이에요. 기하 모델은 25–30.5 mm만 받아서 대부분 보류해요. 측정값을 27 mm로 바꾸지 않았어요.
- **측정 ID:** `fix_s<seed>/probe<i>`. 시퀀스 파일의 `measurement_id`에 있어요.
- **이동량:** 명령한 지그 축 이동량이에요. 정답이 아니에요.
  - 정답 기준 실제 이동과의 차이는 최대 1.1 mm였어요(98회, 평가 전용).
  - 98개 위치 모두 IK로 도달했어요.

## 출력 경로

- **비교 결과:** `geometry_aaa369b/results/{single_frames.csv, fixture_compare.csv, summary.json, single.png, fixture.png}`
- **지그 입력과 평가 정답:** `results/fixture_inputs/fix_s*/`
  - 시퀀스 1/3/7회 × 2 입력
  - `truth_evaluation_only.json`
- **데모 수정 diff:** `geometry_aaa369b/run_robot_charge_demo.fixture_probe.diff` (`--fixture_probe`, 49c44cc 이후분)
- **누적 diff:** `server_furnace/patches/`
- **새 소스:** `server_furnace/source/`

## 결과

- **단일 파지 (scene_ray, 20 seed × 계획/놓기 직전):**
  - 기하 ψ 채택 4/20, 6/20회, 오차 평균 10.5°, 9.1°(최대 17.5°). 학습 모델은 3.5–3.7°예요.
  - 기하 z 채택 4/20, 9/20회, 1.3–1.6 mm. y 채택 0회.
- **지그 13회 시행 (scene_ray):**
  - 학습 7회: 13/13 채택, y 평균 2.7 mm(최대 6.4), z 2.3 mm(최대 3.9).
  - 기하 7회: 두 좌표 모두 채택 3/13, y 7.7 mm(최대 12.4), z 1.6 mm. 각도 5회 채택, ψ 7.2°(최대 10.1°).
  - 1회와 3회는 두 모델 모두 y를 거의 채택하지 못했어요.
- **처리시간:** 학습 0.04–0.13 s, 기하 0.8 / 1.9 / 4.4 s(1/3/7회).

## 실패 사례 (기하 모델)

단일 파지에서 각도를 채택한 7건을 점검했어요(정답 파라미터의 잔차와 비교, 평가 전용).

- **6건:** 틀린 해(ψ 8–17° 어긋남)의 잔차가 0.08–0.095 mm로, 정답(0.09–0.17)보다 작았어요. 노이즈 0.1 mm에서 해가 모호한데, 모호성 검사가 잡지 못했어요.
- **1건 (`tai_main_s110_off` 계획 프레임):** 채택한 해의 잔차가 0.262 mm로 정답(0.119)보다 커요. 최적화가 전역 최소를 놓쳤는데도 채택됐어요.
- **노이즈가 없으면:** 같은 자세에서 1.69°(정답 1.69°)를 정확히 찾았어요. 같은 입력에 학습 각도 모델은 14.1°를 냈어요.

## 패널 (UI만 수정, 시뮬레이션·모델·로봇 로직은 그대로)

- **구성:**
  - 카드 4개: 핀 눌림(5×5 격자, 깊이 소수점 한 자리, 0 핀은 점, 좌우 0–8 mm 고정) / 인곳 파지 위치·자세 / 투입 계획 / 실행 결과.
  - 위치는 잡는 변 근처를 확대한 판 그림 위에 표시하고, 판 전체 미리보기를 함께 둬요. 정답이 판 밖이면 축을 넓혀요.
  - 기하 결과는 현재 프레임일 때만 표시해요.
  - 보류는 이유 한 줄과 함께 표시해요. 전체 자세 오차가 5°를 넘으면 빨간색으로 강조해요.
  - frame·모델·경로·정의는 '상세 보기'로 접었어요.
- **캡처 (`results/panel_captures/`):**
  - `panel_normal.png`: 지그 7회 seed 304, 위치 확정
  - `panel_partial.png`: GUI seed 202, z만 확정
  - `panel_abstain.png`: GUI seed 206, 전체 보류 + 32.1°
  - `panel_abstain_stale_banner.png`: 이전 데이터 배너
  - `panel_partial_details.png`: 상세 보기
  - 캡처는 저장된 상태를 재생한 것이에요(`--review`).

## 아직 안 한 것

- **선행 수정 요청 두 가지:** 이번 커밋에는 넣지 않았어요.
  - `ai_recheck`가 최신 프레임의 유효 시간·상태·범위를 다시 확인하도록 고치는 것.
  - Newton을 실제 놓는 자세에서 시작하는 것.
  - 그 전까지 AI on/off splash 비교는 AI 효과로 해석하지 않아요.
- **실물:** 지그 시나리오의 실물 지그·충돌 확인과 실물 센서 검증은 하지 않았어요.

---

# 추가: 놓기 직전 재확인 + Newton 실제 놓기 상태 연결 (2026-12-10 밤)

- **변경:** 이 커밋은 f3de2ae 이후 변경분만 담았어요. 내용은 `server_furnace/release_fix_20261210/README.md`, diff는 `patches/`, 새 파일은 `source/`에 있어요.
- **재확인:** 최신 프레임의 상태·시간(1 s)·지원 범위를 먼저 검사해요. 최신이 보류이면 과거 정상 기록으로 보정하지 않아요. 단위 테스트 8개가 통과했어요.
- **Newton 초기 조건:**
  - Newton은 실제 놓는 순간의 PhysX 판 위치·자세·선속도(m/s)·각속도(rad/s)로 시작해요.
  - 단위는 소스로 확인하고, 자세 차분과 대조해서 실측했어요.
  - 계획 미리보기(`result_plan.json`, `frames_plan/`)와 실제 놓기(`result.json`, `frames/`)를 분리했어요.
- **실행 명령:**

  ```bash
  bash isaac/furnace/run_release_compare_batch.sh slow_wide "201 … 208" 12 1 5
  bash isaac/furnace/run_release_compare_batch.sh slow_main "101 102 103 104" 4 1 5
  ~/venvs/furnace_newton/bin/python isaac/furnace/release_compare_report.py
  ```

  Isaac 24회, Newton 48회 모두 종료코드 0이에요.
- **결과 (팔 1배속, 4 m 주행 5 s, 같은 seed AI 끔/켬):**
  - yaw ±12°: 놓는 순간 전체 자세 오차 평균 5.9 → 4.0°(중앙값 7.2 → 3.7°, 좋아짐 4 / 나빠짐 2).
  - yaw ±4°: 3.0 → 2.8°.
  - AI가 바꾼 계획에서 면내 미끄러짐 3건(15–20°)이 났고, 재확인이 3건 모두 보정했어요.
  - splash(실제 놓기 상태 기준) 평균은 2.1 → 2.7 cm(±12°), 2.0 → 2.5 cm(±4°)예요.
  - 계획 자세 기준 splash와는 실행마다 크게 달라요. 놓는 순간 판이 0.06–0.37 rad/s로 돌고 있기 때문이에요.
- **실패·한계:**
  - 계획 자세 Newton 1건이 수치 발산해서 제외했어요.
  - 이번 배치에서 재확인 차단 사례는 없었어요(단위 테스트로만 확인).
  - 12쌍은 소표본이에요.
- **미착수:** `docs/CLAUDE_MEDIA_REQUEST_20261210.md`(발표용 영상·사진)는 아직 시작하지 않았어요. 사용자 확인 후 진행할게요.

---

# 추가: 접촉 판정 · 파지 위치 카드 · 데모 도구 (2026-12-10 밤, 커밋 3개)

시뮬레이션만 했고, 서버 작업 트리와 실행 중인 브리지는 그대로 뒀어요.

1. **`cebd4a2` 접촉 판정·놓은 뒤 측정 갱신** (`server_furnace/fix_contact_20261210/`):
   - 실제 jaw 관절로 턱 열림/닫힘을 판정하고, PhysX 핀으로 양쪽/한쪽/없음과 약한 접촉을 판정해요.
   - 합성 입력은 양쪽·강한 접촉·턱 닫힘일 때만 만들고, 아니면 0이 아니라 보류로 기록해요. PhysX 원본은 그대로 보존해요.
   - 파지 전·한쪽·약한·양쪽·놓은 뒤 상태를 Isaac에서 확인했어요. 한쪽 접촉은 검증용 `--place_dz_mm 6`으로 만들었어요.
   - 같은 seed에서 예전 코드와 비교했을 때 정상 파지 입력과 추정은 노이즈 수준 말고는 같아요.
2. **`ff2807d` 파지 위치 카드 UI** (`server_furnace/ui_grasp_card_20261210/`):
   - 위에서 본 인곳 위에 추정 핀 배열 영역을 그려요(접촉 면적 아님). 판 기준 회전은 −ψ(역변환)이고 테스트했어요.
   - 각도가 보류면 원, 깊이만 있으면 띠로 그려요.
   - 상태 배지와 핀 값의 출처(합성 / 측정)를 표시해요.
3. **이 커밋: 데모 편의 수정** (`server_furnace/demo_tools_20261210/`): 이송 속도 지정, 녹화 대기, Newton 창 한글 폰트.

**알려진 기존 버그:** `--pick_only`와 `--drive_m > 0`을 함께 쓰면 멈춰요(`'drive' is not in list`). 고치지 않았어요.

**다음:** `docs/CLAUDE_MEDIA_REQUEST_20261210.md`의 발표용 영상·사진을 이 버전으로 만들어요. 별도 커밋으로 올릴게요.

---

# 추가: 발표용 영상·사진 (2026-12-11, `docs/CLAUDE_MEDIA_REQUEST_20261210.md`)

- **위치:** `server_furnace/results/media/`. `README.md`에 seed·입력·코드·계획/실제 기준·재생 여부를 적었고, `manifest.json`에 코덱·해상도·fps·오디오·크기를 기록했어요.
- **영상:** V1–V4 모두 H.264, 1280×720, 15–25 fps, 오디오 없음. 파일 크기는 0.6–1.5 MB예요.
- **사진:** P1–P5 5종(P3은 1회·7회 2장, P4는 정상 / 깊이만 / 보류 3장)이에요.
- **화면 소스:**
  - 데스크톱 캡처는 쓰지 않았어요. 헤드리스 Isaac 카메라 렌더와 패널 기록 재생만 썼어요.
  - 실행 코드는 0210f38에 매체 옵션을 더한 것이에요(`server_furnace/media_tools_20261211/`).
- **요청서와 다른 점:**
  - V2는 5배속 실행이라 3배 느리게 재생했어요. 새 코드에서도 실패가 재현됐는데, 이번 원인은 최신 프레임 보류 규칙이에요(놓는 순간 21.3°).
  - V1은 낮은 이송 속도(팔 1배속) 실행이고, 결과는 2.76°예요(이전 GUI 녹화 1.07°와 다름).
  - V4의 "splash 최대 후보"는 sweep 점수 기준이고, 최대 높이 기준 최대와는 0.05 cm 차이가 나요.
  - P2 용해로 고정 카메라 사진이 노출 문제로 검게 나와서, 같은 순간의 추적 카메라 사진으로 대신했어요.
- **미완료:** 없어요. 위 차이는 README에 적었어요.

---

# 추가: UI 확대 영상·사진 (2026-12-11)

- **요청:** V1·V2는 로봇 화면과 나란히 있어 PPT에서 UI 숫자가 작음 → UI만 크게.
- **영상:** `results/media/V5_ui_zoom_seed202.mp4` (21.5 s, H.264, 1280×720, 15 fps, 오디오 없음, 0.35 MB). V1 실행 기록 재생, 4장면:
  파지 전 → 핀 눌림 → 추정 / 깊이만 확정 → 위치 보류 / 놓기 직전 재확인 → 보정 결과 / 놓은 뒤 핀 0 → 파지 없음.
- **사진:** `results/media/P6_ui_zoom_{normal,partial_depth_only,abstain,no_grasp}.png` (2112×1571).
- **표시:** 모든 화면에 "실행 기록 재생 · 시뮬레이션" 배지. 다시 녹화하지 않았고 저장된 패널 상태만 다시 렌더했어요.
- **코드:** `media_tools_20261211/source/make_ui_zoom_media.py`, 패널 보류 사유 라벨 한글화 패치 1개(표시 문구만).

