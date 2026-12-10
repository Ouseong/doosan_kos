# 촉각 각도 AI ↔ 용해로 투입 데모 연결 (2026-12-10)

시뮬레이션 전용이에요. 실제 로봇(dsr01 / dsr01_real), ROS 드라이버, 그리퍼 시리얼로는 아무 명령도 보내지 않아요.
`run_robot_charge_demo.py`는 ROS를 import하지 않고 `furnace_kos` 컨테이너 안의 PhysX 관절만 움직여요.

## 무엇을 연결했나

| 단계 | 내용 | 파일 |
|---|---|---|
| 모델 | `ingot-angle-ai` 브랜치 `32d38ff`의 `applications/ingot_ai`를 수정 없이 복사 (코드 + `server_long_edge` 모델). 커밋·SHA256은 `SOURCE.json` | `isaac/furnace/vendor/ingot_ai/` |
| 좌표 어댑터 | 장면 S/P 프레임 ↔ 모델 G/O 프레임, 핀 순서, 좌우, 간격 정의, 각도, 투입각 α | `isaac/furnace/sim/tactile_ai_link.py` |
| 오프라인 검증 | 축 매핑, 핀 순서 음성 대조, PhysX식 핀 입력, 긴 변 방향 관측성 | `isaac/furnace/run_tactile_ai_check.py` |
| Isaac 관찰 | 파지 중 0.1 s마다 PhysX 핀 입력 / 어댑터 합성 입력 → AI. 입력·추정·정답을 같은 `frame_id`로 따로 저장 | `run_robot_charge_demo.py --tactile_ai` |
| 동작 연결 | 놓는 자세 계산과 놓기 직전 재확인에 AI ψ 사용 (보류·오래된 입력이면 사용 안 함) | `--tactile_ai_use psi` |
| UI | Newton 창 옆 패널: A 핀·접촉, B AI 자세, C 투입 계획, D 실행 결과, E 버튼 4개 | `isaac/furnace/run_tactile_panel.py` |
| Newton | 입수 직전 α, 패널 요청(미리보기 / 실행) | `run_splash_live.py` |
| 평가 | seed 배치 (AI off / psi 짝), CSV·그림 | `run_tactile_ai_batch.sh`, `tactile_ai_report.py` |

## 좌표 (장면 축과 모델 축은 다르다)

- **S (장면 그리퍼):**
  - x = jaw 닫힘 방향(판 법선), y = 핀 열, z = 몸체 쪽 +, 손가락 끝 −.
  - 핀 (y, z) = (16 + 12i, −128.3 + 12k) mm.
  - 핀 끝 x = +shift_p, −shift_n.
- **P (장면 판):**
  - 원점 = 판 중심, x = 두께, y = 긴 변 297, z = 짧은 변 105.
  - 잡힌 긴 변 = +z 쪽.
- **G (모델 그리퍼):**
  - x = 닫힘, y = 열, z = 행, 원점 = 핀 배열 중심.
  - 판은 +z 쪽에 있다고 가정.
- **O (모델 판):**
  - x = 두께, y = 긴 변, z = 잡힌 변에서 안쪽.
- **S → G 변환:**
  - G = Rx(180°)·(S − c), c = ((shift_p − shift_n)/2, 16, −128.3) mm.
  - x 원점은 두 jaw 핀 끝의 가운데예요. 모델이 핀 끝을 대칭이라고 가정하기 때문이에요.
- **P → O 변환:** O = Rx(180°)·P.
- **핀 순서:** 모델 순서 = 장면 `PIN_YZ`의 역순 `[::-1]`. 모델 left = 장면 n jaw, right = p jaw.
- **간격:** 모델 gap = 핀 자유 끝 간격 + 2 × 12.5 mm = shift_p + shift_n + 25 mm.
- **각도:**
  - 모델 정의는 R_GO = Ry(β) Rz(γ) Rx(ψ)예요.
  - 장면 파지 오차와의 관계(작은 각)는 ψ = rx, β = −ry, γ = −rz예요.
  - ψ는 판 법선 축 회전(면내 각)이고, 투입각 α가 아니에요.
- **투입각 α:**
  - α = acos(|n_판 · z_world|): 0° = 눕힘, 90° = 수직.
  - sweep의 tilt θ와는 α = 90° − θ 관계예요.
  - 면내 φ는 α에 나타나지 않아요. 그래서 놓는 순간 오차는 전체 회전 오차로도 보고해요.

## 입력 소스 두 가지 (항상 둘 다 기록)

- **`scene_ray` (지시서의 어댑터 경로, 기본):**
  - 장면의 그리퍼-판 상대 자세에 `scene_sensor.write_contact_from_plate_transform(..., profile='server_long_edge')`를 적용해 모델 자신의 ray/pad-blur 합성 센서로 핀 50개를 만들어요.
  - 간격은 모델 demo 기준값 27 mm를 써요. 장면 jaw 간격을 그대로 넣지 않아요.
  - AI 입력 JSON에는 핀과 간격만 있고 정답 자세는 없어요.
- **`isaac_pins`:**
  - PhysX 핀 prismatic 관절 변위 50개 + 장면 jaw 간격이에요.
  - 장면 파지(jaw 150 N, 핀 k 5000)는 한쪽 약 1.9 mm 눌림이라 gap ≈ 30.5–31.2 mm예요. 모델 학습 범위는 23.5–30.5 mm예요.
  - 또 Isaac 핀은 판과 조금만 겹쳐도 핀 전체가 눌려요. 모델은 가장자리 깊이가 흐려지는 핀으로 학습했어요.
  - 그래서 보류되거나 편향돼요. 결과 절에 기록해요.

## 실행

```bash
# 데모: Newton 창(왼쪽 아래) + 촉각 AI 패널(오른쪽) + Isaac 로봇 데모 (GPU 2, DISPLAY 필요)
DISPLAY=:2 bash isaac/furnace/demo_ingot.sh            # 바로 시작
DISPLAY=:2 bash isaac/furnace/demo_ingot.sh --wait     # 대기. 패널 ④ 또는 Newton 창 Demo 로 시작
#   AI_USE=off|psi|all (기본 psi)  AI_SOURCE=scene_ray|isaac_pins (기본 scene_ray)  SEED=…  NEWTON_GEOM / PANEL_GEOM
# 패널 버튼: ① 측정 저장 (PNG + measurements.csv) ② 각도 후보 비교 (sweep 결과 그림)
#            ③ 시뮬레이션 미리보기 (로봇 없이 권장 후보를 Newton 에서) ④ 시뮬레이션 실행 (Isaac 데모 다시)

# 오프라인 검증 (Isaac 불필요)
~/venvs/furnace_newton/bin/python isaac/furnace/run_tactile_ai_check.py

# 평가 배치 (헤드리스, GPU 0/1) + 정리
bash isaac/furnace/run_tactile_ai_batch.sh main "101 102 … 112" 4
bash isaac/furnace/run_tactile_ai_batch.sh wideyaw "201 … 208" 12
~/venvs/furnace_newton/bin/python isaac/furnace/tactile_ai_report.py --batches main wideyaw
```

## 결과 (2026-12-10, 시뮬레이션만, 정답은 평가 전용)

독립 표본은 seed 하나(= 파지 1회)예요. 정확도는 AI 연결 off 실행에서 seed마다 계획 프레임 1개, 놓기 직전 프레임 1개로 계산했어요. 연속 프레임은 독립 표본으로 세지 않았어요.

### 1. 오프라인 축 매핑 검증

출처: `output/furnace/tactile_ai/offline_check/`, 400 자세, 학습 범위 안.

- **정답 분해식:** 어댑터 정답각과 이 매핑의 분해식 차이는 0.0°예요.
- **핀 접촉 패턴:** 매핑을 적용하면 25개 중 평균 23.4개가 일치해요. 순서 뒤집기를 뺀 음성 대조에서는 4.6개예요. 순서·좌우·부호 매핑이 맞다는 뜻이에요.
- **어댑터 입력 → AI:** 400/400 추정. ψ/β/γ MAE 3.23 / 0.83 / 0.40°로, 모델 보고값(3.2°)과 같은 수준이에요.
- **장면 핀 기하 입력(Isaac 물리 핀과 같은 겹침 규칙) → AI:**
  - 실제 장면 간격 31.2 mm: 0/400 추정, 전부 `gap_outside_training_range`.
  - 간격만 27 mm로 맞추면 396/400 추정, ψ MAE 3.61°.
- **긴 변 방향 위치:** 판을 긴 변 방향으로 ±125 mm 밀어도 50핀 입력이 같아요. 한 번의 파지로는 관측할 수 없어요.
  - 어댑터는 잡힌 변 중점을 기준으로 범위를 판정해요. 그래서 ψ ≠ 0이면 핀 입력이 같아도 15–20 mm만 밀려도 거절해요.

### 2. Isaac 관찰 (seed 단위)

| 배치 | 입력 | 프레임 | 추정 / seed | ψ 평균 오차 | ψ=0 가정 시 |
|---|---|---|---|---|---|
| main (yaw ±4°, 12) | scene_ray | 계획 | 12/12 | 3.33° (최대 12.1°) | 2.09° |
| main | scene_ray | 놓기 직전 | 12/12 | 3.20° | 3.32° |
| main | isaac_pins | 계획 / 놓기 직전 | 3/12 / 4/12 | 1.59° / 7.49° (최대 11.8°) | |
| wideyaw (±12°, 8) | scene_ray | 계획 | 8/8 | 3.72° (최대 6.9°) | 7.05° |
| wideyaw | scene_ray | 놓기 직전 | 8/8 | 4.53° | 5.82° |
| wideyaw | isaac_pins | 계획 / 놓기 직전 | 2/8 / 2/8 | 2.79° / 2.73° | |

- **yaw ±4°:** AI ψ는 0°로 가정하는 것보다 낫지 않아요.
- **yaw ±12°:** 오차가 절반 정도로 줄어요.
- **PhysX 핀 입력:**
  - 장면 간격 30.5–31.2 mm는 학습 범위 23.5–30.5 mm의 경계 밖이라 대부분 보류해요.
  - 간격이 범위 안으로 들어온 프레임에서는 이진 경계 때문에 ψ가 ±12–15° 편향된 채로 '추정'이 나오기도 해요.
  - 그래서 연결에 쓰지 않아요(기본 입력 = scene_ray).

### 3. 파지 위치 모델 v1 (관찰 전용, `position_mm`만 사용)

- **y(긴 변 방향):** scene_ray 40 프레임(20 seed × 2) 중 채택 0이에요.
- **z(안쪽):** 채택 38/40, 채택분 평균 오차 1.6–2.2 mm(p90 ≤ 3.6 mm)예요.
- **isaac_pins:** z 채택이 계획 5/20, 놓기 직전 6/20이에요. 놓기 직전 채택분 오차는 main에서 평균 4.3 mm, 최대 7.4 mm예요.
- **측정만으로 판정할 때의 한계:** 놓기 직전 정답 z가 −12.7 mm로 학습 범위(−8..20) 밖이었는데도, PhysX 핀 입력의 z를 채택한 사례가 있어요. 측정만으로는 이 경우를 걸러낼 수 없어요.

### 4. 동작 연결 (같은 seed, AI off vs psi, 놓는 순간 판 자세 오차 GT)

| 배치 | 평균 | 중앙값 | 최대 | 좋아짐/나빠짐 (±0.5°) | 재확인 보정 |
|---|---|---|---|---|---|
| main 12쌍 | 3.33 → 3.45° | 2.56 → 2.91° | 12.16 → 7.71° | 3 / 6 | 2 |
| wideyaw 8쌍 | 5.83 → 5.93° | 7.32 → 3.20° | 9.96 → 23.41° | 5 / 1 | 2 |

- **재확인이 고친 사례:** 미끄러짐(raise 중 면내 −12°)이 난 main seed 111은 12.2° → 2.6°가 됐어요.
- **AI 계획이 미끄러짐을 부른 사례:**
  - wideyaw 202, 206, 207은 AI ψ로 바뀐 계획에서만 raise 단계(5배속 0.6 s)에 판이 17–24° 미끄러졌어요.
  - 재확인이 202, 207은 고쳤어요(1.1°, 2.9°).
  - 206은 미끄러진 뒤 각도 모델 범위를 벗어나 AI가 보류했고, 규칙대로 보정하지 않아 23.4°가 남았어요.
  - 원인 분리(가속도·관절 경로)는 하지 않았어요.
- **α에는 이 오차가 안 보여요:** 놓는 순간 α는 43개 실행 모두 69.9–70.2°예요. 면내 오차는 α에 나타나지 않아요.

### 5. GUI 녹화

출처: `output/furnace/tactile_ai/gui_runs/`.

| seed (yaw) | AI 재확인 | 놓는 순간 오차 | 명령 / 실제 / 입수 직전 α | splash (Newton 실시간 dx 32 mm) |
|---|---|---|---|---|
| 3 (±4°) | 보류 — raise 중 판이 바깥으로 10 mm 빠져 두 모델 범위 밖 | 0.65°, 25.7 mm | 70.0 / 69.98 / 70.00° | 3.2 cm |
| 202 (±12°) | 보정 25.9° | 1.07°, 8.7 mm | 70.0 / 70.02 / 69.63° | 1.9 cm |
| 206 (±12°) | 보류 → 보정 없음 (실패 사례) | 32.1°, 33.7 mm | 70.0 / 70.19 / 69.63° | 1.9 cm |

- **Newton의 시작 자세:** Newton은 계획 놓는 자세에서 시작해요. 그래서 206의 실제 면내 오차 32°는 splash에 반영되지 않았어요.
- **subgrid_thickness_k = 2:** 조정값이에요. splash를 실물 용탕 예측으로 해석하면 안 돼요.

### 권장 투입각 (패널 C, ② 버튼)

- **근거 데이터:** `output/furnace/angle_sweep/ingot_al_k2/sweep.csv`.
  - 정지 상태로 놓기, 높이 = 각도별 로봇 최대(0.26–0.74 m), 도가니 중심에서 0.15 m.
  - Newton MPM dx 18 mm, 1.3 s, Al 2375 kg/m³, 0.00126 Pa·s, k = 2(조정값).
  - 도달 가능한 8 후보 비교, 5 조합은 로봇 도달 불가.
- **점수:** 액면 위 튄 질량 피크(1 g 단위) → 최대 높이 순이에요.
- **결과:** α 70°(tilt 20°) + 면내 φ 45°, 12 g, 2.3 cm예요.
- 높이가 각도마다 달라서 각도 효과와 높이 효과가 섞여 있어요. 30° 같은 고정값은 쓰지 않았어요.
