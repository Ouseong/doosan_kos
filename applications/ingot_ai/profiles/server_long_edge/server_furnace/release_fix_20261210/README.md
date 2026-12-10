# 놓기 직전 재확인 + Newton 실제 놓기 상태 연결 (2026-12-10 밤, f3de2ae 이후 변경분만)

시뮬레이션만 실행했어요. 실제 로봇·ROS·실행 중인 브리지는 건드리지 않았어요.

## 변경 (`patches/`, `source/`)

1. **`recheck_decision()` (`tactile_ai_link.py`), 놓기 직전 재확인:**
   - 최신 프레임이 보류이거나, 오래됐거나(1 s 초과·미래 시각), 각도 지원 범위 밖이면 보정하지 않아요. 과거 정상 기록이 있어도 마찬가지예요.
   - 중앙값에는 최신 기준 0.5 s 안의 연속 정상 프레임만 써요. 보류를 만나면 그 이전 기록은 끊어요.
   - 테스트: `source/test_tactile_recheck.py` 8개 통과.
   - `run_robot_charge_demo.py`의 `ai_recheck`가 이 함수를 써요.
2. **Newton 초기 조건 = 실제 놓는 순간의 PhysX 판 상태:**
   - 위치는 m, Newton 도가니 좌표예요. 원점은 도가니 바닥 중심이고 축은 world와 같아요.
   - 자세는 `quat_xyzw`로, 판 박스 축(x=L, y=W, z=t)이에요.
   - 선속도는 질량중심 기준 m/s, 각속도는 rad/s이고 둘 다 world 축이에요.
   - **Newton 규약 확인:** Newton `body_qd`와 자유 관절 `joint_qd`는 (v_com, ω_world)이고 m/s, rad/s예요(Newton 1.8 `state.py`, `articulation.py`).
   - **Isaac 단위 확인:** Isaac `get_angular_velocity`는 PhysX 텐서 API 값이고 rad/s예요.
     - 들어 올리는 중에 한 스텝(1/240 s) 자세 차분과 비교했어요.
     - 각속도는 API 크기 0.42, 차분 0.52 rad/s예요. deg/s라면 0.007이어야 해요.
     - 선속도는 0.389 / −0.431 vs 0.388 / −0.448 m/s예요.
     - 기록: `release.json`의 `velocity_unit_check`.
3. **계획 미리보기와 실제 놓기 분리 (`run_splash_live.py`):**
   - 계획 미리보기: `plan_release.json` → `frames_plan/`, `result_plan.json`. 놓는 순간 계산을 멈추면 `complete=false`예요.
   - 실제 놓기: `release.json` → `frames/`, `result.json`(`basis=actual_release_state`, 계획 대비 차이 포함).
   - 미리보기 버튼: `basis=preview_recommended_candidate`.
   - 패널 상단 칩은 "Newton: 실제 놓기 기준 / 계획 자세 미리보기"로 표시하고, 계획 미리보기 splash는 따로 표시해요.
4. **배치 비교:**
   - `run_newton_release.py`: 창 없이 계획·실제 상태 각각으로 계산해요.
   - `run_release_compare_batch.sh`, `release_compare_report.py`: 같은 seed·같은 이송 조건의 AI 끔/켬 비교예요.

## 비교 조건

- 이송: 팔 1배속(낮은 속도), 4 m 주행 5 s.
- seed: yaw ±12° 201–208(8쌍), yaw ±4° 101–104(4쌍).
- Newton 설정은 실시간 창과 같아요(dx 32 mm, 40회 반복, 2.5 s, k=2 조정값).
- 결과: `results/pairs.csv`, `results/summary.json`, `results/compare.png`, 실행별 상태와 Newton 결과는 `results/states/`예요.

## 결과 (seed 단위, 정답은 평가 전용)

| | yaw ±12° AI 끔 | yaw ±12° AI 켬 | yaw ±4° 끔 | yaw ±4° 켬 |
|---|---|---|---|---|
| 놓는 순간 전체 자세 오차 평균 / 중앙값 / 최대 | 5.9 / 7.2 / 9.9° | 4.0 / 3.7 / 7.5° | 3.0 / 2.6 / 4.5° | 2.8 / 2.9 / 3.5° |
| 좋아짐 / 나빠짐 (±0.5°) | — | 4 / 2 | — | 1 / 1 |
| 이송 중 면내 미끄러짐 > 3° | 206 (9.1°) | 202·206·207 (15–20°) | 없음 | 없음 |
| 놓는 순간 위치 오차 평균 | 11.7 mm | 13.2 mm | 13.7 mm | 13.4 mm |
| splash 최대 (실제 놓기 상태) 평균 | 2.1 cm | 2.7 cm | 2.0 cm | 2.5 cm |
| splash (계획 자세로 계산, 참고) 평균 | 3.2 cm | 2.6 cm | 3.2 cm* | 3.0 cm |
| 놓는 순간 판 각속도 평균 | 0.18 rad/s | 0.19 rad/s | 0.14 | 0.14 |

`*` 계획 자세 Newton 1건(main 103 AI 끔)이 수치 발산(splash > 1 m)해서 빼고 3건 평균이에요(`newton_diverged`).

- **미끄러짐은 속도 탓만이 아니에요:** 낮은 이송 속도에서도 AI가 바꾼 계획(면내 ψ 반영)으로 손목 경로가 바뀌면 들어 올리는 중에 면내 미끄러짐이 났어요(202, 206, 207).
  - 재확인이 이 세 경우를 모두 보정했어요(3.7°, 6.7°, 0.5°). 5배속 때 보류로 남았던 206도 이번에는 보정됐어요.
- **재확인 차단 규칙:** 이번 배치에서는 놓기 직전 최신 프레임이 모두 정상이라 차단된 경우가 없었어요. 차단 동작은 단위 테스트로만 확인했어요.
- **놓는 순간의 판 회전:** 낮은 속도에서도 판이 0.06–0.37 rad/s로 돌고 있었어요(그리퍼가 열리기 시작하는 순간). 그래서 계획 자세 기준 splash와 실제 놓기 기준 splash는 실행마다 크게 달라요(예: 202 AI 끔 3.1 → 1.2 cm).
- **splash 해석:** AI 켬에서 splash 평균이 조금 큰 이유(놓는 자세 차이인지, 판 회전 때문인지)는 분리하지 않았어요. 12쌍은 소표본이고, k=2 조정값을 쓴 결과라 실물 용탕 예측이 아니에요.
