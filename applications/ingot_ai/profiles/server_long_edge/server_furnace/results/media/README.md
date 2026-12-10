# 발표용 영상·사진 (서버 Claude, 2026-12-11)

모든 매체는 **시뮬레이션**이에요. Isaac Sim 5.1 PhysX에 촉각 AI와 Newton MPM을 붙였고, 실물 로봇이나 실물 용탕이 아니에요.

## 만든 방식

- **데스크톱 캡처 없음:** 데스크톱 화면은 쓰지 않았어요.
  - Isaac 장면은 헤드리스 렌더예요. `--media_dir`, 1920×1080 카메라, `--lighting debug_bright`(밝은 dome + sun, 자동 노출)를 썼어요.
  - 패널은 실행 기록을 프레임별로 재생해서 렌더했어요(저장된 상태 재생).
  - 그래서 개인 화면·터미널·알림이 들어갈 수 없어요. 그래도 각 영상의 시작·중간·끝 프레임을 확인했어요.
- **코드 기준:** 실행 코드는 `0210f38`(접촉 판정·재확인·Newton 실제 놓기 상태 포함)에 매체 옵션을 더한 것이에요(`../../media_tools_20261211/`). 수정 전 코드의 영상과는 섞지 않았어요.
- **입력:** 기본 입력은 합성 센서(`scene_ray`)예요. PhysX 핀은 함께 기록만 해요.
- **정답 값:** 초록 점선과 "정답" 표기는 평가용 표시예요. AI 입력에는 쓰지 않아요.
- **형식:** `manifest.json`에 코덱(H.264), 1280×720, fps, 오디오 스트림 0, 크기(모두 15,000,000 bytes 이하)를 기록했어요.

## 영상

| 파일 | 내용 | seed / 조건 | Newton 기준 | 결과 |
|---|---|---|---|---|
| `V1_success_seed202.mp4` (29.7 s) | 파지 → 이송 → 놓기 직전 AI 재확인 보정 → 놓기. 왼쪽 Isaac, 오른쪽 패널 | 202, 인곳 방향 ±12°, 팔 1배속, 4 m 주행 5 s, AI 켬(psi + 재확인), 12 fps 재생(실시간보다 약간 느림) | 실제 놓기 상태 | 재확인 보정 → 놓는 순간 자세 오차 2.76°, α 70.04°, splash 3.2 cm(계획 기준 1.9 cm) |
| `V2_failure_seed206.mp4` (22.2 s) | 미끄러짐 → 놓기 직전 최신 프레임 범위 밖 → AI 보류 → 보정 안 함 | 206, ±12°, 팔 5배속, 주행 1.67 s, **3배 느리게 재생** | 실제 놓기 상태 | 놓는 순간 자세 오차 21.3°(α 69.95°는 정상), splash 2.1 cm |
| `V3_fixture_seed304.mp4` (26.7 s) | 지그 고정 인곳을 첫 측정 기준 0, +48, −48, +96, −96, +144, −144 mm(지그 축 명령값)에서 7회 접촉 | 304, kinematic 인곳, 그리퍼 방향 고정 | — | 7회 학습 모델: y +12.0 / z +5.6 mm (정답 +12.4 / +7.1). 기하 모델은 보류. 마지막 4 s는 결과 카드(저장 상태 재생) |
| `V4_splash_compare.mp4` (5.2 s) | 선택 후보 vs splash 최대 후보, 같은 시점, 4배 느리게 | sweep `ingot_al_k2` 조건(dx 18 mm, 1.3 s, 정지 상태로 놓기, 도가니 중심에서 0.15 m) | 계획(정지) 자세 | 이번 재계산 α 70°·면내 45°: 2.34 cm / 12 g, α 90°·면내 45°: 9.40 cm / 639 g |
| `V5_ui_zoom_seed202.mp4` (21.5 s) | **UI만 크게** (PPT용). 장면 1 파지 전 → 핀 눌림 → 각도·위치 추정 / 장면 2 깊이만 확정 → 긴 변 방향 위치 보류 / 장면 3 놓기 직전 재확인 → 보정 결과 / 장면 4 놓은 뒤 핀 0 → 파지 없음. 왼쪽은 패널 카드 확대(장면 1·2·4: 핀 + 파지 위치 카드, 장면 3: 파지 위치 + 계획 + 결과 카드), 오른쪽은 핵심 숫자. 모든 화면에 "실행 기록 재생 · 시뮬레이션" 표시 | V1 실행(seed 202) 기록 프레임 10–40 / 140–160 / 212–231 / 232–245. 새로 녹화하지 않고 저장된 패널 상태를 다시 렌더했어요. 기록 프레임을 초당 6–8장으로 재생(실시간 속도 아님), 장면 끝마다 1.5–4 s 정지 | 실제 놓기 상태 (V1과 같음) | V1과 같음 (재확인 보정, 2.76°) |

**V1 참고:**
- 오른쪽 패널의 오른쪽 위 배지는 그 순간의 접촉 상태예요.
- 마지막 화면의 splash는 Newton을 실제 놓는 순간 상태로 다시 계산한 값이에요.

**V3 참고:** 오른쪽 그림의 핀 배열 위치는 평가용 정답 첫 위치를 기준으로 그렸어요. 추정기 입력은 명령 이동량뿐이에요.

**V4 참고:**
- "splash 최대 후보"는 sweep 점수(액면 위 튄 질량 피크) 기준이에요(원본 CSV 647.5 g).
- 최대 높이 기준으로는 α 20°·면내 90°(9.00 cm)가 α 90°·면내 45°(8.95 cm)보다 0.05 cm 커요.
- 같은 조건으로 다시 계산한 값(9.40 cm / 639 g)은 원본(8.95 cm / 648 g)과 조금 달라요(`V4_splash_compare_info.json`).
- 각도마다 놓는 높이가 달라요(0.30 m vs 0.45 m, 로봇 최대 높이). 같은 높이에서의 각도 효과로 해석하면 안 돼요.

## 사진

| 종류 | 파일 | 내용 |
|---|---|---|
| P1 | `P1_gripper_grasp_closeup.png`, `P1_gripper_grasp_wide.png` | 인곳 긴 변을 잡은 직후(V1 실행): 위·아래 핀이 판 가장자리를 무는 근접 사진과 로봇 전체 사진 |
| P2 | `P2_before_release_over_furnace.png` | 놓기 직전 용해로 위(α 70°, V1 실행). 로봇 전체와 용해로가 함께 보여요 |
| P3 | `P3_fixture_probe1of7.png`, `P3_fixture_probe7of7.png` (+ `_closeup`) | 지그 다중 측정 1회째와 7회째(V3 실행) |
| P4 | `P4_panel_normal.png`, `P4_panel_z_only.png`, `P4_panel_abstain.png` (1920×2320) | 패널 카드 세 상태. 정상 = 지그 7회 결과, 깊이만 확정 = V1 이동 중 프레임 150, 전체 보류 = V2 재확인 프레임 57. 모두 저장된 상태 재생 |
| P5 | `P5_angle_candidates.png` (2200×924) | Newton 후보 비교(밝은 배경, 큰 글씨). 원본 sweep CSV, 높이 조건을 그림 안에 적었어요 |
| P6 | `P6_ui_zoom_normal.png`, `P6_ui_zoom_partial_depth_only.png`, `P6_ui_zoom_abstain.png`, `P6_ui_zoom_no_grasp.png` (2112×1571) | UI 확대 네 상태(핀 + 파지 위치 카드 + 핵심 숫자, "실행 기록 재생" 표시). 정상 = 지그 7회 결과(seed 304), 일부 보류(깊이만) = V1 프레임 150, 전체 보류 = V2 프레임 57(놓기 직전, 범위 밖), 파지 없음 = V1 프레임 240(놓은 뒤, 그리퍼 열림, 핀 0/25) |

**P2 카메라:** P2용 용해로 고정 카메라 사진은 자동 노출이 맞기 전이라 검게 나와서 쓰지 않았어요. 같은 순간의 로봇 추적 카메라 사진을 대신 썼어요.

## 재현 (서버 `/home/oem/doosan_kos`)

```bash
bash output/furnace/tactile_ai/media_build/run_media.sh        # V1·V3·V2 Isaac 헤드리스 실행 (= ../../media_tools_20261211/source/run_media.sh)
~/venvs/furnace_newton/bin/python isaac/furnace/run_newton_release.py --state <run>/release.json <run>/release_plan.json --out <run>/newton/result.json <run>/newton/result_plan.json
~/venvs/furnace_newton/bin/python isaac/furnace/make_media_video.py --kind run|fixture ...      # 영상 합성
~/venvs/furnace_newton/bin/python isaac/furnace/make_splash_compare_video.py --out V4_splash_compare.mp4
~/venvs/furnace_newton/bin/python isaac/furnace/make_angle_candidates_figure.py P5_angle_candidates.png
~/venvs/furnace_newton/bin/python isaac/furnace/make_ui_zoom_media.py --out_dir output/furnace/tactile_ai/media   # V5 + P6 (기존 실행 기록만 사용)
```

**V5·P6 참고:**
- 기존 V1·V2는 로봇 화면과 나란히 있어 UI 숫자가 작아서 따로 만들었어요. 이전에는 UI만 있는 자료가 P4(패널 전체, 1920×2320)뿐이었어요.
- 패널은 220 dpi로 다시 렌더한 뒤 카드 영역만 잘랐어요. 패널 코드는 보류 사유 라벨 한글화(`contact none` → "접촉 없음" 등) 외에는 V1–V4와 같아요.
- 파지 위치 카드의 점선 사각형은 평가용 시뮬레이션 정답이고, AI 입력에는 들어가지 않아요.
