# 접촉 판정 · 놓은 뒤 측정 갱신 (커밋 1/3, 2026-12-10)

이 커밋에는 91745c3 이후 바뀐 부분만 들어 있어요. 시뮬레이션만 돌렸고, 실제 로봇·ROS·브리지는 건드리지 않았어요.

## 변경

`patches/run_robot_charge_demo.py.diff`, `patches/tactile_ai_link.py.diff`

- **`contact_status()`:** PhysX 측정만으로 판정해요. 정답 자세는 쓰지 않아요.
  - `jaw_state`: 실제 jaw 관절 위치로 정해요. 핀 자유 끝 간격 = shift_p + shift_n이 판 두께 + 2 mm보다 크면 `open`, 아니면 `closed`예요.
  - `contact_state`: `both` / `one_side` / `none`이에요. 눌린 핀 기준은 0.2 mm이고, 아니면 비접촉이에요.
  - `weak_contact`: 양쪽에 닿았지만 한쪽이라도 최대 깊이가 0.6 mm(모델의 활성 핀 기준) 미만이면 약한 접촉이에요.
  - `synthetic_valid`: 양쪽 접촉이고, 약하지 않고, 턱이 닫혀 있을 때만 참이에요.
- **합성(scene_ray) 입력:** `synthetic_valid`가 아니면 0으로 채우지 않고 보류해요.
  - 기록: `{"synthetic_valid": false, "synthetic_withheld": reason}`
  - 이때 AI는 `synthetic input withheld: …`로 보류해요.
  - 한쪽 접촉·약한 접촉을 "양쪽 0으로 측정"한 것처럼 기록하지 않아요.
- **PhysX 원본 보존:** `isaac_pins` 레코드에 원본 깊이와 함께 `contact` 필드를 항상 남겨요.
- **기록 필드:** 평가 CSV에 `jaw_state`, `contact_state`, `weak_contact`, `free_gap_mm`, `pressed_p/n`, `synthetic_valid`, `synthetic_withheld_reason`을 추가했어요. AI 입력 JSONL에도 같은 정보가 있어요.
- **측정 범위:** 파지 전(approach, reach, close)과 놓은 뒤(release, after)도 기록해요. 0.1 s마다 기록하고, 닫기 단계만 0.025 s마다 기록해요.
- **`--place_dz_mm`(검증용, 기본 0):** 잉곳·받침목을 수직으로 올려서, 한쪽 턱이 먼저 닿는 상황을 만들어요.

## 검증 (`results/`, 정답은 평가 전용)

- **단위 테스트:** `source/test_tactile_contact.py` 5개 통과. 파지 전 / 양쪽 / 한쪽 / 약한 접촉 / 턱 열림을 확인해요.
- **Isaac 기록:** `contact_states.csv`, 세 실행

| 상태 | 실행·프레임 | jaw / contact | PhysX 핀 p / n | 합성 입력 | AI |
|---|---|---|---|---|---|
| 파지 전 | slow 1–20 | open / none (간격 62 mm) | 0 / 0 | 보류: contact none | 보류 |
| 한쪽 접촉 | oneside 21–25 (잉곳 +6 mm) | open→closed / one_side | 15 / 0 | 보류: contact one_side | 보류 |
| 약한 접촉 | oneside 26–81 | closed / both, weak | 15 / 6–15 (≤0.4 mm) | 보류: weak contact | 보류 |
| 양쪽 접촉 | slow 22–231 | closed / both | 15 / 15 | 생성 | 추정 |
| 놓은 뒤 | slow 232–257 | open / none (간격 87 mm) | 0 / 0 | 보류 | 보류 |

- **정상 배치에서는:** 닫힐 때 열림에서 양쪽 접촉으로 25 ms 안에 넘어가서, 한쪽 접촉 프레임이 없었어요(두 턱이 대칭으로 닫힘).
- **원본 예시:** `oneside_frames_raw.jsonl`에 한쪽 접촉 프레임의 원본 레코드가 있어요. PhysX 원본 값과 보류된 합성 입력을 함께 확인할 수 있어요.
- **같은 seed에서 예전 코드와 비교:** `compare_with_previous_code.json`
  - 조건: seed 202, yaw ±12°, 5배속, GPU 1. 정상 파지 프레임 38개를 맞춰 비교했어요.
  - PhysX 핀 차이: 중앙값 0.01 mm, 최대 0.23 mm.
  - 합성 입력 RMS 차이: 0.115 mm. 난수열이 밀려서 노이즈 샘플만 달라진 거예요.
  - AI 상태: 38/38 같음. ψ 차이 평균 0.35°, 최대 1.1°.
  - 결론: 정상 파지 입력과 추정은 노이즈 수준 말고는 바뀌지 않았어요.

## 알려진 기존 버그 (이번에 고치지 않음)

- `--pick_only`와 `--drive_m > 0`을 함께 쓰면 `base_x()`가 `'drive' is not in list`로 멈춰요. 검증은 주행 없이 했어요.
