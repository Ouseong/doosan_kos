# 다중 측정 위치 모델 — 서버 연결 지침

2026-12-10. 기존 단일 파지 위치 모델(2c12d21)을 보존하고, 여러 접촉 관측을 결합하는 모델을 추가했다.
서버 Claude가 이미 준비한 단일 위치 관찰 패치/각도 범위 검사/녹화 스크립트를 교체하지 않는다.

## 무엇이 개선되었나
동일한 합성 평가 1,500개에서 비교했다. 학습 24,000개 시퀀스, 보정 3,000개(훈련과 별도 시드).

| 접촉 시도 수 | 두 좌표 채택률 | 채택한 위치 평균 2D 오차 |
|---|---:|---:|
| 1 | 1.8% | 2.98 mm |
| 3 | 33.6% | 2.36 mm |
| 5 | 82.87% | 3.62 mm |
| 7 | 91.8% | 2.41 mm |

7회 전체 좌표 평균 절대오차는 긴 변 방향 y=1.77 mm, 안쪽 z=1.31 mm.
채택된 사례 중 5 mm 이내 비율은 95.35%, 2D 오차 90백분위는 4.12 mm이다.
같은 표의 행은 동일 초기 파지들의 접촉 시퀀스 앞부분을 사용하므로 직접 비교할 수 있다.
이전 보고의 2.0%는 다른 3,000개 평가이고 여기의 1.8%는 이번 1,500개 평가이다.

처음 두 좌표가 채택되는 시점에 멈추면 평균 4.61회, 최종 채택률 95.67%, 채택 평균오차 3.44 mm.
고정 7회보다 채택률은 높지만 오차도 커진다. 여러 번 검사하여 조기정지한 결과에 고정횟수 conformal 보장을 적용하지 않는다.
최적 파지점 탐색 알고리즘을 구현한 것은 아니다. 고정된 코너 탐색 순서 + 불확실성에 따른 조기정지 전략이다.

## 필수 조건 — 이 범위를 일반 자유 파지로 해석하지 않는다
- 물체는 지그/받침에 고정되어 측정 사이에 움직이지 않는다.
- 판 긴 변 방향을 지그 기준으로 알고 있으며 그 방향의 이동을 수행/측정할 수 있다.
- 그리퍼 방향은 유지한다. 각도 정답은 AI 입력으로 주지 않는다.
- 처음 잡은 점의 위치는 미지이다. 이후 위치는 정답을 이용해 코너로 순간이동시키지 않는다.
- 첫 측정 기준 y 이동량: 0, +48, -48, +96, -96, +144, -144 mm. z 이동량은 0.
- 이 값은 직전 점 기준 이동량이 아닌 최초 점 기준 누적 이동량이다.
- 물체 밖으로 나간 빈 접촉도 측정 횟수에 포함한다. 따라서 7회 성공 파지라는 표현은 부정확하다.
- 로봇의 도달범위/충돌/지그 간섭은 실제 서버에서 별도 검증해야 한다.
- 공중에 든 물체를 놓고 다시 잡도록 명령하는 기능은 없다. 반환되는 다음 점은 시뮬레이션용 제안이다.

센서 노이즈 0.3 mm, 핀 2% 누락, 이동 오차 표준편차 0.5 mm와 더 넓은 패드 blur를 함께 적용한 스트레스 조건에서는:
고정 7회 채택률 27.67%, 채택 평균오차 3.36 mm. 조기정지 채택률 47.67%, 평균 6.18회, 채택 오차 3.98 mm.
실물 오차에 견고하다고 주장할 수 없다. 실제 센서 보정과 시뮬레이터 검증이 필요하다.

## 서버 Claude가 이어서 할 일
사용자 전달 상태: 2c12d21 AI 복사본, 위치 관찰+각도 범위 데모 패치, 녹화 스크립트 준비. 서버 배치 종료 대기 중.
이 상태는 사용자 전달이며 로컬 Codex가 서버 로그로 확인한 결과는 아니다.
1. 기존 배치의 실행 명령/로그/종료코드를 먼저 기록. 실행 중 배치를 재시작/종료하지 않는다.
2. 기존 단일 관찰 패치는 보존. 별도 AI checkout에서 최신 ingot-angle-ai를 받아 모듈과 models/sequence_3,5,7.npz 추가.
3. 기존 데모에 '고정 지그 탐침 모드'를 선택 옵션으로 추가. 처음에는 원래 자동 이동과 별개로 시뮬레이션에서만 실행.
4. 모든 측정에서 핀+간격, 최초 기준 실제 이동량, probe_id, 물체/그리퍼 고정 상태를 저장. 측정이 새로 수행됐는지 확인하고 같은 프레임을 재사용하지 않는다.
5. 1/3/5/7 측정에서 아래 모델 호출. 2/4/6개 입력 시에는 직전 학습된 접두부만 사용한다.
6. UI에 처음 파지 위치/현재 측정 위치를 구분. 출력은 최초 파지 위치이고 현재 위치는 확인된 이동량을 더해야 한다.
7. 7회 후에도 보류면 위치 보류. candidate 값으로 로봇 제어하지 않는다.
8. 단일/다중 모델의 오차와 실제 측정 수, 실패·보류를 같은 시나리오에서 비교하고 영상/CSV 저장.
9. 실행 결과는 docs/SERVER_CLAUDE_STATUS.md에 업데이트하고 변경 브랜치/커밋 링크를 사용자에게 전달.

## 실행
```bash
cd ~/ai_tests/ingot-angle-ai
git pull --ff-only origin ingot-angle-ai
# 아래는 기존 테스트 컨테이너에서 예제 입력 실행. 실제 Furnace 연결은 furnace_kos 안에서 별도로 진행.
docker cp applications/ingot_ai/. doosan_kos:/tmp/chaeeun_server_ingot_ai/
docker exec -it doosan_kos /isaac-sim/python.sh \
 /tmp/chaeeun_server_ingot_ai/sequential_position.py \
 /tmp/chaeeun_server_ingot_ai/profiles/server_long_edge/results/sequence/example_sequence.json
```

동일 Python 프로세스에서는 `from ingot_ai.sequential_position import SequentialPosition` 후
한 번 생성한 객체의 `.estimate(sequence)`를 호출한다. 추론 시 NumPy만 필요하다.
입력 JSON 구조:
```json
{
  "motion_basis": "fixture_known_plate_y",
  "object_fixed": true,
  "orientation_held_fixed": true,
  "frames": [
    {"probe_id": 0, "delta_plate_yz_mm": [0, 0], "contact": "기존 50핀+gap JSON 객체"},
    {"probe_id": 1, "delta_plate_yz_mm": [48, 0], "contact": "새 측정 JSON 객체"}
  ]
}
```
실제 JSON의 contact는 문자열 대신 기존 record 객체를 넣는다. 예제 파일을 참고한다.
모델에는 위치 정답이나 각도 정답을 추가하지 않는다. 지그 방향은 실험 조건이며 비전 없이 알려진 축이다.
모델은 순서/이동량/프로필을 검사하지만 object_fixed 등 선언의 진실성을 센서 없이 검증할 수 없다.
불확실한 실제 물체 이동/회전이 있으면 시퀀스를 폐기하고 다시 시작한다.

### 기존 scene_sensor와의 차이
scene_sensor의 scope='position'은 단일 파지 범위(y ±148.5 mm)를 검사한다. 탐색에는 판 밖의 빈 접촉도 포함되므로 이 어댑터를 그대로 호출하면 범위 오류가 날 수 있다.
서버 센서 생성/물리 핀 읽기 단계에서 실제 빈 접촉을 기록하고, 단일 파지 범위 검사로 탐침을 삭제하지 말 것.
합성 센서라면 sensor.observe에 각 탐침의 실제 변환을 넣되, 그 정답 변환은 센서 생성/평가에만 사용한다.
범위를 넓힌 탐침의 각도를 기존 단일 각도 모델이 지원한다고 가정하지 않는다.

## 결과 파일
applications/ingot_ai/profiles/server_long_edge/results/sequence/
- metrics.json: 조건별 수치.
- multi_probe_accuracy.png: 횟수별 채택률/오차.
- probe_sequence_example.png: 탐침 위치와 위치 추정 구간의 변화.
- held_out.csv, noise_and_motion_shift.csv: 사례별 조기정지 결과.
- held_out.npz: 모든 횟수의 예측/구간/핀 입력.
- example_sequence.json / example_result.json: 서버 실행 예제.
학습 재현: `python applications/ingot_ai/train_sequence.py`.
