> 최신 추가: 고정 지그 기반 다중 측정 모델은 `docs/INGOT_MULTI_PROBE.md` 참고. 합성 7회 평가 채택률 91.8%, 실물/서버 검증 전입니다. 단일 파지 모델과 조건이 다릅니다.

# 잉곳 파지 위치 모델 v1 — 서버 Claude 연결 안내

2026-12-10. server_long_edge: 297×105×10 mm. 학습 완료, 합성 데이터 평가 완료.
실행 중인 서버 Isaac 장면 및 실물 검증은 아직 하지 않았다.

## 결과 요약
학습 30,000 / 불확실성 보정 4,000 / 독립 평가 3,000 파지. 시드 410/411/412.
노이즈 변화 조건은 별도 시드 413의 3,000개. 평가 단위는 합성 파지이며 영상 프레임이 아니다.

| 좌표 | 전체 평가 MAE | 좌표 추정 채택률 | 채택한 좌표만의 MAE |
|---|---:|---:|---:|
| 긴 변 방향 y | 60.53 mm | 2.17% | 1.86 mm |
| 끝에서 안쪽 z | 1.55 mm | 86.87% | 1.46 mm |

두 좌표를 모두 채택한 경우는 60/3,000개(2%). 그 경우 평균 2D 위치 오차 2.69 mm.
이 수치를 전체 파지의 위치 정확도라고 표현하면 안 된다. 노이즈 변화 시 두 좌표 채택률은 0.2%로 떨어진다.
긴 변 중앙에서 y=-60/+60 mm 두 위치의 무잡음 핀 값이 완전히 같은 반례를 테스트했다.
학습량만 늘려 해결할 수 없는 관측 한계가 있으므로 y 위치를 보류한다.
현재 결과는 위치 모델의 실험적 기준선이며 자동 이동에 사용할 만큼 검증된 위치 추정기가 아니다.

## 위치의 정확한 의미
좌표는 물체의 가까운 긴 변 중심 기준이다. y는 긴 변을 따라 -148.5~148.5 mm,
z는 판 안쪽 방향이다. 모델 학습 범위 z=-8~20 mm. 음수는 그리퍼 원점의 투영점이 판 바깥인 경우다.
예측점은 그리퍼 좌표계 원점을 판의 중앙 평면에 직교 투영한 점이다.
실제 접촉 핀들의 평균 위치나 물체 무게중심이 아니다. x 방향 위치는 출력하지 않는다.
입력은 좌/우 핀 깊이 50개 + 기준 턱 간격만 사용한다. 정답 위치/각도는 추론 입력에 없다.
센서 생성은 기존 ray/pad-blur 모델이며 실제 충돌/핀 굽힘/폼패드 물리와 다를 수 있다.

## 받기 및 실행
기존 실행 저장소를 덮어쓰지 말고 별도 AI checkout에서 업데이트한다.

```bash
cd ~/ai_tests/ingot-angle-ai
git pull --ff-only origin ingot-angle-ai
docker exec doosan_kos mkdir -p /tmp/chaeeun_server_ingot_ai
docker cp applications/ingot_ai/. doosan_kos:/tmp/chaeeun_server_ingot_ai/
docker exec -it doosan_kos /isaac-sim/python.sh \
 /tmp/chaeeun_server_ingot_ai/position.py predict \
 /tmp/chaeeun_server_ingot_ai/profiles/server_long_edge/results/position/accepted_contact.json
```

실시간 입력 파일 구독 (같은 컨테이너 안에서 실제 생성되는 경로로 바꿀 것):
```bash
docker exec -it doosan_kos /isaac-sim/python.sh \
 /tmp/chaeeun_server_ingot_ai/position.py watch \
 --input /tmp/server_contact.json --output /tmp/server_position.json
```
위 명령은 모델 실행 확인용이다. Furnace는 다른 컨테이너 furnace_kos이므로 /tmp가 공유되지 않는다.
실제 UI 연결은 furnace_kos 내부에 모듈을 별도 복사하거나 공유 볼륨을 사용해야 한다.
새 장면이나 서버 Docker 설정을 무조건 재생성하지 않는다.

## Furnace 안에서 직접 연결
Python 경로에 applications 부모를 추가한 뒤 사용한다. NumPy만 필요하며 추론 시 sklearn은 필요 없다.

```python
from ingot_ai.scene_sensor import write_contact_from_plate_transform
from ingot_ai.position import PositionModel

model = PositionModel()  # 한번만 로드
# T_G_O: 판 중심, 이동 단위 mm. O축 x=두께/y=긴 변/z=안쪽.
truth = write_contact_from_plate_transform(
    T_G_O, calibrated_reference_gap_mm, contact_path,
    profile='server_long_edge', scope='position')
# contact_path JSON을 읽어 model.estimate(record)에 전달.
# truth는 평가용 로그에만 기록하고 AI 입력에 추가하지 않는다.
```

scope='position'은 새 학습 범위를 검사한다. 기존 scope='angle'는 이전 각도 모델의 좁은 파지 범위를 유지한다.
중요: 새 위치 모델의 넓은 y 위치 범위에서 기존 각도 모델 정확도를 보장하지 않는다.
코너 파지를 기존 각도 모델에 그대로 넣어 각도가 검증됐다고 표시하지 않는다.
필요하면 두 모델 각각의 지원 범위 검사와 보류를 UI에 반영하고, 범위를 넓힌 통합 자세 모델은 후속 작업으로 둔다.

## UI 출력 계약
- status: estimate(두 좌표), partial(한 좌표), abstain(둘 다 보류).
- position_mm.along_edge_y / inward_z: 채택 좌표만 숫자, 나머지는 null.
- candidate_position_mm: 디버그용 원시 예측. UI의 확정 위치/제어 입력으로 사용하지 않는다.
- interval_halfwidth_mm: 합성 분포에서 보정한 주변 90% 구간의 반폭. 개별 입력에 대한 정확도 보장이 아니다.
- 채택 기준: y 반폭 20 mm 이하, z 반폭 5 mm 이하 + 접촉/간격 검사.
- partial일 때 점 대신 알려진 좌표의 띠/가능 구간으로 표시한다. y가 null이면 중앙 y=0으로 대체하지 않는다.
- position_mm 자체가 null이면 파일 누락/오래된 입력 등이다. 이전 위치 표시를 지운다.
- 추정 보류/부분 추정을 자동 로봇 동작 승인으로 사용하지 않는다.
- 이 모델은 권장 낙하각이나 splash를 추정하지 않는다.

## 자료 위치 및 재현
applications/ingot_ai/profiles/server_long_edge/results/position/
- position_accuracy.png: 전체 결과와 보류율.
- position_examples.png: 채택/보류/중앙부 사례. 각 조건에서 첫 번째 평가 사례를 사용.
- metrics.json, held_out.csv, noise_shift.csv: 전체 및 조건별 지표/개별 오차 원자료.
- held_out.npz: 정답/예측/구간/채택/정답각도/핀 입력. 훈련에 사용하지 않은 평가 데이터.
- hashes.json: 모델 및 학습 소스 해시.

학습 재현: Python + numpy + scikit-learn + matplotlib 환경에서
`python applications/ingot_ai/train_position.py` 실행.
검증: `python -m unittest discover -s applications/ingot_ai -p 'test_*.py'`.
추가 권장 실험: 동일 각도에서 긴 변을 따라 위치만 바꿔 관측성을 먼저 확인하고,
코너가 핀 배열 안에 들어오는 파지 또는 알려진 이동을 포함한 여러 번의 측정을 비교한다.
