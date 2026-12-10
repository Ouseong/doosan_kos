# 210×297×1 mm 잉곳 촉각 각도 AI

기존 조교님 시뮬레이션에 추가하는 **각도 추정 모듈**이다. 로봇·Furnace 장면을 다시 만들지 않는다. 기존 물체 분류 모델을 그대로 재사용한 것은 아니며, 동일한 50핀+간격 입력 개념을 알려진 평판의 각도 회귀로 확장해 새 모델을 학습했다.

## 먼저 실행할 수 있는 것

추론은 NumPy만 필요하다. 학습된 NPZ는 Git에 포함되며 pickle/joblib 실행형 직렬화를 사용하지 않는다.

```sh
python applications/ingot_ai/run.py predict applications/ingot_ai/results/example_contact.json
python applications/ingot_ai/test_ai.py
```

학습 재현에는 NumPy, scikit-learn, matplotlib이 필요하다.

```sh
OPENBLAS_NUM_THREADS=2 python applications/ingot_ai/train.py
```

## 서버에서 독립 AI 연결 시험 (로봇 실행 불필요)

서버의 `~/Desktop/doosan_kos`에는 미커밋 브리지 변경이 있으므로 그 폴더를 checkout/reset/pull하지 않는다. 별도 체크아웃을 사용한다.

```sh
git clone --branch ingot-angle-ai --single-branch https://github.com/Ouseong/doosan_kos.git ~/doosan_kos_ingot_ai
cd ~/doosan_kos_ingot_ai
docker exec doosan_kos mkdir -p /tmp/ingot_ai
docker cp applications/ingot_ai/. doosan_kos:/tmp/ingot_ai/
```

터미널 1: AI 관측기 (센서 JSON만 읽고 결과 JSON을 쓴다).

```sh
docker exec -it doosan_kos /isaac-sim/python.sh /tmp/ingot_ai/run.py watch \
  --input /tmp/ingot_contact.json --output /tmp/ingot_prediction.json
```

터미널 2: 합성 센서 입력 30초. `30 3 -2`는 정답 각도이며, 추정기에 쓰는 JSON에는 정답을 넣지 않는다.

```sh
docker exec -it doosan_kos /isaac-sim/python.sh /tmp/ingot_ai/run.py synthetic \
  --output /tmp/ingot_contact.json --angles 30 3 -2 --seconds 30
```

입력 종료 1초 후에는 자동으로 stale/보류가 되어야 한다. Ctrl-C로 종료한다. 이는 **파일 입출력과 합성 추론 검증**이며 물체가 실제로 움직였거나 센서가 측정한 결과가 아니다.

## 기존 Isaac 브리지와 연결

이 브랜치의 `isaac/m1013_gripper_bridge.py`에는 선택적 플래그 두 개와 루프 내 관측 호출만 추가했다. 플래그가 없으면 기존 동작을 유지한다.

```sh
/isaac-sim/python.sh /kos_workspace/isaac/m1013_gripper_bridge.py \
  --tactile-ai-input /tmp/ingot_contact.json \
  --tactile-ai-output /tmp/ingot_prediction.json
```

이 명령은 **서버 담당자가 기존 미커밋 브리지와 위 선택적 변경을 병합한 뒤** 사용한다. 지금 실행 중인 브리지 위에 중복 실행하지 않는다. 경로 예시는 병합된 코드와 `applications/ingot_ai/`가 `/kos_workspace` 아래 있을 때다. 관측기는 로봇/그리퍼 명령을 발행하지 않으며 기존 브리지의 제어 경로를 수정하지 않는다.

`scene_sensor.write_contact_from_plate_transform(T_G_plate_center_mm, gap_mm, path)`는 기존 시뮬레이터의 물체 상대 자세에서 합성 핀 JSON을 만드는 어댑터다. 서버 담당자가 기존 물체의 world pose와 그리퍼 좌표를 이용해 호출할 수 있다. 물체 축은 x=두께, y=210 mm, z=297 mm이며 원점은 중심이다. 다른 축 정의일 경우 회전 매핑을 먼저 적용한다. G는 실제 핀 위치/좌우 정의에 맞게 보정해야 한다.

**서버 Furnace는 아직 Git에 없는 별도 경로에서 실행되고 있다.** 물체 prim 경로·축·핀 데이터 생성 지점이 확인되지 않았으므로 자동으로 Furnace 객체를 찾아 연결하지 않는다. 위 어댑터와 관측기까지 준비했으며, 서버의 실제 연결 확인은 남아 있다.

## 입력/출력과 보정

입력: `left_depth_mm[25]`, `right_depth_mm[25]`, `gap_mm`, `pin_order`, `gap_definition`, `timestamp_unix_s`, `source`.

- 핀 순서: z=-24,-12,0,12,24의 각 행 안에서 y=-24,-12,0,12,24. 좌우 모두 같은 물리 좌표로 정렬. 펌웨어/기존 GUI 원시 순서를 그대로 넣지 않는다.
- gap은 `reference_jaw_gap_mm_extension_12.5`: 기준면 사이 간격에서 양쪽 가정 핀 돌출 12.5 mm를 빼 자유 핀 끝 간격을 계산한다. **기존 /gripper_command 또는 실제 턱 간격과 자동으로 같다고 가정하지 않는다.** 모델 간격 범위는 약 15–21 mm다. 실물에는 핀 돌출·영점·좌우 부호·간격 정의 보정이 필요하다.
- 모델 좌표 G의 x=턱 닫힘, y=열, z=행. 회전 정의는 `R_GO = Ry(beta) @ Rz(gamma) @ Rx(psi)`이며 일반적인 로봇 RPY/Doosan ZYZ 값이 아니다.
- psi=면내 회전각 ±75°, beta/gamma=두 기울기 ±10°. near-end의 y위치 ±30 mm, z위치 ±8 mm, x편심 ±0.4 mm를 학습했다. 이는 허용된 전체 로봇 자세 범위가 아니라 **판과 그리퍼의 상대 파지 범위**다.
- 출력: `status`, `angles_deg`, `candidate_angles_deg`, `interval_halfwidth_deg`, `reasons`. `abstain`이면 `angles_deg=null`; 후보 숫자를 제어용 확정값으로 쓰지 않는다.
- 무접촉/과다 접촉/포화/학습 범위 밖 간격/넓은 추정 구간은 보류한다. 실시간 입력은 1초 이내의 Unix timestamp가 필요하다.

## 실험의 의미와 한계

학습 18,000개, 불확실성 보정 2,500개, 별도 시드 시험 각 2,000개. 평가 수치는 `results/metrics.json` 참조. 알려진 강체 평판의 ray 교점과 경계 blur, 노이즈를 이용한 합성 모델이다. 힘, 패드 변형, 핀 마찰/히스테리시스, 1 mm 판의 휨, 용탕 물성은 모델링하지 않았다.

모든 핀이 판 내부에 닿으면 면내 방향은 구별할 수 없다. 임의 6D 자세·임의 파지·물체 식별·전체 3D 복원 모델이 아니다. 출력 구간은 합성 보정 분포에서 각 축별 90% split-conformal 구간이며 실제 환경의 보장값이나 3축 동시 90% 보장이 아니다.

현재 모델이 추정한 각도로 로봇 목표를 자동 변경하지 않는다. 먼저 서버에서 ground truth 상대각과 비교하고, 이후 실측 각도 오차 및 파지 안정성을 확인해야 한다. 로컬 테스트 통과와 실제 Isaac 실행 성공은 구분한다.

## Server Furnace profile (2026-12-10)

The running server overlay uses 297 × 105 × 10 mm, grasped near the middle of
its long edge. Use `--profile server_long_edge` for all three CLI modes.
Original A4 weights/results are preserved; the new weights/results live under
`profiles/server_long_edge/`. A mismatched contact profile is rejected.

```bash
python run.py predict profiles/server_long_edge/results/example_contact.json --profile server_long_edge
python run.py watch --profile server_long_edge --input /tmp/server_contact.json --output /tmp/server_prediction.json
# In another terminal; synthetic interface check, not live Isaac measurements:
python run.py synthetic --profile server_long_edge --output /tmp/server_contact.json --angles 30 3 -2 --seconds 30
```

Adapter: `write_contact_from_plate_transform(..., profile='server_long_edge')`.
Object-frame axes are x=10 mm thickness, y=297 mm along the long edge,
z=105 mm inward from that edge. The supplied transform is the plate CENTER;
the adapter subtracts half the inward dimension to obtain the near-edge frame.
Scene prim axes must be explicitly mapped; the actual Furnace source has not
been supplied yet, so this adapter is NOT attached to the running scene.
The near-edge offsets remain x ±0.4, y ±30, z ±8 mm; angles remain
psi ±75, beta/gamma ±10 deg. This is not arbitrary-pose identification.
The demo reference gap is 27 mm (training 24–30 mm), defined using 12.5 mm
pin extension on each side. It is NOT a motor command or a calibrated hardware gap.

Held-out synthetic (2,000 samples): all-frame MAE 3.225 / 1.322 / 1.210 deg;
88.25% accepted. Noise-shift test: 4.085 / 1.510 / 1.517 deg; 51.75% accepted.
No real-world or Isaac end-to-end validation is claimed. Fluid coefficients,
robot trajectory and existing server files are unchanged.
For the optional original bridge observer, `--tactile-ai-model` accepts this
profile's model path. Do not replace the server's locally modified bridge.

## Grasp location model

`position.py predict INPUT.json` / `position.py watch --input INPUT --output OUTPUT`
provide axis-wise positions and abstention for server_long_edge. See
`docs/INGOT_POSITION_MODEL.md` for geometry, integration and evaluation.
Only 2% of held-out synthetic grasps have both axes accepted; do not describe
this as general single-grasp localization. Original angle weights are unchanged.

## Known-ingot geometric baseline (2026-12-10)

`geometric_pose.py INPUT.json --output OUTPUT.json` fits the known 297×105×10 mm
rectangular faces and edges to pin depths. Accepts one contact or the existing
fixed-fixture multi-probe JSON. NumPy + SciPy are required; it is an offline
observer and never commands motion. Ambiguous axes are null, including local
90-degree corner/edge exchange ambiguities. Full boxes are known-shape fits,
not reconstructions of unseen surfaces.

See `docs/INGOT_GEOMETRY_BASELINE.md` and
`profiles/server_long_edge/results/geometry/summary.json` for assumptions,
reproducible tests, measured errors and server handoff. The 24-case development
comparison is synthetic only. Existing learned weights are unchanged.

Server integration status for the earlier models has since been supplied in
`docs/SERVER_CLAUDE_STATUS.md` (49c44cc); it supersedes the older statements above
that the Furnace source had not yet been supplied. This new geometric baseline
has not yet been run in that server scene.
