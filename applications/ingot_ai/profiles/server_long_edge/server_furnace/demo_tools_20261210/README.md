# 데모 편의 수정 (커밋 3/3, 2026-12-10)

동작·모델·물리는 바꾸지 않았어요. 데모를 실행하고 녹화하는 도구만 고쳤어요.

1. **이송 속도 지정** (`demo_ingot.sh`, `run_splash_live.py`):
   - `SPEED` / `DRIVE_S` 환경변수(기본 5 / 1.67 s)로 팔 속도 배율과 4 m 주행 시간을 정해요.
   - Newton 창은 `request.json`의 `speed`, `drive_s`를 받아서 Isaac 데모에 넘겨요.
   - 예: `{"action": "demo", "seed": 202, "place_yaw": 12, "speed": 1, "drive_s": 5}`
2. **녹화가 실제 결과까지 대기** (`record_tactile_demo.sh`):
   - 화면 녹화가 끝난 뒤 Newton 실제 놓기 결과(`result.json`)가 생길 때까지 최대 240 s 기다린 다음 보관해요.
   - 계획 미리보기 결과(`result_plan.json`, `timeseries_plan.csv`)도 함께 보관해요.
   - 인자는 `SEED SECONDS YAW SPEED DRIVE_S`예요.
3. **Newton 창 한글 폰트** (`run_splash_live.py`): "실제 놓기 / 계획 자세 미리보기" 라벨이 네모로 깨지던 문제를 고쳤어요.
