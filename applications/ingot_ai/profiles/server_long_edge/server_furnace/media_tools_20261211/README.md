# 발표 매체 제작 도구 (2026-12-11)

동작·모델·물리는 바꾸지 않았어요. 렌더링과 재생 도구만 추가했어요. 기준 커밋은 0210f38이에요.

- **`run_robot_charge_demo.py.diff`:**
  - `--media_dir` / `--media_fps`: 1920×1080 카메라 3대를 둬요. 추적(영상), 근접(그리퍼), 용해로(고정)예요.
    - 헤드리스에서는 영상 프레임 시점에만 렌더해요.
    - 사진은 해당 카메라를 현재 위치로 옮기고 세 번 렌더한 뒤 저장해요.
  - `--lighting debug_bright`: 밝은 dome + sun, 자동 노출이에요.
- **`run_tactile_panel.py.diff`:** `--sequence`(여러 저장 상태를 한 프로세스에서 렌더)와 `--dpi`를 추가했어요.
- **`make_panel_state_from_log.py.diff`:** `frame_id all`로 모든 프레임의 재생 상태를 만들어요.
- **`run_newton_release.py.diff`:** 결과에 `basis`(계획 / 실제)를 기록해요.
- **새 파일 (`source/`):**
  - `make_media_video.py`: Isaac 프레임 + 패널 재생 + 자막을 합성해요. 1280×720, H.264, 오디오 없음.
  - `make_splash_compare_video.py`: V4.
  - `make_angle_candidates_figure.py`: P5.
  - `run_media.sh`: V1·V2·V3 실행.
  - `make_ui_zoom_media.py`: V5(UI 확대 영상)와 P6(UI 확대 사진 4장). 기존 V1·V2·V3 실행 기록만 다시 렌더해요(Isaac 재실행 없음).
- **`run_tactile_panel_reason_labels.py.diff`:** 보류 사유 라벨 한글화(접촉 없음 / 한쪽 접촉 / 약한 접촉 / 턱 열림). 위 패널 패치 다음에 적용해요. 표시 문구만 바뀌어요.

**알려진 한계:** 처음 렌더되는 카메라는 자동 노출이 맞기 전이라 검게 나올 수 있어요. 그래서 P2 고정 카메라와 P3 첫 근접 사진은 쓰지 않고, 추적 카메라 사진을 썼어요.
