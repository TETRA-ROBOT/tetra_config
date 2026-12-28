# tetra_config — 도킹 파라미터

> docking_server 접근 속도, 도크 검출 방식별 설정, 범퍼 접촉 도킹.
> `CONTEXT.md` 의 "AI 에이전트 주의사항" 을 주제별로 나눈 것이다 (2026-12-23). 번호는 그대로 두어 "16번" 같은 참조가 그대로 통한다.
> 패키지 구성과 다른 번호가 어느 문서에 있는지는 [`../CONTEXT.md`](../CONTEXT.md) 를 본다.

5. **도킹 접근 속도**: `params/navigation_{m,h,mh,edu,sm}.yaml` docking_server `controller:` 의 `v_linear_max`·`v_linear_min`·`slowdown_radius` 가
   staging 이후 충전기까지의 속도를 정한다 (graceful: 남은 거리 + 0.25 m 에 비례해 줄인다). 기본 0.10 / 0.0385 / 0.65 = 도크 0.4 m 앞부터 줄여 약 0.04 m/s 로 닿는다.
   관제 API 가 도킹 목표마다 관리자 설정 '도킹 속도'·'감속 시작 거리'로 세 값을 덮어쓰므로, YAML 은 관제 없이 도킹할 때와 재시작 직후 첫 언도킹에만 쓰인다.
   언도킹 후진과 리프트 도킹도 같은 제어기 값을 쓴다. 도킹 중에는 docking_server 파라미터를 바꿀 수 없다 (서버 mutex, tetra_util docs/docking.md).
19. **도크 검출 방식별 설정** (관제 관리자 옵션 `dock_detection`·도킹 위치별 설정, TetraSingleManagement AGENTS "도크 검출 방식"):
    - **ArUco·AR 태그 검출기는 브링업에 넣지 않았다.** `tetra_bringup/launch/dock_marker_detector.launch.py`(인자 `marker:=aruco|ar_track_alvar`, `model`, `marker_size` m)를
      관제 API 가 필요할 때 띄우고 끈다. 그래서 방식을 바꿔도 브링업을 다시 띄우지 않고, 안 쓰는 검출기가 영상을 처리하지 않는다. AprilTag 는 충전기 보호 구역·도킹 버튼도 써서 그대로 늘 뜬다.
      카메라: m·s 후면 usb_cam(`/camera/image_raw`, 프레임 `camera`), 나머지 전방 RealSense 컬러(`/camera1/color/image_raw`, `camera1_color_optical_frame`).
      aruco: aruco_ros `marker_publisher`(노드 `dock_aruco`) → `/dock_aruco/markers`. aruco_ros 는 camera_info D 가 정확히 4 개일 때만 왜곡을 쓰고 아니면 0 으로 본다
      ('length of camera_info D vector is not 4' 경고, 우리 카메라는 5 개 plumb_bob) → image_proc 이 설치돼 있으면 `rectify_node`(노드 `dock_aruco_rectify`, `/dock_aruco/image_rect`)로 편 영상을 `image_is_rectified: true` 로 넘긴다 (2026-12-08, 없으면 예전처럼 원본 + 로그).
      시험 `python3 -m pytest tetra_bringup/test/test_dock_marker_detector.py`. ar_track_alvar: `individualMarkersNoKinect`(노드 `dock_alvar`, cm 단위라 ×100) → `/dock_alvar/ar_pose_marker`.
      둘 다 tetra_util `tetra_dock_markers` marker_relay 가 AprilTag 축으로 돌려 TF `aruco:<id>`·`alvar:<id>` 와 `/dock_markers/<marker>/detections` 를 낸다.
      ar_track_alvar 는 `tetra_dependency/ar_track_alvar`(Jazzy 이식, README). 손으로 띄울 때는 도메인을 확인한다.
    - **라이다 직선 도킹 스캔**: `tetra_navigation2/params/navigation_{edu,h,mh,m,s,sm}.yaml` 의 `tetra_charging_dock`(EDU 는 `tetra_backoff_dock` 도)에 `line_scan_topic`
      (edu /scan, h·mh /scan_merge, m /scan2, s /scan_filtered, sm /scan). 비우면 그 인스턴스는 lidar_line 을 거부한다. 선분 길이·기준 자리는 관제가 목표마다 넣으므로 YAML 기본값은 관제 없이 도킹할 때만 쓰인다.
      M 은 뒤로 도킹해(`/scan2` = 뒤 Cyglidar) 그 센서가 충전기 판을 봐야 한다. 실기에서 어느 스캔이 판을 잘 보는지 아직 확인하지 않았다.
    - **작업대 도크** `tetra_lift_load_dock`·`tetra_lift_unload_dock`(관제 LOAD·UNLOAD·WORKSTATION 위치): 2026-12-08 부터 모든 모델 `navigation_*.yaml` 에 같은 플러그인으로 있다
      (예전에는 M·H 뿐이라 MH·EDU·S·SM 은 그 위치로 도킹하면 실패했다). 방식은 관제가 위치마다 넣고, 모델마다 다른 값만 YAML 에 둔다:
      | 모델 | 처음 방식 | line_scan_topic | ㄷ 자 포트(pocket_scan_topic) | 마커 → 도크(tag_tf_as_detection, translation_x) | lift_action_mode(적재·내리기) |
      |---|---|---|---|---|---|
      | h | lidar(포트) | /scan_merge | /scan_merge | 켬, -0.62 (작업대 20 cm AR 마커에서 범퍼가 0.65 m 앞에 닿음, 2026-12-16. 예전 -0.72 = 충전 도크 값) | 2 · 0 |
      H 작업대 도크 둘은 마커 방식의 마지막 구간도 켠다: `marker_trust_distance` 0.9(가까운 마커는 버리고 전에 본 자세)·`marker_center` true(/scan_merge 양옆 여유로 가운데, 최대 0.10 m) (tetra_util docs/docking.md, 2026-12-16). 범퍼 접촉 작업대는 느려서 H `dock_approach_timeout` 을 30 → 60 s 로 늘렸다 (30 s 로는 닿기 8 cm 앞에서 시간 초과).
      H 는 전원 드라이버 `lift_position_option` 을 켜 리프트 위치(ML)를 `/lift_status` 로 낸다(2026-12-16, M·MH 와 같음). 기본 docking_server `dock_collision_threshold` 1.30 은
      제어 목표(도크 자세 + 0.25 m)에서 잰 값이다: 예전 1.05 는 앞면이 포트 안 13 cm 까지 costmap 검사를 받아 다리 칸에 걸려 멈췄다.
      | m | tag | /scan2 (뒤로 도킹) | 기본 서버엔 없음. 전진 서버 `lift_docking_server` 에 /scan (아래) | 끔 (예전 그대로 마커 자세) | 1 · 0 |
      | mh | tag | /scan_merge | 없음: 리프트가 허리 | 켬, -0.645 | -1 (보내지 않음) |
      | edu·sm | tag | /scan | 없음: 적재 리프트 없음 | 켬, -0.34 | -1 |
      | s | tag | /scan_filtered | 없음: 적재 리프트 없음 | 켬, -0.34 (SM 값, S 실기 미측정) | -1 |
      마커 자리·staging(-0.7)·도착 폭은 작업대마다 다르므로 실기에서 맞춘다. 시뮬레이션(tetra_lab navigation_sim.yaml)에는 아직 작업대 도크가 없다.
    - **M 작업대 전진 도킹 서버** (2026-12-14): Jazzy docking_server 는 `dock_backwards` 를 서버 전체 값으로 두고 실행 중에 못 바꾼다. M 은 충전기에 후진으로 붙어
      ㄷ 자 작업대에 앞으로 들어갈 수 없어, `navigation_m.yaml` 끝의 `lift_docking_server`(dock_backwards false, 작업대 도크 둘만, 전방 SICK `/scan`, `pocket_reference: back_wall`)를
      `launch/lift_docking_setup.py` 가 그 블록이 있는 모델에서만 따로 띄운다 (액션 `lift_dock_robot`·`lift_undock_robot`, cmd_vel → cmd_vel_nav2, 자기 lifecycle manager `lifecycle_manager_lift_docking`:
      못 떠도 주행 전체가 멈추지 않게). 관제가 방식이 lidar 인 작업대만 그쪽으로 보낸다(TetraSingleManagement `lift-dock-server.ts`).
      포트 치수는 2026-12-14 사무실 작업대에서 밀어 넣은 자세의 스캔·지도로 잰 값(안쪽 폭 0.58, 다리 0.59 추정)이라 줄자로 다시 재면 고친다. 양옆 여유가 4.5 cm 뿐이라 여유 검사 값을 H 보다 좁혔다.
      관제 접근 지점은 staging 1.2 m 보다 0.1 m 먼 1.3 m 이고 이 서버 `dock_prestaging_tolerance` 는 0.15 (예전 0.05, 2026-12-16): 접근 지점에 선 오차로 Nav2 가 staging 에 다시 가지 않게.
      H 기본 서버의 작업대 staging 1.4 m 도 관제 접근 지점 1.5 m 와 짝이다 (TetraSingleManagement `dock-approach-plan.ts` LIFT_STAGING_M_BY_MODEL).
      입구 앞 정렬(`pocket_align`) 뒤 제어기 충돌 검사는 정렬 자리에서 1.16 m 떨어진 제어 목표(도크 자세 + 0.25 m)를 기준으로 거르므로 이 서버만 `dock_collision_threshold` 1.3 (기본 서버 1.0).
    - **M 전방 SICK 필터** (2026-12-15): 브링업이 `/scan` → `front_laser_mask`(라이다 마스크 노드, 아래 "라이다 마스크 구역") → `/scan_masked`
      → `front_laser_filter`(ScanShadowsFilter, `params/laser_shadow_filter_m.yaml`) → `/scan_filtered`. 빔 206 은 아무것도 없는데 앞 7 cm·오른쪽 23 cm 에 늘 0.28 m 점을 내 작업대 앞에서 충돌로 멈췄다.
      local·global costmap·collision_monitor 는 `/scan_filtered`, 작업대 포트 검출(`pocket_scan_topic`)과 관제 지도 라이다(DB `lidar_topic_name`)는 `/scan_masked`, AMCL 은 원본 `/scan` 그대로.
      처음에는 laser_filters LaserScanMaskFilter(빔 205~207 NaN, 거리 무관)였고, 같은 날 관리자 구역으로 바꾸면서 M 기본 구역 `params/lidar_masks_default_m.json`(빔 204.5~207.5 · 0.18~0.42 m 의 base_link 사각형)으로 옮겼다.
      그 빔의 먼 점(진짜 벽)은 이제 남는다. box·polygon·footprint 필터는 안에서 lifecycle 노드를 하나 더 만들어 런치 `name=` 이 그것까지 바꿔 같은 이름 노드가 둘이 된다 (관제 노드 상태가 '확인 불가') — 그래서 쓰지 않는다.
      센서를 바꾸거나 옮기면 관리자 설정 → 라이다 마스크 구역에서 다시 그린다.
    - **라이다 마스크 구역** (2026-12-15, `launch/lidar_masks.py` `lidar_mask_node(name, 입력, 출력, model=)`, 노드 tetra_util `tetra_scan_mask`): 관리자가 base_link 다각형으로 그린 구역 안의 점을 NaN 으로 바꿔 다시 낸다.
      구역은 노드가 뜰 때 `PERSISTENT_DIR/lidar_masks.json`(관제가 씀), 없으면 `params/lidar_masks_default_<model>.json`(M 만), 둘 다 없으면 구역 없음 = 그대로 넘김. 관제는 저장할 때 `regions_json` 을 set_parameters 로 넣는다 (재시작 없음).
      관제가 이름 끝 `laser_mask` 로 찾으므로 노드 이름은 `<위치>_laser_mask`·`laser_mask`. respawn 켬. 주행·지도가 보던 토픽은 그대로다 (시험 `tetra_bringup/test/test_lidar_mask_wiring.py`):
      | 모델 | 노드 | 연결 |
      |---|---|---|
      | m | front_laser_mask | `/scan` → `/scan_masked` → shadow → `/scan_filtered` (기본 구역 있음) |
      | h·mh | front_/rear_laser_mask | `/scan_front`·`/scan_rear` → `/scan_*_masked` → shadow → `/scan_filtered_1·2` → 합치기 `/scan_merge` (모든 소비자가 마스크 뒤) |
      | s | front_laser_mask | `/scan` → `/scan_masked` → shadow(예전 laser_filters 예제 런치와 같은 노드 이름·파라미터) → `/scan_filtered`. costmap·도킹 직선만 마스크 뒤, AMCL·관제 지도(`/scan`)·cygbot 뒤 라이다(`/scan2`)는 그대로 |
      | sm·edu | laser_mask | pointcloud_to_laserscan(R270) 출력을 `/scan_unmasked` 로 돌리고 마스크가 `/scan` 으로 낸다 (모든 소비자가 마스크 뒤) |
      **로봇 외곽 안 지우기** (2026-12-16): 모든 런치가 `model=` 을 넘기고 `lidar_masks.py` `model_footprint(model)` 이 `tetra_navigation2/params/navigation_<model>.yaml` local_costmap `footprint` 를
      노드 파라미터 `footprint` 로 넘긴다 (외곽 안 점 = 라이다가 제 몸을 스친 점, M 작업대 도킹이 이 점으로 실패). footprint 를 바꾸면 브링업을 다시 띄워야 마스크에도 들어간다.
      SM·S 의 cygbot 뒤 라이다(`/scan2`)·M 의 뒤 Cyglidar 는 아직 넣지 않았다. 시뮬레이션(tetra_lab)도 넣지 않았다.
      **외톨이 점 지우기** (2026-12-16, tetra_util docs/docking.md `tetra_scan_mask`): 같은 노드가 허공에 한두 점만 뜬 점을 지운다. 기본 켬(파일·기본 파일에 값이 없어도)이라
      런치를 고치지 않고 위 표의 모든 마스크 노드에 들어간다. H·MH·SM·EDU 는 AMCL·도킹 직선까지 모든 소비자가, M·S 는 마스크 뒤 소비자(costmap·작업대 포트·관제 지도)가 받는다.
      laser_filters `LaserScanSpeckleFilter` 를 쓰지 않은 까닭: 모델마다 필터 체인이 없거나(EDU·SM) 다르고, 실행 중 관리자 화면으로 바꾸려면 노드 파라미터 경로가 필요했고,
      그 반경(filter_type 1) 검사는 배열 범위를 확인하기 전에 `ranges[j]` 를 읽는다. 위 표에 없는 뒤 라이다(`/scan2`)에는 들어가지 않는다.
22. **범퍼 접촉 도킹·접점 뒤 범퍼 풀기** (2026-12-10, tetra_util docs/docking.md "범퍼 접촉 도킹과 접점 뒤 범퍼 풀기"): `params/navigation_{h,mh,edu,m}.yaml` docking_server.
    - `tetra_charging_dock`: `contact_backoff`(H·MH true, EDU·M false = 실기 확인 전), `contact_backoff_speed` 0.02·`_max` 0.03·`_timeout` 4.0,
      `bumper_as_contact` false(관제가 도킹 위치마다 넣음)·`bumper_contact_window` 0.15·`_overtravel` 0.05·`_hold` 0.1.
    - `tetra_lift_load_dock`·`tetra_lift_unload_dock`: `bumper_topic` "bumper_data"·`bumper_mask`(1, M 은 뒤로 들어가 8)와 같은 bumper_contact_* 값. 예전에는 작업대 도크에 범퍼가 없었다.
    - H·MH `wait_charge_timeout` 5 → 8 s: 범퍼 풀기(최대 4 s)가 waitForCharge 안에서 돈다.
    - 제자리 회전도 진행으로 세는 PoseProgressChecker (0.5 rad): EDU·M·H·MH. M 은 실기로 확인했고(2026-12-28) H·MH 는 아직이다. S·SM 은 예전 SimpleProgressChecker.
    - M 만 `contact_hold_time` 4.0·`wait_charge_timeout` 12.0 (2026-12-28): 접점이 4 s 이어져야 도킹 성공이고, 그 사이 끊겨 다시 앉히는 시간까지 든다. 다른 모델은 실기로 확인한 뒤 켠다(적지 않으면 0 = 예전처럼 바로 성공).
    - S·SM 은 YAML 에 범퍼가 없어(bumper_topic 없음) 범퍼 접촉을 켜는 요청을 플러그인이 거부한다.
