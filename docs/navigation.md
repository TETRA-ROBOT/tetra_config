# tetra_config — Nav2 주행

> Nav2 lifecycle, Route Server, 구간 비용 필터, AMCL, 주행 BT·복구, 태그 staging, 주행 알고리즘.
> `CONTEXT.md` 의 "AI 에이전트 주의사항" 을 주제별로 나눈 것이다 (2026-12-23). 번호는 그대로 두어 "16번" 같은 참조가 그대로 통한다.
> 패키지 구성과 다른 번호가 어느 문서에 있는지는 [`../CONTEXT.md`](../CONTEXT.md) 를 본다.

2. **Nav2 수명주기(Lifecycle)**: `nav2_lifecycle_manager` 노드가 AMCL, Controller, Planner의 상태를 `unconfigured` -> `inactive` -> `active` 순으로 관리합니다.
3. **경로 지정 주행 Route Server**: `tetra_navigation2/launch/route_server_launch.py` 를 `navigation_launch.py` 가 포함한다 (설치돼 있을 때만).
   빈 그래프는 거부되므로 `graphs/route_placeholder.geojson` 으로 뜨고, 실제 그래프는 관제 API 가 `set_route_graph` 로 읽힌다.
   Nav2 본체와 다른 lifecycle manager(`lifecycle_manager_route`)라 Route Server 문제로 Nav2 기동이 멈추지 않는다. 파라미터: `params/route_server.yaml` (모든 모델 공통).
4. **구간 비용 필터(PENALTY 구간)**: 실기 `params/navigation_{m,h,mh,s,sm,edu}.yaml` 의 global_costmap 에 `filters: ["zone_keepout_filter"]`(nav2_costmap_2d::KeepoutFilter,
   `filter_info_topic: /costmap_filter_info`)가 있다. 마스크(`/zone_filter_mask`)와 필터 정보는 관제 API 가 transient_local 로 보낸다 (TetraSingleManagement `lib/robot/zones/zone-filter-publisher.ts`).
   마스크 값(1~90%)이 비용이 되어 전역 경로가 그 구간을 되도록 피한다. 구간이 없으면 값이 모두 0 이라 동작이 예전과 같다.
   local_costmap 에는 넣지 않았다 (제어기까지 피하게 하면 좁은 곳에서 멈출 수 있다). 시뮬레이션 `tetra_lab/robot_gazebo_sim/params/navigation_sim.yaml` 에는 아직 없다.
6. **AMCL 과 자동 위치 재추정**: 모든 모델 `params/amcl_localization_*.yaml` 은 `likelihood_field_prob` 을 쓰고 무작위 파티클 주입(`recovery_alpha_*`)을 끈다
   (주입이 위치를 튀게 했다). 위치를 잃으면 `launch/auto_relocalization_launch.py`(모델별 `tetra_navigation_*.launch.py` 가 include)의
   `auto_relocalizer`(tetra_util/tetra_relocalization)가 스캔을 지도에 맞춰 바로잡는다. 그 `scan_topic` 은 AMCL 과 같게 준다 (H·MH `scan_merge`).
   AMCL YAML 에 `use_sim_time` 을 쓰지 않는다: params 파일 값이 런치의 `-p use_sim_time` 보다 우선해서 실로봇 AMCL 이 sim time 으로 뜬다.
8. **주행 BT 와 복구 동작**: Jazzy bt_navigator 는 `navigate_to_pose.bt_xml_filename` 을 읽지 않는다. BT 는 반드시 `default_nav_to_pose_bt_xml`·`default_nav_through_poses_bt_xml` 로 준다
   (예전 `~/ros2_ws/...` 경로는 무시돼 Nav2 기본 BT 의 Spin 1.57 rad·BackUp 0.3 m 복구가 돌았고, H 가 후진하다 뒤쪽 안테나가 부서졌다).
   EDU 를 뺀 모든 모델은 `behavior_trees/navigate_*_w_replanning_and_recovery.xml`(기본 BT 에서 Spin·BackUp 제거: costmap 초기화·대기만)을 쓴다. EDU 는 `_edu.xml`(BackUp 만 제거).
   H·MH·M·S·SM·EDU collision_monitor 는 정지(stop) 다각형과 감속 다각형을 따로 둔다 (H 만 라이다 자기검출 없음을 실기 확인, M·S·SM·EDU 는 미검증).
   SM·EDU 는 같은 차체(메시 x -0.350~0.142, y ±0.230)라 footprint·정지 다각형이 같다 (2026-12-02, 예전 S 복사값은 뒤 3.2 cm·좌우 1.5 cm 작았다).
   velocity_polygon 의 속도 구간은 빈틈없이 덮는다: 덮지 않는 속도에서는 직전 다각형이 남고 "Velocity is not covered" 경고가 난다. SM 은 뒤 센서가 없어 MPPI `vx_min: 0.0`.
   모든 모델 YAML 에 `docking_server` 섹션이 있어야 한다 (navigation_launch.py 가 늘 띄움. 없으면 Nav2 전체가 활성화되지 않는다. S 는 2026-12-02 에 SM 구성으로 넣음, 도크 기하는 S 실기에서 다시 잰다).
   **S `dock_collision_threshold` 0.45 → 0.70** (2026-12-29 창고 롱런): SM 값 0.45 는 제어 목표(도크 자세 + 0.25 m)에서 재므로 로봇이 도크 0.2 m 앞까지 costmap 충돌 검사를 받는다.
   도킹이 도크 0.17~0.35 m 앞에서 'Collision detected'(오류 905)로 실패해 올렸지만, 실제 원인은 충전기 바로 앞에 그린 가상벽이었다(벽을 옮긴 뒤 사라짐). 이후 롱런은 모두 0.70 으로 돌렸다.
   **S 2D 지도 주행은 지역 costmap 에서 3D 점구름 층(STVL: 리복스)을 뺀다** (2026-12-31, `tetra_navigation_s.launch.py` → `navigation_launch.py obstacle_3d:=false`, 임시 덮어쓰기 파일).
   3D 지도(RTAB-Map, `tetra_3d_navigation`)는 기본값 true 로 SICK·CygLiDAR·리복스를 같이 본다. 리복스는 0.504 m 에서 아래 7° 까지만 봐 1 m 앞 0.38 m 아래 물체를 못 보므로 3D 도 2D 라이다를 뺄 수 없다.
   가상벽(virtual_obstacle_source)은 모든 모델에서 `clearing: False` 다 (map 원점에서 광선을 그어 라이다 장애물을 지웠다). 벽을 지우면 관제가 costmap 을 비운다.
   **가상벽은 모든 모델(시뮬레이션 navigation_sim.yaml 포함)에서 라이다와 다른 레이어 `virtual_wall_layer`(ObstacleLayer, footprint_clearing_enabled False)에 있다** (2026-12-15, 예전에는 EDU 만).
   같은 obstacle_layer 에 있으면 라이다 광선(clearing)이 지나가며 벽 칸을 지워, 라이다로 비어 보이는 곳에 그린 벽 위로 전역 경로가 났다.
   plugins 순서는 obstacle_layer 바로 뒤(inflation 앞). 경로 지정 주행은 Route Server 가 costmap 을 안 봐서 관제가 벽을 지나는 구간을 닫는다 (TetraSingleManagement `route-wall-guard.ts`).
   `navigation_launch.py` 는 `use_respawn` 기본 True (죽은 노드를 다시 띄우면 lifecycle_manager 가 다시 활성화), controller_server 로그는 `controller_log_level`(기본 error, 제어 주기 경고로 로그가 1.4 GB 까지 컸다).
   H footprint 는 뒤쪽 안테나(7 cm)까지 넣어 뒤 끝이 -0.504 m 다. 장착물이 차체 밖으로 나오면 footprint 와 정지 다각형을 같이 늘린다.
   **막혔을 때 후진** (런치 인자 `reverse_driving`, 기본 false, 2026-12-07, 관제 옵션 `allow_reverse_driving`): `navigation_launch.py` `_resolve_reverse_params` 가
   `params/reverse_driving/reverse_allowed.yaml`(bt_navigator 기본 BT 를 `*_reverse.xml` 로, MPPI `FollowPath.vx_min: -0.2`) 또는 `forward_only.yaml`(`vx_min: 0.0`)을
   controller_server·bt_navigator 에 덧씌운다 (알고리즘 덧씌우기 뒤). `_reverse.xml` 은 TETRA BT 의 복구 RoundRobin 을 costmap 초기화 → Wait 5 s → BackUp 0.25 m·0.05 m/s(10 s) 순서로 바꾼 것이다 (Spin 없음).
   **허용 모델 `_REVERSE_DRIVING_MODELS` = h·mh·s·m**: 뒤쪽이 local costmap 과 collision_monitor 둘 다에 들어온다 (H·MH 뒤 SICK → `/scan_filtered_2`·`/scan_merge`, S 뒤 Cyglidar `/scan2`). BackUp 은 local costmap footprint 로,
   cmd_vel 은 collision_monitor 뒤쪽 정지 다각형으로 한 번 더 막힌다. SM(Cyglidar 주석 처리, 2026-08-19 SM 처음 들여올 때부터. 하드웨어는 앞 Kanavi 뿐), EDU(뒤 센서 없음)는 true 여도 forward_only 로 뜬다.
   **M (2026-12-08)**: 새 차체는 뒤 Cyglidar(`/scan2`, use_cyglidar), 예전 차체는 뒤 초음파(`/range_points_{rl,rr,dl,dr}`, 0.5 m 안일 때만 점 하나)라 `navigation_m.yaml` collision_monitor 에 둘 다 넣고
   `source_timeout: 0.0` 으로 둔다 (Jazzy 는 소스가 늦으면 'invalid source' 로 로봇을 세운다. 없는 쪽이 그렇게 된다). 후진 정지 다각형(Halt backward, 뒤 -0.61 m)은 예전부터 있었다.
   초음파는 센서마다 한 점(4 개 합쳐 최대 4 점)이라 min_points 6 인 Halt 로는 서지 않아, 초음파만 보는(`sources_names`) min_points 1 `VelocityPolygonRearSonar`(후진 때만 같은 뒤 자리)를 더했다.
   드라이버는 0.5 m 안에 없으면 빈 구름을 계속 내므로 지나간 장애물은 지워진다. 도메인 77 에서 단독 collision_monitor 로 확인: 뒤 센서 없음 → 후진 통과, 뒤 0.15 m 초음파 → 후진 0·전진 통과, 빈 구름 → 다시 후진.
   그 대신 M 은 뒤 센서가 끊겨도 collision_monitor 가 알려 주지 않는다. 실기에서 `collision_monitor_state` 로 뒤 장애물에 STOP 이 나는지 본다.
   **기본(false)도 바뀌었다**: 예전에는 controller_mppi.yaml 의 `vx_min: -0.35` 로 MPPI 를 고르면 뒤 센서 없는 모델도 후진했다. 이제 후진을 켠 허용 모델만 MPPI 가 후진한다. RPP·DWB 는 `FollowPath.vx_min` 을 선언하지 않아 무시된다.
   파일이 설치되지 않았으면(launch 폴더는 symlink 라 바로 바뀌지만 params·BT 는 `colcon build --packages-select tetra_navigation2` 가 필요) 경고와 함께 `algorithms/none.yaml` 로 뜬다.
   시험 `python3 -m pytest tetra_bringup/test/test_reverse_driving.py` (BT 노드 이름을 Jazzy `nav2_tree_nodes.xml` 로, 모델별 뒤 센서 연결, 런치 선택). 도메인 77 에서 H(true → reverse BT·vx_min -0.2, 모든 노드 active)·M(true → 거부, 기본 BT·0.0)을 띄워 확인했다 (2026-12-07, M 은 12-08 부터 허용 모델).
14. **태그 staging 직접 주행** (`tag_staging_direct`, 2026-12-01): `params/navigation_{m,mh,edu,sm,h}.yaml` 의 `tetra_charging_dock` 은 태그가 보이면
    staging 까지 Nav2(NavigateToPose, map·AMCL) 대신 플러그인이 odom 으로 직접 몬다 (tetra_util `tetra_docking/src/direct_staging.cpp`).
    이 주행은 도킹 서버의 초기 인식 루프 안에서 돌아서 `initial_perception_timeout` 을 예전 값 + `tag_staging_direct_timeout`(20 s)으로 늘렸다
    (M 35 → 55, 나머지 5 → 25). 2026-12-25 에 MH·SM·S 45, EDU 50 으로 더 늘렸다: 좌우 탐색 한 바퀴(서서 보기 포함 약 29~46 s)가 25 s 안에 끝나지 않았다. 그래서 태그가 처음부터 안 보여 Nav2 로 staging 에 간 경우에도 태그 탐색이 예전보다 오래(최대 이 시간) 돈다.
    끄려면 `tag_staging_direct: false` 와 예전 `initial_perception_timeout` 으로 되돌린다.
15. **주행 알고리즘 고르기** (`controller:=`·`planner:=`, 2026-12-01): `tetra_navigation2/launch/navigation_launch.py` 가 런치 인자로 받은 id 의
    `params/algorithms/controller_<id>.yaml`·`planner_<id>.yaml` 을 모델 YAML 위에 controller_server·planner_server 파라미터로 덧씌운다 (`_resolve_algorithm_params`).
    기본값 `default` 와 모델 YAML 과 같은 플러그인이면 덧씌우지 않고(`none.yaml`), `<kind>_<id>_<model>.yaml` 이 있으면 먼저 쓴다. 플러그인 이름(FollowPath·GridBased)은
    바꾸지 않아 BT·경로 지정 주행·관제의 속도 넣기가 그대로다. 모델 런치(`tetra_navigation_<model>.launch.py`)는 인자를 그대로 넘긴다.
    관제의 관리자 설정 → 주행 설정이 고르고 Nav2 를 다시 띄운다 (TetraSingleManagement AGENTS "주행 설정"). 파일마다 독립 configure 로 확인했다(MPPI 는 local_costmap 이 있어야 configure 된다).
    파일을 더하면 `params/algorithms/README.md` 와 관제 `lib/robot/nav-algorithms.ts` 목록을 같이 고친다. TEB 는 Jazzy 패키지가 없어 파일을 두지 않았다.
    **선속도 상한과 앞을 보는 거리** (2026-12-22): 모든 모델 velocity_smoother `max_velocity[0]` 은 YAML 에서 1.0 m/s(뒤로 -1.0, EDU 는 0)로 뜬다(관제 없이 띄울 때의 상한).
    관제가 Nav2 준비·선속도 변경 때 그 모델의 상한(공식 최고 속도, 관리자 시험 상한을 켜면 최대 2.0)과 선속도에 맞춘 가감속(0.5 m/s 까지 YAML 값, 2.0 m/s 에서 60 %)으로
    `max_velocity[0]`·`max_accel[0]`·`max_decel[0]` 과 RPP `approach_velocity_scaling_dist`·`max_lookahead_dist` 를 바꾼다 (TetraSingleManagement `drive-profile.ts`. YAML 가감속을 바꾸면 거기 표도).
    RPP(모델 YAML·`controller_rpp.yaml`)는 `use_velocity_scaled_lookahead_dist: true`, `lookahead_time: 1.2`, `min_lookahead_dist` = 예전 고정 `lookahead_dist`(M 0.9, 나머지 0.8)라
    느린 주행은 예전과 같고 빠를수록 멀리 본다. 실기 M 1.5 m/s 시험(고정 0.9 m)에서 정지 다각형에 막혀 목표 앞에 섰다.
    **속도별 정지 다각형** (`launch/speed_polygons_setup.py`, navigation_launch.py 가 collision_monitor 에 덧씌움): 모델 YAML 의 정지(stop) velocity_polygon 의 `forward_fast`(0.45~2.0 m/s 한 칸, 1.0 m/s 크기)를
    0.45·0.6·0.8·1.0·1.25·1.5·1.75·2.0 칸으로 나눈다. 앞 끝 = forward_fast 앞 끝 − 정지거리(1.0) + 정지거리(칸 위 속도), 정지거리(v) = 0.263·v + v²/3 (반응 0.238 + 0.025 s, 바퀴 정지 램프 1.5 m/s²).
    1.0 m/s 칸은 예전 forward_fast 와 1 cm 안으로 같고, 0.45~1.0 m/s 는 예전보다 짧아(목표 앞 설비에 덜 걸림) 1.0 m/s 넘으면 길어진다(M 2.0 m/s 앞 2.19 m). 뒤 끝·폭·회전 범위는 그대로.
    맨 위가 1.5 인 감속 다각형(M·S translation_forward_high, H 둘)은 2.0 까지 늘린다. YAML 은 고치지 않았다: 런치가 `/tmp/tetra_speed_polygons_<yaml>_<pid>.yaml` 을 만들어 덧씌우고 무엇을 바꿨는지 로그에 찍는다.
    관제의 앞 여유 감속(TetraSingleManagement `lib/robot/clearance/`)이 같은 정지거리 식을 쓴다. 식을 바꾸면 두 곳을 같이 고친다.
    시험 `python3 -m pytest tetra_bringup/test/test_speed_polygons.py` (식이 M creep·slow 를 재현, 칸이 빈틈없이 2.0 까지, 1.0 칸 = forward_fast). 도메인 94 단독 collision_monitor 로 M 덧씌운 값이 configure 되는 것까지 확인했다.
    **1.0 m/s 넘는 속도는 실기에서 돌려 보지 않았다**: 관제 시험 상한으로 넓은 곳에서 제동 거리·짐 흔들림을 보고 관제의 모델 공식 값을 올린다.
