# tetra_config - AI Agent Context

## 개요
TETRA 로봇의 런치(Launch) 파일, 센서 융합(EKF), 2D/3D SLAM, 그리고 Nav2(내비게이션2) 파라미터를 집중 관리하는 설정 패키지 그룹입니다.

## 서브 패키지 맵

| 서브 패키지 | 역할 | 주요 파일 |
|---|---|---|
| `tetra_bringup` | 6종 로봇 모델별 메인 브링업 런치 및 EKF 필터 설정 | `launch/tetra_bringup_*.launch.py`, `params/ekf_<model>.yaml` |
| `tetra_navigation2` | Nav2 자율주행 스택 (BT Navigator, Costmap, Controller, Planner) | `launch/tetra_navigation_<model>.launch.py` → `navigation_launch.py`, `params/navigation_<model>.yaml`·`amcl_localization_<model>.yaml` |
| `tetra_cartographer` | Cartographer 2D SLAM 과 3D 매핑 엔진(RealSense) 런치·Lua. 2026-12-15 부터 웹 관제 2D 매핑 기본 엔진(모든 모델). 웹 관제 2D 런치는 확률 지도를 `scripts/trinary_map_relay.py` 가 0·100·-1 로 바꿔 `/map` 으로 낸다(occupancy grid 는 `map_probability`, 시험 `test/`) | `launch/cartographer_mapping.launch.py`(웹 관제 2D), `cartographer_3d_mapping.launch.py`(웹 관제 3D 엔진), `cartographer_<model>.launch.py`(손으로), `config/*.lua` |
| `tetra_rtabmap` | RTAB-Map 기반 3D Visual/LiDAR SLAM 및 메모리 관리 | `launch/tetra_rtabmap.launch.py` |
| `tetra_lio_sam` | LIO-SAM 3D 매핑 엔진(Livox MID-360) 런치·파라미터, Livox 점 변환기, map→odom 브리지 | `launch/lio_sam_mapping.launch.py`(웹 관제 3D 엔진), `params/lio_sam_mid360.yaml`·`extrinsics_<model>.yaml` |

## 실행 흐름 다이어그램

```
  [ tetra_bringup ]
         │
         ├──> [ tetra_wheel_driver ] + [ tetra_power_driver ] (하드웨어 구동)
         ├──> [ robot_state_publisher ] (URDF TF 발행)
         ├──> [ ekf_filter_node ] (Odom + IMU 센서 융합)
         └──> [ rosbridge_websocket ] (웹 백엔드 통신 포트 9090)
```

## AI 에이전트 주의사항
1. **모델별 브링업**:
   - `tetra_bringup_m.launch.py`: 기본 TETRA-M 모델 (2D LiDAR)
   - `tetra_bringup_h.launch.py`: TETRA-H 대형 모델 (듀얼 LiDAR + Realsense)
   - `tetra_bringup_s.launch.py`: TETRA-S 3D 매핑 모델
   - 모델과 상관없이 같은 노드(URDF 발행, joy, rosbridge·rosapi, 위치 발행, EKF, 후면 usb_cam + apriltag)는
     `tetra_bringup/launch/bringup_common.py` 의 함수로 만든다. 모델별 launch 파일에는 차이만 남긴다
     (센서, 직렬 포트 기본값, xacro 폴더·인자, EKF 파일, rosbridge 메시지 크기, 태그 모서리 왜곡 보정 여부).
     공통 블록을 launch 파일에 다시 복사하지 않는다: 한 곳만 고치고 나머지를 빠뜨린 적이 있다 (apriltag undistort_corners).
     launch 폴더의 모듈은 `tetra_serial_ports.py` 처럼 `sys.path` 에 그 폴더를 넣고 import 한다.
2. **Nav2 수명주기(Lifecycle)**: `nav2_lifecycle_manager` 노드가 AMCL, Controller, Planner의 상태를 `unconfigured` -> `inactive` -> `active` 순으로 관리합니다.
3. **경로 지정 주행 Route Server**: `tetra_navigation2/launch/route_server_launch.py` 를 `navigation_launch.py` 가 포함한다 (설치돼 있을 때만).
   빈 그래프는 거부되므로 `graphs/route_placeholder.geojson` 으로 뜨고, 실제 그래프는 관제 API 가 `set_route_graph` 로 읽힌다.
   Nav2 본체와 다른 lifecycle manager(`lifecycle_manager_route`)라 Route Server 문제로 Nav2 기동이 멈추지 않는다. 파라미터: `params/route_server.yaml` (모든 모델 공통).
4. **구간 비용 필터(PENALTY 구간)**: 실기 `params/navigation_{m,h,mh,s,sm,edu}.yaml` 의 global_costmap 에 `filters: ["zone_keepout_filter"]`(nav2_costmap_2d::KeepoutFilter,
   `filter_info_topic: /costmap_filter_info`)가 있다. 마스크(`/zone_filter_mask`)와 필터 정보는 관제 API 가 transient_local 로 보낸다 (TetraSingleManagement `lib/robot/zones/zone-filter-publisher.ts`).
   마스크 값(1~90%)이 비용이 되어 전역 경로가 그 구간을 되도록 피한다. 구간이 없으면 값이 모두 0 이라 동작이 예전과 같다.
   local_costmap 에는 넣지 않았다 (제어기까지 피하게 하면 좁은 곳에서 멈출 수 있다). 시뮬레이션 `tetra_lab/robot_gazebo_sim/params/navigation_sim.yaml` 에는 아직 없다.
5. **도킹 접근 속도**: `params/navigation_{m,h,mh,edu,sm}.yaml` docking_server `controller:` 의 `v_linear_max`·`v_linear_min`·`slowdown_radius` 가
   staging 이후 충전기까지의 속도를 정한다 (graceful: 남은 거리 + 0.25 m 에 비례해 줄인다). 기본 0.10 / 0.0385 / 0.65 = 도크 0.4 m 앞부터 줄여 약 0.04 m/s 로 닿는다.
   관제 API 가 도킹 목표마다 관리자 설정 '도킹 속도'·'감속 시작 거리'로 세 값을 덮어쓰므로, YAML 은 관제 없이 도킹할 때와 재시작 직후 첫 언도킹에만 쓰인다.
   언도킹 후진과 리프트 도킹도 같은 제어기 값을 쓴다. 도킹 중에는 docking_server 파라미터를 바꿀 수 없다 (서버 mutex, tetra_util CONTEXT.md).
6. **AMCL 과 자동 위치 재추정**: 모든 모델 `params/amcl_localization_*.yaml` 은 `likelihood_field_prob` 을 쓰고 무작위 파티클 주입(`recovery_alpha_*`)을 끈다
   (주입이 위치를 튀게 했다). 위치를 잃으면 `launch/auto_relocalization_launch.py`(모델별 `tetra_navigation_*.launch.py` 가 include)의
   `auto_relocalizer`(tetra_util/tetra_relocalization)가 스캔을 지도에 맞춰 바로잡는다. 그 `scan_topic` 은 AMCL 과 같게 준다 (H·MH `scan_merge`).
   AMCL YAML 에 `use_sim_time` 을 쓰지 않는다: params 파일 값이 런치의 `-p use_sim_time` 보다 우선해서 실로봇 AMCL 이 sim time 으로 뜬다.
7. **정지 중 EKF 방향 흐름 (M·H·MH·S·SM)**: `ekf_{m,h,mh,s,sm}.yaml` 의 imu0 는 `imu/data_gated` 다. 브링업이 띄우는 `imu_standstill_gate`(tetra_util/tetra_imu_gate, `bringup_common.imu_standstill_gate_node`)가
   바퀴가 서 있으면 IMU 회전 속도를 **0 으로 바꿔** 보낸다(막지 않는다: H·MH·S·SM 은 회전을 IMU 에서만 받아, 막으면 EKF 가 마지막 회전 속도 추정을 이어 적분한다).
   바퀴는 서 있는데 몸체가 크게 돌면(짧은 창 평균 2°/s 또는 10 초에 2° 넘음: 밀어 돌림·들어 옮김·바퀴 헛돎) IMU 를 그대로 넘기고 감지 전 회전도 0.5 초 동안 더해 따라잡는다.
   실측: M 2026-11-20 정지 중 -6°/h, H 2026-12-09 충전기 위 남은 자이로 약 -16°/h(IMU 캘리브레이션·정지 중 자동 영점 뒤에도, 잡음 0.3°/s 라 영점을 더 정확히 못 잡음).
   시험 `tetra_util/tetra_imu_gate/test`(1 시간 정지 0.3° 미만, 90° 밀어 돌림 1° 안, 2 시간 잡음에 잘못 넘김 0), 연결 `tetra_bringup/test/test_imu_gate_wiring.py`.
   EDU 는 EKF 가 IMU 를 쓰지 않는다(바퀴 방향만).
8. **주행 BT 와 복구 동작**: Jazzy bt_navigator 는 `navigate_to_pose.bt_xml_filename` 을 읽지 않는다. BT 는 반드시 `default_nav_to_pose_bt_xml`·`default_nav_through_poses_bt_xml` 로 준다
   (예전 `~/ros2_ws/...` 경로는 무시돼 Nav2 기본 BT 의 Spin 1.57 rad·BackUp 0.3 m 복구가 돌았고, H 가 후진하다 뒤쪽 안테나가 부서졌다).
   EDU 를 뺀 모든 모델은 `behavior_trees/navigate_*_w_replanning_and_recovery.xml`(기본 BT 에서 Spin·BackUp 제거: costmap 초기화·대기만)을 쓴다. EDU 는 `_edu.xml`(BackUp 만 제거).
   H·MH·M·S·SM·EDU collision_monitor 는 정지(stop) 다각형과 감속 다각형을 따로 둔다 (H 만 라이다 자기검출 없음을 실기 확인, M·S·SM·EDU 는 미검증).
   SM·EDU 는 같은 차체(메시 x -0.350~0.142, y ±0.230)라 footprint·정지 다각형이 같다 (2026-12-02, 예전 S 복사값은 뒤 3.2 cm·좌우 1.5 cm 작았다).
   velocity_polygon 의 속도 구간은 빈틈없이 덮는다: 덮지 않는 속도에서는 직전 다각형이 남고 "Velocity is not covered" 경고가 난다. SM 은 뒤 센서가 없어 MPPI `vx_min: 0.0`.
   모든 모델 YAML 에 `docking_server` 섹션이 있어야 한다 (navigation_launch.py 가 늘 띄움. 없으면 Nav2 전체가 활성화되지 않는다. S 는 2026-12-02 에 SM 구성으로 넣음, 도크 기하는 S 실기에서 다시 잰다).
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
9. **MH EKF·라이다 합치기** (2026-11-24 맵핑 품질 분석): `ekf_mh.yaml` 은 H 와 같게 바퀴 x·y 변화량(differential)만 받고 회전은 IMU 자이로가 맡는다(60 Hz).
   예전에는 바퀴 yaw 를 절대값으로 받고 `/odom` 공분산이 0 이라 EKF 가 바퀴 방향을 그대로 따라, 회전 때 미끄럼만큼 지도 바깥 벽이 0.3~0.5 m 어긋나고 이중으로 그려졌다.
   `dual_laser_merger` 는 odom 움직임 보정(`fixed_frame: odom`)을 쓰는데 `tolerance` 가 TF 대기 시간이기도 해서 0.01 이면 늦은 EKF TF 마다 합친 스캔을 버렸다 → 0.1(짝짓기 벌점 표준값).
   **H·MH 모두 `bringup_common.dual_laser_merger_node()` 하나를 쓴다** (2026-12-08). H 는 예제 `demo_laser_merger.launch.py`(뒤 라이다 `laser_2_x_offset` -4 cm, 0.01, 컴포넌트 컨테이너)를
   그대로 띄워, 관제 센서 장착 위치 화면(원본 스캔 + URDF)과 지도(/scan_merge)가 뒤 라이다만 4 cm 달랐다. 장착 보정은 URDF(센서 장착 위치)에만 두고 노드 오프셋은 0 이다 (`test/test_laser_merger.py`).
   바퀴 배율 보정(`~/.config/tetra/wheel_odom_scale.txt`, 관리자 "바퀴 오도메트리 보정")은 MH 에서 아직 하지 않았다.
10. **MH GPIO 컨트롤러는 기본으로 끈다** (`use_gpio_controller` 기본 false, 2026-11-24). 켜면 `tetra_gpio_controller` 가 출력 0~7 의 0→1 을
    리프트 L0·L8, 팬 90°·0°, 틸트 80°·0°, 팔 원점·접기 명령으로 쓰고 출력을 0 으로 되돌린다. 웹의 팬틸트 범위·팔 충돌 검사를 거치지 않으니 켤 때 주의.
11. **MH + RB10 로봇팔** (`use_rb10:=true`): `tetra_bringup/launch/rb10_arm.launch.py` 가 몸체+팔 URDF(`tetra_description` `tetra_mh/tetra_rb10.xacro`)로
   robot_state_publisher·ros2_control·MoveIt(SRDF `params/rb10/tetra_mh_rb10.srdf`)을 띄운다. 이때 MH 브링업은 자기 robot_state_publisher 를 띄우지 않고,
   joint_state_publisher 에는 몸체 URDF 만 넘긴다 (팔 관절을 0 으로 덮어써 TF 가 튀지 않게).
   Jazzy joint_state_publisher 는 파일을 받아도 `/robot_description` 을 늘 구독해 몸체+팔 URDF 로 갈아타므로 그 구독을 쓰지 않는 토픽으로 돌린다
   (안 하면 팔 관절 0 이 실제 값과 번갈아 나가 관제 3D 의 팔이 접혔다 폈다 했다). 예전에는 ~/rainbow test.launch.py 를 include 해 robot_state_publisher 가 둘이었다.
   팔 패키지(rbpodo_*)는 이 레포 밖이라 robot.env `TETRA_EXTRA_ROS_SETUP` 으로 불러온다 (README 3.4).
   Autonics 카메라 장착 위치는 `autonics_camera_mount`(gripper|pantilt|none). 리프트·팬틸트 관절은 값을 내는 드라이버가 없어 joint_state_publisher 가 낸다: `source_list: ['/module_joint_states']` 로 관제 API 가 `/lift_status`·서보 상태로 10 Hz 로 보내는 실제 값을 받고(TetraSingleManagement `module-joint-states.ts`), 받기 전·API 가 없을 때는 0 이다.
12. **RB10 팔 카메라 장애물 (MoveIt octomap)** (2026-11-25): `rb10_arm.launch.py` 의 `use_arm_perception`(기본 true)이 `params/rb10/sensors_3d.yaml` 을
    MoveItConfigsBuilder `.sensors_3d()` 로 move_group 에 넣는다. PointCloudOctomapUpdater 두 개: 몸체 RealSense(늘 켜짐)와 팔 끝 Autonics(`arm_camera`). 팔 카메라는 `topic_tools mux`(`arm_camera_octomap_mux`, 처음 `__none`)의 출력 `/camera/depth/points_octomap` 만 받는다.
    관제 관리자 옵션 `use_arm_camera_obstacles`(기본 0)를 켜면 API 가 `~/select` 로 `/camera/depth/points` 를 고르고, 끄면 `__none` + `/clear_octomap` (재시작 없음, TetraSingleManagement `arm-camera-obstacles.ts`).
    RealSense `/camera1/depth/color/points`(rs_launch `pointcloud.enable:=true` 필요, 비정렬, subsample 16).
    팔 카메라를 기본으로 끈 이유 (실기 2026-11-25): ToF 가 렌즈 가까이에 거짓 점을 낸다. 0.2 m 안이 장애물 점의 58 % 였고, 0.25 m 안을 거르는 PassThrough 를 넣어도
    접은 팔 앞 0.27~0.5 m(아무것도 없음)에 점이 뭉쳐 지도를 비우고 2초 뒤 검사해도 접기 → 홈이 26자세 중 20개 넘게 막혔다. 집은 물건도 늘 장애물로 보여 들고 다니는 동안 팔이 못 움직인다.
    드라이버 ToF 필터(`conf_filter_enable` 등 README 권장값)는 켜 보니 점이 프레임당 1만 개 넘게 늘어 더 나빠졌다. 센서가 좋아지면 관리자 옵션으로 켠다. `octomap_frame: odom`(로봇이 움직여도 장애물이 끌려가지 않음), 해상도 0.05 m, max_range 2 m.
    자기 몸 거르기: 업데이터가 move_group 이 아는 URDF(몸체+팔) 충돌 모양마다 `padding_scale`·`padding_offset`(팔 카메라 0.06, RealSense 0.05 m)만큼 키워 그 안의 점과 그림자를 버린다.
    걸러진 점군은 `/move_group/{arm,body}_camera/filtered_points` 로 RViz 에서 본다. 예전에는 리프트·팬틸트 TF 가 늘 0 이라 실제 높이·각도와 달라 몸통·머리를 자기 몸으로 걸러 내지 못했고, 리프트 3 cm 차이로 팔 접기·홈 길이 막혔다 (2026-11-25). 지금은 11번의 실제 값으로 TF 를 낸다. API 가 내려가 있으면 다시 0 이 될 수 있다.
    octomap 은 planning scene 의 world 에 `<octomap>` 으로 들어가 `/check_state_validity`(관제 API 팔 충돌 검사)가 같이 본다 → API 409 `obstacle`.
    한 번 본 장애물은 나중 점군이 그 칸을 비워 볼 때까지 남는다. move_group `/clear_octomap`(std_srvs/Empty, 관제 로봇팔 창 "장애물 지우기")으로 비운다.
    **플러그인은 `ros-jazzy-moveit-ros-perception` 에 있다** (`moveit_ros_occupancy_map_monitor` 만으로는 없음). 없으면 런치가 경고만 남기고 sensors_3d 를 빼고 띄운다.
    CPU 가 모자라면 `use_arm_perception:=false` 또는 yaml 의 `max_update_rate`·`point_subsample` 을 조정한다.
13. **깊이 카메라 점구름** (2026-11-25):
   - **RealSense** (`/camera1/depth/color/points`, 프레임 `camera1_depth_optical_frame`): MH·H·M·S 브링업 인자 `realsense_pointcloud`(기본 true). rs_launch 인자는 `bringup_common.realsense_pointcloud_arguments`,
     rs_launch 가 받지 않는 decimation 배율은 `params/realsense_pointcloud.yaml`(config_file). 깊이 640x480@15 → decimation 4 = 160x120(최대 19,200 점), 4 m 넘는 깊이 버림.
     **색 (2026-12-07)**: 브링업 인자 `realsense_pointcloud_color`(H·MH 기본 true)면 `pointcloud.stream_filter 2`(컬러 텍스처) + `allow_no_texture_points true` 로
     점마다 `rgb`(FLOAT32 자리에 B·G·R) 필드가 붙는다 (관제 지도 '실제 색' 보기, 옵션 `pointcloud_color_mode`). 컬러 시야 밖 깊이 점도 남겨(색 0) xyz 를 읽는 STVL·RTAB-Map·MoveIt 이 받는 점은 예전과 같다.
     점 하나 12 → 16 바이트(최대 3.5 → 4.6 MB/s, 구독자가 있을 때만). 컬러 스트림은 AprilTag 가 이미 켜 두어 더 켜는 스트림은 없다. 실기에서 CPU·주기를 아직 재지 않았다: 문제면 `realsense_pointcloud_color:=false`(예전 xyz 만).
     시험 `python3 -m pytest tetra_bringup/test/test_realsense_pointcloud.py`.
     decimation 은 발행되는 깊이 영상도 160x120 으로 줄인다. 컬러(AprilTag 도킹)는 그대로. 메시지는 구독자가 있을 때만 만든다.
     **M·S (2026-12-09)**: `bringup_common.realsense_pointcloud_launch_arguments()`·`realsense_camera_actions()` 로 H·MH 와 같은 점구름(같은 토픽·값·색)을 기본으로 낸다. M 은 `use_realsense` 기본도 true 가 됐다(카메라를 뺀 M 은 false).
     **M·S Nav2 장애물에는 넣지 않았다**: `navigation_{m,s}.yaml` STVL 이 원래 토픽을 구독하고 있어서 그대로면 켜는 순간 주행이 바뀐다. STVL 소스를 `/camera1/depth/color/points_nav` 로 바꾸고
     그 구름(0.4 m 안쪽을 뺀 PassThrough)은 브링업 인자 `realsense_nav_cloud`(M·S 전용, 기본 false)일 때만 낸다 → 기본은 예전과 같이 STVL 입력이 없다.
     이유: M·S STVL 값(M 높이 0.03 m·지우는 절두체 0.03 m 부터, S 0.1 m, 둘 다 voxel_min_points 0)은 RealSense 로 시험한 적이 없고, M 카메라는 바닥 0.10 m 에서 1~1.5 m 바닥을 4~7° 로 스치며,
     원래 토픽은 MH 에서 도킹 충돌 검사를 멈췄다(아래). 켜려면 실기에서 바닥 오검출·도킹을 보고 MH 값(높이 0.1, voxel_min_points 2, min_z 0.4)으로 맞춘 뒤 `realsense_nav_cloud:=true`.
     S 3D 브링업(3d_s)도 RealSense 가 나오므로 관제 3D 매핑이 리복스 대신 RealSense 를 고른다 (`mapping-3d.ts pickCloudSensor`). 리복스로 매핑하려면 `realsense_pointcloud:=false`.
     M·S 는 컬러 스트림을 AprilTag 가 쓰지 않지만 rs_launch 기본값으로 이미 켜져 있어 더 켜는 스트림은 없다. M 은 카메라 자체가 새로 켜져 USB 3·CPU 부하(깊이 640x480@15 + 컬러)가 늘어난다 — 실기에서 본다.
     EDU 는 일부러 끔, SM 은 깊이 자체가 꺼짐, 3D 브링업은 MID360 을 쓴다.
   - **MH Nav2** (`navigation_mh.yaml`): 지역·전역 costmap 에 `stvl_layer`(SpatioTemporalVoxelLayer, 관측 realsense_cloud).
     obstacle_layer(2D)에 넣지 않은 이유: 라이다 광선이 같은 칸을 지워 라이다 평면 밖 장애물(낮은 물건, 책상 상판)이 깜박인다.
     높이 0.1~2.0 m(odom 기준, 그 아래는 바닥), 표시 3 m, 지우는 절두체 0.4~3 m(D455 87°x58°), 복셀 5 cm·점 2 개 이상, decay 3 s(시야 안에서는 가속 5 로 약 1 s).
     전역에도 둔 이유: RPP 는 장애물 앞에서 멈추기만 하고 계획기는 전역 costmap 만 보므로, 전역에 없으면 같은 길을 다시 준다.
     collision_monitor 에는 넣지 않았다: 시간 필터가 없어 깊이 잡음 한 번에 급정지하고, 낮은 장애물은 RPP 충돌 검사(1 s 앞)가 costmap 으로 막는다.
     STVL 은 원래 토픽이 아니라 `/camera1/depth/color/points_nav` 를 본다: 브링업의 `realsense_nav_cloud_filter`(pcl_ros PassThrough, `bringup_common.realsense_nav_cloud_node`)가
     광학축 깊이 0.4 m(= 지우는 절두체 min_z) 안쪽 점을 뺀다. 원래 토픽을 보던 11-25 ~ 12-01 에는 도킹 마지막 구간에서 카메라가 충전기에 0.3 m 까지 다가가
     그 거리의 잘못된 깊이가 충전기 앞 빈 바닥에 찍혔고(지우는 절두체 밖이라 3 s 남음), 도킹 제어기 충돌 검사가 도크 자세 0.26 m 앞에서 멈췄다
     (도킹 10번 중 실패 5번 모두 'Collision detected', 그 전 25번은 0번). 관제 지도 3D 점구름·MoveIt 은 원래 토픽을 그대로 본다.
     0.4 m 안쪽 장애물은 그 전에(멀 때) 찍힌 것과 라이다로 본다.
   - **Autonics 팔 카메라** (`/camera/depth/points`, 프레임 `camera_depth_frame`): MH 브링업 인자 `autonics_pointcloud`(기본 true, `use_autonics_rgbd` 일 때만).
     depth_image_proc `point_cloud_xyz_node` 가 `/camera/depth/image_rect_raw`(16UC1 mm)와 옆의 `/camera/depth/camera_info` 를 받는다 (image_transport 규칙이라 camera_info_rect 로 못 바꾼다. fx·cx 차이 0.2 % 안).
     `camera_depth_frame` 은 드라이버가 `camera_link` 아래 광학 프레임으로 static TF 를 낸다. 구독자가 없으면 깊이도 구독하지 않는다. MoveIt 장애물 인식이 쓴다.
     **Nav2 에는 넣지 않는다**: 팔 끝에 달려 팔과 같이 움직이고(팔 TF 지연만큼 점이 흔들림) 로봇 몸체·팔·짐을 장애물로 본다.
14. **태그 staging 직접 주행** (`tag_staging_direct`, 2026-12-01): `params/navigation_{m,mh,edu,sm,h}.yaml` 의 `tetra_charging_dock` 은 태그가 보이면
    staging 까지 Nav2(NavigateToPose, map·AMCL) 대신 플러그인이 odom 으로 직접 몬다 (tetra_util `tetra_docking/src/direct_staging.cpp`).
    이 주행은 도킹 서버의 초기 인식 루프 안에서 돌아서 `initial_perception_timeout` 을 예전 값 + `tag_staging_direct_timeout`(20 s)으로 늘렸다
    (M 35 → 55, 나머지 5 → 25). 그래서 태그가 처음부터 안 보여 Nav2 로 staging 에 간 경우에도 태그 탐색이 예전보다 오래(최대 이 시간) 돈다.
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
16. **3D 매핑 엔진** (2026-12-01, 관제 관리자 설정 → 서비스 `slam_engine_3d`, TetraSingleManagement AGENTS "3D 매핑 엔진"):
    - RTAB-Map(`tetra_rtabmap.launch.py`): 인자 `sensor:=livox|realsense`(기본 livox = 예전 값)로 ICP 복셀·대응 거리, 격자 거리, 바닥 높이를 센서에 맞춘다.
      노드 값은 `launch/rtabmap_settings.py`(순수 함수 `SENSOR_PROFILES`·`core_arguments`·`node_parameters`, 시험 `python3 -m pytest tetra_rtabmap/test`)에 있다.
      RealSense 는 바닥 0.05 m(리복스 값 0.5 m 면 낮은 장애물이 바닥이 된다), 격자 3 m(깊이는 4 m 에서 끊기지만 3 m 밖 바닥 점이 ±0.12 m 로 흩어져 낮은 장애물로 찍혔다. ICP 는 4 m 전부 씀).
      관제는 RealSense 가 나오면 `sensor:=realsense lidar_topic:=/camera1/depth/color/points` 로 띄운다.
      **2026-12-15 "RealSense 3D 맵핑이 지도도 안 보이고 잘 안 그려짐" (M 녹화 44 초 재생, 도메인 77, TF·지도 토픽을 따로 써서 다른 시험과 섞이지 않게)**:
      ① `Mem/LaserScanNormalK` 20 → 0. 20 이면 노드마다 저장 점구름에 법선이 붙어(XYZ+법선, OpenCV type 53) RTAB-Map 0.23 OctoMap(`Grid/3D`+`Grid/RayTracing`)이
      'local occupancy grids are not 3d' 로 지역 격자를 모두 버린다 → `/map` 이 한 번도 안 나오고 `/rtabmap/get_map` 도 0x0 (화면에 지도 없음, 저장 실패). 0 이면 바로 /map·get_map 이 나온다.
      센서와 상관없는 값이라 손으로 쓰는 `tetra_rtabmap_mapping.launch.py`·`tetra_rtabmap_nav2.launch.py` 도 0 으로 바꿨다. 점-면 ICP 법선은 `Icp/PointToPlaneK` 로 맞출 때 계산한다.
      ② 오도메트리를 `/odom` 토픽(바퀴만)이 아니라 TF `odom→base_footprint`(EKF 바퀴+IMU, `odom_frame_id: odom`)로 받는다. 토픽이면 그래프·map→odom 이 바퀴 자세 기준이라
      나머지(Nav2·관제)가 쓰는 EKF TF 와 어긋난다 (재생: 정지 상태에서도 첫 노드가 4 cm 다른 자리, 회전할수록 커짐).
      ③ 영상 구독이 없어 `Reg/Strategy 1`(ICP)·`RGBD/ProximityPathMaxNeighbors 1` 을 적었고(rtabmap 이 어차피 바꾸며 경고), 쓰지 않는 `Vis/*` 를 뺐다.
      정지 녹화라 움직일 때의 ICP 맞춤·루프 품질은 아직 실기로 보지 않았다 (시야 87°·4 m 라 제자리 회전·빈 벽 앞에서 ICP 가 약하다).
      RTAB-Map 0.22 에서 웹 관제는 PointCloud2 를 `subscribe_scan_cloud` 로 받으므로 격자 생성은 `Grid/Sensor: '0'` (laserScanRaw 경로)을 쓴다. `Grid/Sensor: '1'` 은 RGB-D depth/image 경로라 이미지 구독이 없는 현재 구성에서는 비어 있다. 예전 `Grid/FromScan` 은 이 버전에서 유효한 파라미터가 아니며, 기존 DB 노드의 누락된 격자 셀은 설정 변경만으로 복구되지 않는다.
      예전에는 `launch_setup` 이 `db_name` 을 정의하지 않아 런치가 늘 NameError 로 끝났다 (2026-08-28 543b0b5 부터).
      **토픽·서비스 이름**: 이름공간 없이 띄워 토픽은 `/map`·`/info`·`/localization_pose`·`/mapGraph`(루트), 서비스는 `/rtabmap/get_map`·`/rtabmap/publish_map`·`/rtabmap/set_mode_*`(노드 이름 아래)다 (합성 데이터로 확인 2026-12-07).
      **`/map` 은 그래프에 노드가 더해질 때만 나온다** (transient_local). 로봇이 서 있으면 몇 분이고 오지 않는다 (합성 데이터: 움직일 때 약 0.6 Hz, 멈춘 뒤 25 초 동안 0 번, `/info` 는 3.3 Hz).
      그래서 관제는 저장할 때 `/rtabmap/get_map`(nav_msgs/GetMap, 서 있어도 지금 그래프로 만들어 줌)으로 받는다. 2026-12-03 H 에서 '지도가 갱신되지 않고 있습니다' 로 저장이 두 번 막힌 원인.
      맵핑을 시작한 뒤 첫 `/map` 이 오기 전에도 같은 서비스로 첫 지도를 받아 화면에 보낸다 (TetraSingleManagement `services/rtabmap-first-map.ts`).
      **map→odom 은 RTAB-Map 이 낸다.** 2D 주행 런치(AMCL)가 떠 있으면 map→odom 이 둘이 되어 화면에 로봇이 둘 보인다 (2026-12-03 H: 12-02 16:44 에 띄운 2D Nav2 가 3D 매핑 10:42~11:02 내내 떠 있었음).
      관제가 RTAB-Map 을 띄우기 전에 2D Nav2·SLAM 런치를, 2D 로 돌아갈 때 RTAB-Map 을 내린다 (TetraSingleManagement `services/map-odom-sources.ts`). 손으로 띄울 때도 둘을 같이 두지 않는다.
      `point_cloud_assembler` 는 `tetra_rtabmap.launch.py` 에서 뺐다 (2026-12-08): 입력 `/cloud` 를 아무도 내지 않아 쓰는 곳이 없었고, 2026-12-07 14:07 에 abort 로 죽어 apport 창이 키오스크를 가렸다.
      손으로 쓰는 `tetra_rtabmap_mapping.launch.py` 의 assembler 는 그대로다 (거기서는 lidar_topic 을 받아 rtabmap 이 assembled_cloud 를 쓴다).
    - Cartographer 3D(`cartographer_3d_mapping.launch.py` + `config/tetra_realsense_3d.lua`): RealSense 점구름 + `/imu/data`(tracking_frame imu_link) + EKF 오도메트리 + 2D 스캔(H·MH `/scan_merge`).
      RealSense 는 시야 87°·4 m 라 넓은 곳에서 혼자서는 스캔 맞춤이 약해 2D 스캔을 같이 넣었다. `publish_frame_projected_to_2d` 로 map→odom 에 기울기를 싣지 않는다.
      2D `/map` 은 cartographer_occupancy_grid_node 가 아니라 `tetra_grid_mapper`(tetra_util)가 낸다: 3D 서브맵 그림은 점유 복셀만 있어 빈 곳이 '모름'으로 남는다.
      녹화 20 초(정지 상태)로 네 센서를 모두 받고 서브맵을 만드는 것까지 확인했다. 실제 매핑 품질은 실기로 아직 보지 않았다.
    - **Cartographer 2D 상태 불러와 이어 그리기·녹화로 지도 만들기** (2026-12-21, TetraSingleManagement AGENTS "이어서 맵핑"·"녹화로 지도 만들기"):
      `cartographer_mapping.launch.py` 인자 `load_state_filename:=<.pbstream>`(cartographer_node `-load_state_filename -load_frozen_state`: 예전 궤적을 얼려 처음부터 `/map` 에 보임)과
      `initial_pose:=x,y,yaw`(pbstream 좌표). 둘 다 있으면 `scripts/start_trajectory_at_pose.py` 가 `/start_trajectory` 로 새 궤적을 그 자세에서 시작한다(초기 자세는 참조 궤적의 마지막 노드 기준이라 `/trajectory_query` 로 그 자세를 읽어 상대 자세로 바꿈).
      저장은 관제가 `/write_state`(cartographer_ros_msgs/WriteState)로 `.pbstream` 을 쓴다. 도메인 94 합성 녹화로 확인(불러오자마자 예전 지도, 새 궤적이 얼린 지도에 맞춰짐). 실기 아직.
      `scripts/offline_mapping.py --bag <dir> --out <prefix> --scan-topic --odom-topic`: 녹화(mcap)의 토픽 이름을 lua 가 기대하는 이름으로 바꿔 다시 쓰고(`cartographer_offline_node` 는 remap 을 무시함)
      `config/tetra_lds_2d_offline.lua`(tetra_lds_2d + 루프 닫기 후보·탐색 범위·최종 최적화 반복을 늘림)로 돌린 뒤 `cartographer_pbstream_to_ros_map` 로 PGM·YAML 을 만든다. 진행은 stdout 한 줄 JSON(stage·progress·error).
      벽 칸이 20 개 미만이면(서 있기만 한 녹화) 실패로 끝낸다. 관제는 ROS_DOMAIN_ID 211·로컬호스트로 띄운다(오프라인 노드도 /map·/tf 를 냄).
    - LIO-SAM(`tetra_lio_sam`): 리복스 전용. 관제는 리복스 점구름이 있을 때만 고르게 한다.
    - RTAB-Map 위치추정(`mapping:=false`)은 `tetra_3d_navigation.launch.py` 로 Nav2 를 띄우며 `robot_model:=`(관제가 넘김 → robot.env TETRA_ROBOT_MODEL → s)의
      `navigation_<model>.yaml` 을 쓴다 (예전에는 모델과 상관없이 S 값). RViz 는 `rviz:=true` 일 때만. 모델별 `tetra_3d_navigation_{mh,s,sm}.launch.py` 는 지웠다.
    - 3D 브링업(`tetra_3d_bringup[_mh|_s|_sm].launch.py`)은 그 모델의 2D 브링업 + Livox MID-360 이다 (`bringup_common.model_bringup_include`·`livox_mid360_include`).
      예전 복사본은 MH 에 뒤 라이다·merger·herkulex 가, 모두에 web_video_server 가 없었고 SM 은 R270 대신 SICK·Cyglidar 를 띄웠다. 3D 에만 필요한 것은 3D 파일에 더한다.
17. **LIO-SAM 매핑** (`tetra_lio_sam`, 2026-12-01, 16번의 LIO-SAM 엔진): 실제 MID-360 으로 돌려 본 적이 없다. 합성 데이터(방·기둥, 4줄 스캔, IMU, 미끄러지는 odom)로 연결만 확인했다.
    - 흐름: `/livox/lidar` → `livox_cloud_converter` → `/lio_sam/points` → LIO-SAM 4 노드(`tetra_dependency/LIO-SAM`, + `/imu/data`) → `/lio_sam/mapping/odometry`
      → `lio_sam_map_bridge`(`map_odom_bridge`) → TF `map→odom` → `tetra_grid_mapper`(2D 스캔) → `/map`. 인자 `lidar_topic`·`imu_topic`·`scan_topic`(기본 /scan, H·MH 는 /scan_merge)·`use_sim_time`·`robot_model`.
    - 변환기가 필요한 이유: LIO-SAM(sensor livox)은 점마다 `ring`(uint16)·`time`(float32, 스캔 시작부터 초)을 이름으로 찾는데 livox_ros_driver2 는 `line`·`timestamp`(float64 절대 ns)를 낸다.
      그대로 물리면 "ring channel not available" 로 꺼진다. 변환기는 첫 반사(tag 비트 4~5)만, line 0~3 만 남기고 header 를 가장 이른 점 시각으로 맞춘다.
    - 프레임: LIO-SAM 은 `lio_sam_odom→lio_sam_lidar`(IMU 주기)·`→lio_sam_lidar_mapped`(라이다 주기)만 낸다 (로봇 map·odom·base_*·livox_frame 과 겹치지 않음).
      브리지가 `map→odom` = (LIO 라이다 자세 ∘ URDF livox_frame→base_footprint 를 x·y·yaw 로 내린 것) ∘ (같은 시각 odom→base_footprint)⁻¹ 을 20 Hz, 0.1 s 앞당긴 시각으로 내고,
      RViz 용으로 `map→lio_sam_odom` static 을 한 번 낸다. map 원점은 매핑을 시작한 로봇 자리(Cartographer 와 같음). 첫 LIO-SAM 자세 전에는 map→odom 을 내지 않는다
      (가짜를 내면 격자 지도가 바퀴 오도메트리만으로 그려져 실패가 숨는다). 매핑 중 AMCL 을 띄우면 map→odom 이 둘이 된다.
    - 라이다↔IMU 위치: 모델별 `params/extrinsics_{mh,s,sm}.yaml`(URDF imu_link − livox_frame, 회전 없음). `robot_model` 인자 → robot.env `TETRA_ROBOT_MODEL` → mh 순.
      M 몸체 3D 브링업(`tetra_3d_bringup.launch.py`, urdf/tetra.xacro)은 URDF 에 livox_frame 이 없어 브리지가 로봇 자리를 못 구한다 (오류 로그). MH·SM 의 livox_frame 은 실측값이 아니다(S 값 복사, URDF 주석).
    - GTSAM 이 없는 로봇에서는 lio_sam 이 실행 파일 없이 설치되고 이 런치가 "built without GTSAM" 으로 종료 코드 1 을 낸다 (`tetra_dependency` CONTEXT 4번).
    - 실기에서 볼 것: `lidarMinRange` 0.5 m(몸체·MH 리프트 기둥 자기 검출), IMU 잡음값(Allan 분산 아님), MID-360 장착 방향(URDF 는 rpy 0), 4줄 LOAM 특징점이 실내에서 충분한지
      (합성 방에서는 "Not enough features" 경고와 함께 정지 중 첫 2 초에 yaw 가 약 3° 틀어진 채 굳었다. 브리지 출력은 LIO-SAM 자세와 0.3° 안으로 같았다).
18. **센서 장착 위치 조정** (2026-12-01, 관제 관리자 설정 → 센서 장착 위치): `tetra_bringup/launch/sensor_mounts.py` 가 `PERSISTENT_DIR/sensor_mounts.json`(로봇별)의
    관절 origin 을 xacro 결과에 넣는다. `bringup_common.robot_state_publisher_node` 는 그래서 OpaqueFunction 이 되어 런치 시점에 xacro 를 실행하고 URDF 를 문자열로 넘긴다
    (예전 `description_as_string` 인자는 늘 켠 것과 같다). MH + RB10(`rb10_arm.launch.py`)도 MoveIt 설정의 robot_description 에 같은 값을 넣는다.
    저장할 때의 URDF 기본값(`base`)과 지금 URDF 기본값이 다르면 넣지 않고 경고한다. 바꾼 관절 앞에 기본값 주석을 남긴다.
    관제 API 가 실행 중에 같은 규칙으로 robot_state_publisher 의 robot_description 파라미터를 바꾼다 (TetraSingleManagement `sensor-mount-urdf.ts`, 두 구현을 같이 고친다).
    시험: `python3 -m pytest tetra_bringup/test/test_sensor_mounts.py`.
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
      H 작업대 도크 둘은 마커 방식의 마지막 구간도 켠다: `marker_trust_distance` 0.9(가까운 마커는 버리고 전에 본 자세)·`marker_center` true(/scan_merge 양옆 여유로 가운데, 최대 0.10 m) (tetra_util CONTEXT, 2026-12-16). 범퍼 접촉 작업대는 느려서 H `dock_approach_timeout` 을 30 → 60 s 로 늘렸다 (30 s 로는 닿기 8 cm 앞에서 시간 초과).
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
      **외톨이 점 지우기** (2026-12-16, tetra_util CONTEXT `tetra_scan_mask`): 같은 노드가 허공에 한두 점만 뜬 점을 지운다. 기본 켬(파일·기본 파일에 값이 없어도)이라
      런치를 고치지 않고 위 표의 모든 마스크 노드에 들어간다. H·MH·SM·EDU 는 AMCL·도킹 직선까지 모든 소비자가, M·S 는 마스크 뒤 소비자(costmap·작업대 포트·관제 지도)가 받는다.
      laser_filters `LaserScanSpeckleFilter` 를 쓰지 않은 까닭: 모델마다 필터 체인이 없거나(EDU·SM) 다르고, 실행 중 관리자 화면으로 바꾸려면 노드 파라미터 경로가 필요했고,
      그 반경(filter_type 1) 검사는 배열 범위를 확인하기 전에 `ranges[j]` 를 읽는다. 위 표에 없는 뒤 라이다(`/scan2`)에는 들어가지 않는다.
20. **조이스틱 종류** (브링업 인자 `joy_profile`, 기본 `logitech`, 2026-12-09): `tetra_bringup/launch/joystick_launch.py`(bringup_common 이 다시 내보냄)의 `joystick_node()` 가
    `logitech` 이면 예전 그대로 `joy_node`, `dualsense`(PS5)면 `game_controller_node` 를 띄운다. 모델 런치 6개는 바퀴 드라이버 파라미터에 `**joy_profile_parameter()` 로 같은 값을 넘긴다
    (드라이버가 joy 노드보다 먼저 나와도 읽히게 LaunchConfiguration 기본값을 준다). 로봇마다 robot.env `TETRA_LAUNCH_ARGS` 에 `joy_profile:=dualsense` 를 넣고 `start_real_robot.sh restart`.
    DualSense 를 joy_node 로 읽지 않는 이유: SDL 이 hidraw(HIDAPI)로 읽는지 evdev(hid-playstation)로 읽는지에 따라 버튼 번호가 바뀐다(L1 9 ↔ 4). 버튼 해석·데드맨·끊김 감시는
    tetra_driver CONTEXT 15번. 모르는 값이면 로그를 남기고 joy_node 로 띄운다. `auto` 는 두지 않았다 (메시지만으로 두 컨트롤러를 가릴 수 없고, 틀리면 다른 버튼이 데드맨이 된다).
    블루투스 짝짓기는 관제 관리자 설정 → 연결 → 게임 컨트롤러. 브링업이 systemd 사용자 서비스로 떠 로그인 세션 밖이면 `/dev/input/event*` 를 못 읽는다 → `scripts/setup_game_controller_permission.sh`(input 그룹).
    시험 `python3 -m pytest tetra_bringup/test/test_joystick_launch.py`. 도메인 77 에서 `joy_profile:=dualsense` 로 game_controller_node 가 뜨는 것까지 확인했다 (컨트롤러 없이).
21. **턱·낭떠러지 감지** (런치 인자 `drop_detection`, 기본 false = 환경변수 `TETRA_DROP_DETECTION`, 2026-12-09, tetra_util `tetra_drop_detection` README):
    `navigation_launch.py` 가 `launch/drop_detection_setup.py` 의 `resolve_drop_detection` 을 부른다. 허용 모델(`DROP_DETECTION_MODELS`) = **h·mh·s** (앞 RealSense 점구름이 브링업 기본으로 나오고 바닥을 base 약 0.5~0.7 m 부터 본다. S 는 2026-12-09 광선 추적으로 더함).
    켜면 `drop_detector`(`/camera1/depth/color/points` → `/drop_detection/obstacles`, base_footprint 바닥 + 5 cm)를 띄우고 `params/drop_detection/enabled.yaml` 로 collision_monitor `drop_cloud.enabled` 만 켠다.
    `navigation_{h,mh,s}.yaml` 의 local·global `obstacle_layer` 에는 `drop_cloud`(표시만, `min_obstacle_height -0.5`)가 늘 있다: 노드가 없으면 토픽이 조용할 뿐이다. 매 갱신 라이다 광선이 그 칸을 지우고 이 소스의 마지막 구름이 다시 찍는다.
    collision_monitor 소스를 YAML 에서 켜 두지 않는 이유: Jazzy 는 켜진 소스가 source_timeout 동안 조용하면 로봇을 세운다 (도메인 77 단독 collision_monitor 로 확인: 꺼짐·노드 없음 → 통과, 켜짐·노드 없음 → invalid source STOP,
    켜짐·평지 → 통과, 0.9 m 앞 낭떠러지·15 cm 턱 → STOP). 그래서 켜면 RealSense 가 Nav2 정지 조건이 된다 (점구름이 끊기면 섬).
    M(점구름은 기본으로 나오지만 카메라가 0.10 m 로 낮아 바닥을 4~7° 로 스침)·EDU(점구름 꺼짐)·SM(깊이 꺼짐, R270 은 1 채널)은 거부한다. 빌드 전(패키지·enabled.yaml 없음)이면 꺼진 채 뜬다.
    기본 꺼짐: 실제 턱으로 시험하지 않았고, 실기 H 는 충전기 앞이라 바닥 오검출을 확인하지 못했다. 충전기 앞면은 올라가는 턱으로 찍힌다(녹화 재생 base x 0.78 m) → 켠 채 도킹을 실기로 본다.
    시험 `python3 -m pytest tetra_bringup/test/test_drop_detection.py`.
22. **범퍼 접촉 도킹·접점 뒤 범퍼 풀기** (2026-12-10, tetra_util CONTEXT "범퍼 접촉 도킹과 접점 뒤 범퍼 풀기"): `params/navigation_{h,mh,edu,m}.yaml` docking_server.
    - `tetra_charging_dock`: `contact_backoff`(H·MH true, EDU·M false = 실기 확인 전), `contact_backoff_speed` 0.02·`_max` 0.03·`_timeout` 4.0,
      `bumper_as_contact` false(관제가 도킹 위치마다 넣음)·`bumper_contact_window` 0.15·`_overtravel` 0.05·`_hold` 0.1.
    - `tetra_lift_load_dock`·`tetra_lift_unload_dock`: `bumper_topic` "bumper_data"·`bumper_mask`(1, M 은 뒤로 들어가 8)와 같은 bumper_contact_* 값. 예전에는 작업대 도크에 범퍼가 없었다.
    - H·MH `wait_charge_timeout` 5 → 8 s: 범퍼 풀기(최대 4 s)가 waitForCharge 안에서 돈다.
    - S·SM 은 YAML 에 범퍼가 없어(bumper_topic 없음) 범퍼 접촉을 켜는 요청을 플러그인이 거부한다.
