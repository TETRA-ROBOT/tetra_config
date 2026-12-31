# tetra_config — 3D 매핑

> 3D 매핑 엔진(RTAB-Map·Cartographer 3D·LIO-SAM)과 LIO-SAM 런치.
> `CONTEXT.md` 의 "AI 에이전트 주의사항" 을 주제별로 나눈 것이다 (2026-12-23). 번호는 그대로 두어 "16번" 같은 참조가 그대로 통한다.
> 패키지 구성과 다른 번호가 어느 문서에 있는지는 [`../CONTEXT.md`](../CONTEXT.md) 를 본다.

16. **3D 매핑 엔진** (2026-12-01, 관제 관리자 설정 → 서비스 `slam_engine_3d`, TetraSingleManagement AGENTS "3D 매핑 엔진"):
    - RTAB-Map(`tetra_rtabmap.launch.py`): 인자 `sensor:=livox|realsense`(기본 livox = 예전 값)로 ICP 복셀·대응 거리, 격자 거리, 바닥 높이를 센서에 맞춘다.
      노드 값은 `launch/rtabmap_settings.py`(순수 함수 `SENSOR_PROFILES`·`core_arguments`·`node_parameters`, 시험 `python3 -m pytest tetra_rtabmap/test`)에 있다.
      RealSense 는 바닥 0.05 m(리복스 값 0.5 m 면 낮은 장애물이 바닥이 된다), 격자 3 m(깊이는 4 m 에서 끊기지만 3 m 밖 바닥 점이 ±0.12 m 로 흩어져 낮은 장애물로 찍혔다. ICP 는 4 m 전부 씀).
      관제는 리복스가 나오면 `sensor:=livox`, 리복스 없이 RealSense 만 나오면 `sensor:=realsense lidar_topic:=/camera1/depth/color/points` 로 띄운다.
      **리복스 값 (2026-12-21 S 창고 15x13 m 녹화 재생, 바퀴 40.8 m, 충전기 출발·도킹 종료)**: 예전 값(10 Hz·3D 격자·LocalRadius 1 m·Icp/MaxTranslation 0.5)은 갱신 평균 2.6 s·CPU 112 %·1.9 GB,
      루프·근접 검출 0 번이라 도킹 자리가 1.34 m·-18° 어긋났다. 리복스 프로필이 공통값을 덮어써(`arguments`·`parameters`) 1 Hz·2D 격자(장애물 높이 1.0 m, 바닥은 법선 분할)·근접 검출 반경 5 m·
      NeighborLinkRefining·Icp/MaxTranslation 2 m 를 쓴다 → 근접 루프 28 번, 도킹 자리 0.015 m·-0.2°, 갱신 0.37 s·CPU 50 %·0.43 GB. 높이 1.0 m 는 천장 보·덕트(1.5~2.0 m)가 지도에 띠로 찍혀서,
      법선 분할은 S 의 MID-360 이 조금 기울어 먼 바닥이 -0.4~+0.25 m 로 떠서다. 재생은 바퀴 `/odom` 토픽 기준이었다(지금 런치는 EKF TF). 실기 웹 관제 매핑·위치 추정은 아직이다.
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
      **`use_sick:=true`** (2026-12-22, 관제 옵션 `rtabmap_use_sick`, `sensor:=livox` 일 때만, `sick_scan_topic` 기본 `/scan_filtered`): `sick_fusion_nodes()` 가 tetra_util `tetra_sick_fusion` 을 붙인다.
      rtabmap 입력은 리복스 + SICK 점(`/livox_sick/points`, cloud_merge), rtabmap 의 `map`·`/rtabmap/get_map` 은 `/rtabmap/grid_livox`·`/rtabmap/get_map_livox` 로 바꾸고
      `grid_merge` 가 그 격자와 SICK 격자(매핑: `tetra_grid_mapper` → `/sick_grid`, 위치 추정: 저장한 `<db_name>.yaml`)를 칸마다 합쳐 예전 이름으로 낸다.
      까닭: SICK 점을 rtabmap 구름에 넣기만 해서는 격자가 거의 그대로였다(rtabmap 격자 광선이 지움). 오프라인 재생(S 창고 녹화, Cartographer 지도 기준):
      SICK 벽을 잡은 비율 리복스만 42 % → 합침 74 %, SICK 벽이 빈칸으로 그려진 비율 41 % → 15 %, 출발·도착 차이 0.9 cm, CPU 비슷.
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
