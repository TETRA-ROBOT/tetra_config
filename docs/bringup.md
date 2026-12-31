# tetra_config — 브링업·센서

> 모델별 브링업 런치, EKF, MH 구성(GPIO·RB10 팔), 깊이 카메라 점구름, 센서 장착 위치, 조이스틱, 턱 감지.
> `CONTEXT.md` 의 "AI 에이전트 주의사항" 을 주제별로 나눈 것이다 (2026-12-23). 번호는 그대로 두어 "16번" 같은 참조가 그대로 통한다.
> 패키지 구성과 다른 번호가 어느 문서에 있는지는 [`../CONTEXT.md`](../CONTEXT.md) 를 본다.

1. **모델별 브링업**:
   - `tetra_bringup_m.launch.py`: 기본 TETRA-M 모델 (2D LiDAR)
   - `tetra_bringup_h.launch.py`: TETRA-H 대형 모델 (듀얼 LiDAR + Realsense)
   - `tetra_bringup_s.launch.py`: TETRA-S 3D 매핑 모델
   - 모델과 상관없이 같은 노드(URDF 발행, joy, rosbridge·rosapi, 위치 발행, EKF, 후면 usb_cam + apriltag)는
     `tetra_bringup/launch/bringup_common.py` 의 함수로 만든다. 모델별 launch 파일에는 차이만 남긴다
     (센서, 직렬 포트 기본값, xacro 폴더·인자, EKF 파일, rosbridge 메시지 크기, 태그 모서리 왜곡 보정 여부).
     공통 블록을 launch 파일에 다시 복사하지 않는다: 한 곳만 고치고 나머지를 빠뜨린 적이 있다 (apriltag undistort_corners).
     launch 폴더의 모듈은 `tetra_serial_ports.py` 처럼 `sys.path` 에 그 폴더를 넣고 import 한다.
7. **정지 중 EKF 방향 흐름 (M·H·MH·S·SM)**: `ekf_{m,h,mh,s,sm}.yaml` 의 imu0 는 `imu/data_gated` 다. 브링업이 띄우는 `imu_standstill_gate`(tetra_util/tetra_imu_gate, `bringup_common.imu_standstill_gate_node`)가
   바퀴가 서 있으면 IMU 회전 속도를 **0 으로 바꿔** 보낸다(막지 않는다: H·MH·S·SM 은 회전을 IMU 에서만 받아, 막으면 EKF 가 마지막 회전 속도 추정을 이어 적분한다).
   바퀴는 서 있는데 몸체가 크게 돌면(짧은 창 평균 2°/s 또는 10 초에 2° 넘음: 밀어 돌림·들어 옮김·바퀴 헛돎) IMU 를 그대로 넘기고 감지 전 회전도 0.5 초 동안 더해 따라잡는다.
   실측: M 2026-11-20 정지 중 -6°/h, H 2026-12-09 충전기 위 남은 자이로 약 -16°/h(IMU 캘리브레이션·정지 중 자동 영점 뒤에도, 잡음 0.3°/s 라 영점을 더 정확히 못 잡음).
   시험 `tetra_util/tetra_imu_gate/test`(1 시간 정지 0.3° 미만, 90° 밀어 돌림 1° 안, 2 시간 잡음에 잘못 넘김 0), 연결 `tetra_bringup/test/test_imu_gate_wiring.py`.
   EDU 는 EKF 가 IMU 를 쓰지 않는다(바퀴 방향만).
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
     S 3D 브링업(3d_s)도 RealSense 가 나온다. 관제 RTAB-Map 3D 매핑은 리복스가 있으면 리복스를 고른다 (2026-12-21, `mapping-3d.ts describeMapping3dEngine`. 예전에는 RealSense 를 골랐다). Cartographer 3D 는 여전히 RealSense 를 먼저 쓴다.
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
18. **센서 장착 위치 조정** (2026-12-01, 관제 관리자 설정 → 센서 장착 위치): `tetra_bringup/launch/sensor_mounts.py` 가 `PERSISTENT_DIR/sensor_mounts.json`(로봇별)의
    관절 origin 을 xacro 결과에 넣는다. `bringup_common.robot_state_publisher_node` 는 그래서 OpaqueFunction 이 되어 런치 시점에 xacro 를 실행하고 URDF 를 문자열로 넘긴다
    (예전 `description_as_string` 인자는 늘 켠 것과 같다). MH + RB10(`rb10_arm.launch.py`)도 MoveIt 설정의 robot_description 에 같은 값을 넣는다.
    저장할 때의 URDF 기본값(`base`)과 지금 URDF 기본값이 다르면 넣지 않고 경고한다. 바꾼 관절 앞에 기본값 주석을 남긴다.
    관제 API 가 실행 중에 같은 규칙으로 robot_state_publisher 의 robot_description 파라미터를 바꾼다 (TetraSingleManagement `sensor-mount-urdf.ts`, 두 구현을 같이 고친다).
    시험: `python3 -m pytest tetra_bringup/test/test_sensor_mounts.py`.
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
