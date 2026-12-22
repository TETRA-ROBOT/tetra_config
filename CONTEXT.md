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

## AI 에이전트 주의사항 (주제별 문서)

1~22 번 주의사항은 주제별 문서에 번호 그대로 있다 (2026-12-23 나눔: 예전에는 모두 이 파일에 있어 세션마다 56 KB 를 읽었다).
**그 주제를 고치기 전에 해당 문서를 먼저 읽는다.** "CONTEXT 16번" 같은 참조는 아래 표에서 번호로 찾는다. 새 주의사항은 23 번부터 맞는 문서에 더하고 이 표도 고친다.

| 문서 | 번호 · 주제 |
|---|---|
| [docs/bringup.md](docs/bringup.md) | 1 모델별 브링업 · 7 정지 중 EKF 방향 흐름 (M·H·MH·S·SM) · 9 MH EKF·라이다 합치기 · 10 MH GPIO 컨트롤러는 기본으로 끈다 · 11 MH + RB10 로봇팔 · 12 RB10 팔 카메라 장애물 (MoveIt octomap) · 13 깊이 카메라 점구름 · 18 센서 장착 위치 조정 · 20 조이스틱 종류 · 21 턱·낭떠러지 감지 |
| [docs/navigation.md](docs/navigation.md) | 2 Nav2 수명주기(Lifecycle) · 3 경로 지정 주행 Route Server · 4 구간 비용 필터(PENALTY 구간) · 6 AMCL 과 자동 위치 재추정 · 8 주행 BT 와 복구 동작 · 14 태그 staging 직접 주행 · 15 주행 알고리즘 고르기 |
| [docs/docking.md](docs/docking.md) | 5 도킹 접근 속도 · 19 도크 검출 방식별 설정 · 22 범퍼 접촉 도킹·접점 뒤 범퍼 풀기 |
| [docs/mapping.md](docs/mapping.md) | 16 3D 매핑 엔진 · 17 LIO-SAM 매핑 |
