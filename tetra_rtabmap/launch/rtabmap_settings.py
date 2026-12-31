"""tetra_rtabmap.launch.py 의 rtabmap 노드 파라미터 (순수 함수, 시험: test/test_rtabmap_settings.py).

런치 파일에서 떼어 둔 이유: 값 하나가 지도 전체를 비우는 일이 있었다 (아래 Mem/LaserScanNormalK). 시험으로 묶어 둔다.
"""

# 센서마다 다른 값. 네 값(Icp/VoxelSize·Icp/MaxCorrespondenceDistance·Grid/RangeMax·Grid/MaxGroundHeight)은 모든 프로필에 있고,
# 'arguments'·'parameters' 는 아래 core_arguments·node_parameters 의 공통값을 그 센서에서만 덮어쓴다 (없으면 공통값 그대로).
#
# livox (MID-360, S 실기 2026-12-21 창고 15x13 m 녹화 581 s·바퀴 40.8 m, 충전기 출발·도킹 종료, 같은 녹화 재생으로 비교):
# 예전 값은 갱신 한 번에 평균 2.6 s(10 Hz 요구, 3D 격자 레이트레이싱이 대부분)·CPU 112 %·1.9 GB 였고 루프·근접 검출이 0 번이라
# 경로가 오도메트리를 그대로 따라 도킹 자리가 1.34 m·-18° 어긋났다. 아래 값으로 근접 루프 28 번, 도킹 자리 0.015 m·-0.2°
# (SLAM Toolbox 2D 0.025 m·-0.5°), 갱신 평균 0.37 s·CPU 50 %·0.43 GB.
#
# realsense: 전방 D455 점구름(/camera1/depth/color/points). 4 m 에서 끊고(브링업 clip_distance) 시야가 87° 라
# ICP 복셀·대응 거리를 줄인다. 바닥 높이 0.5 m(예전 리복스 값)면 낮은 장애물이 바닥이 되어 0.05 m 로 둔다.
# 카메라는 모든 모델에서 바닥 0.10~0.13 m 에 수평이다(URDF). M 실측(2026-12-15): 바닥 점 높이 2 m 까지 ±0.02 m, 3~4 m 는 ±0.12 m 로 흩어진다.
# 그래서 격자는 3 m 까지만 쓴다: 4 m 면 정지 한 장면에서도 3 m 밖 바닥 잡음이 0.05 m 칸 25~64 개의 '낮은 장애물'로 찍혔다 (녹화 재생, 0.05 m 기준).
# ICP 는 Grid/RangeMax 와 상관없이 점구름 전체(4 m)를 쓴다
SENSOR_PROFILES = {
    'livox': {
        'Icp/VoxelSize': '0.1',
        'Icp/MaxCorrespondenceDistance': '0.5',
        'Grid/RangeMax': '10.0',
        # 바닥은 높이가 아니라 면 방향(Grid/NormalsSegmentation)으로 가린다: S 의 MID-360 은 URDF 보다 조금 기울어
        # 먼 바닥 점이 -0.4~+0.25 m 로 떠, 높이로 자르면 바닥이 장애물로 찍혔다
        'Grid/MaxGroundHeight': '0.0',
        'arguments': {
            # 갱신 한 번이 1 s 안에 끝나야 밀리지 않는다
            'Rtabmap/DetectionRate': '1.0',
            # 저장할 때 한 번 줄여 두면 ICP·근접 검출이 가볍다
            'Mem/LaserScanVoxelSize': '0.1',
            # 연속한 노드끼리 ICP 로 오도메트리를 다듬는다 (기본 꺼짐)
            'RGBD/NeighborLinkRefining': 'true',
            # 루프 후보 반경 1 m → 5 m, 그래프 깊이 제한 없음: 오도메트리가 1.3 m 어긋나 출발점이 후보에 들지 못했다
            'RGBD/ProximityBySpace': 'true',
            'RGBD/LocalRadius': '5.0',
            'RGBD/ProximityMaxGraphDepth': '0',
            # 루프에서 받아들이는 보정 크기 (0.5 m 면 1.3 m 어긋난 루프를 버린다)
            'Icp/MaxTranslation': '2.0',
            'Icp/MaxRotation': '0.78',
        },
        'parameters': {
            # 3D 격자(OctoMap 레이트레이싱)가 처리 시간 대부분이었다. 장애물 높이 구간을 바닥에 투영한 2D 격자로 만든다
            'Grid/3D': 'false',
            # 로봇 위로 여유를 둔 높이. 그 위(천장 보·덕트 1.5~2.0 m, 천장 2.3~2.6 m)는 지나갈 수 있다. 2.0 이면 보가 방을 가로지르는 띠로 찍혔다
            'Grid/MaxObstacleHeight': '1.0',
            'Grid/NormalsSegmentation': 'true',
            'Grid/MaxGroundAngle': '30',
            # 녹화 재생으로 확인한 값 (true 로는 아직 재 보지 않았다)
            'Mem/ReduceGraph': 'false',
        },
    },
    'realsense': {
        'Icp/VoxelSize': '0.05',
        'Icp/MaxCorrespondenceDistance': '0.15',
        'Grid/RangeMax': '3.0',
        'Grid/MaxGroundHeight': '0.05',
    },
}


def sensor_profile(sensor: str) -> dict:
    """@returns 센서 이름의 값 묶음. 모르는 센서면 RuntimeError (런치가 이유를 적고 끝난다)"""
    if sensor not in SENSOR_PROFILES:
        raise RuntimeError(f"unknown sensor '{sensor}' (livox | realsense)")
    return SENSOR_PROFILES[sensor]


def core_arguments(profile: dict) -> list:
    """rtabmap 명령줄 인자로 넘기는 RTAB-Map 값 (이름, 값 순서로 이어 붙인 목록).

    Mem/LaserScanNormalK 는 0 이다. 20 이면 노드마다 저장하는 점구름에 법선이 붙고(XYZ+법선 7 채널),
    RTAB-Map 0.23 의 OctoMap(Grid/3D + Grid/RayTracing)이 그 지역 격자를 "3D 가 아니다" 로 버려 /map 이 한 번도 나오지 않고
    /rtabmap/get_map 도 0x0 지도를 줬다 (2026-12-15 M 녹화 재생: 'Grid map is empty!'). 관제 화면에 지도가 안 보이고 저장도 실패한 원인.
    ICP 점-면 맞춤에 필요한 법선은 Icp/PointToPlaneK 로 맞출 때 계산한다.
    """
    arguments = [
        'Mem/NotLinkedNodesKept', 'false',
        'Mem/STMSize', '30',
        'Mem/LaserScanNormalK', '0',
        'Optimizer/Strategy', '1',  # 1: g2o / 2: GTSAM
        # 영상을 받지 않아 시각 단어 루프 검출이 없다. 맞춤·근접 루프는 점구름 ICP 로 한다 (rtabmap 이 어차피 바꾸며 경고하던 값을 적어 둔다)
        'Reg/Strategy', '1',
        'RGBD/ProximityPathMaxNeighbors', '1',
        'Icp/VoxelSize', profile['Icp/VoxelSize'],
        'Icp/PointToPlaneK', '20',
        'Icp/PointToPlaneRadius', '0',
        'Icp/PointToPlane', 'true',
        'Icp/Iterations', '10',
        'Icp/Epsilon', '0.001',
        'Icp/MaxTranslation', '0.5',
        'Icp/MaxRotation', '0.5',
        'Icp/MaxCorrespondenceDistance', profile['Icp/MaxCorrespondenceDistance'],
        'Icp/Strategy', '1',
        'Icp/OutlierRatio', '0.7',
        'Icp/CorrespondenceRatio', '0.2',
        'Rtabmap/DetectionRate', '10.0',
    ]
    return _override_arguments(arguments, profile.get('arguments', {}))


def _override_arguments(arguments: list, overrides: dict) -> list:
    """(이름, 값) 목록에서 overrides 에 있는 이름은 값을 바꾸고, 없는 이름은 끝에 붙인다 (같은 이름이 두 번 나오지 않게)"""
    merged = dict(zip(arguments[0::2], arguments[1::2]))
    merged.update(overrides)
    return [item for pair in merged.items() for item in pair]


def node_parameters(profile: dict, mapping: bool, db_path: str, use_sim_time: bool) -> dict:
    """rtabmap 노드 ROS 파라미터.

    odom_frame_id 'odom': 오도메트리를 /odom 토픽이 아니라 TF(odom→base_footprint)로 받는다.
    /odom 은 바퀴만의 값이고 TF 는 EKF(바퀴+IMU)가 낸다 (모든 모델 ekf_<model>.yaml publish_tf true).
    토픽을 받으면 RTAB-Map 은 바퀴 자세로 그래프를 그리고 map→odom 을 그 기준으로 내는데, 나머지(Nav2·관제 화면)는 EKF TF 를 써
    회전할수록 지도와 로봇이 어긋났다 (M 실측: 정지 상태에서도 /odom 과 EKF 가 4 cm 다름, 회전은 IMU 쪽이 정확).
    """
    parameters = {
        'frame_id': 'base_footprint',
        'odom_frame_id': 'odom',
        'subscribe_depth': False,
        'subscribe_rgb': False,
        'subscribe_scan': False,
        'subscribe_scan_cloud': True,
        'approx_sync': True,
        'wait_for_transform': 0.2,
        'use_sim_time': use_sim_time,
        'Mem/IncrementalMemory': 'true' if mapping else 'false',
        'Mem/InitWMWithAllNodes': 'false' if mapping else 'true',
        'Mem/BinDataKept': 'false',
        'Mem/ReduceGraph': 'true',
        # 0 = 받은 점구름(scan_cloud)으로 격자를 만든다. 1 은 깊이 영상 경로라 영상 구독이 없는 이 구성에서는 비어 있다
        'Grid/Sensor': '0',
        'Grid/RayTracing': 'true',
        'Grid/3D': 'true',
        'Grid/RangeMax': profile['Grid/RangeMax'],
        'Grid/MaxObstacleHeight': '2.0',
        'Grid/MaxGroundHeight': profile['Grid/MaxGroundHeight'],
        'Grid/NormalsSegmentation': 'false',
        'Grid/CellSize': '0.05',
        'database_path': db_path,
        'Optimizer/Strategy': '1',
        'Reg/Force3DoF': 'true',  # 바닥 주행 로봇: x, y, yaw 만
    }
    parameters.update(profile.get('parameters', {}))
    return parameters
