"""턱·낭떠러지 감지 (tetra_util tetra_drop_detection drop_detector) 를 Nav2 와 같이 띄울지 정한다. navigation_launch.py 가 부른다.

런치 인자 drop_detection:=true (기본값은 환경변수 TETRA_DROP_DETECTION, 없으면 false) 이고 모델이 아래 표에 있으면
- drop_detector 노드를 띄우고 (앞 RealSense 점구름 -> /drop_detection/obstacles),
- params/drop_detection/enabled.yaml 로 collision_monitor 의 drop_cloud 소스를 켠다 (모델 YAML 에는 enabled: False 로 들어 있다).
local·global costmap obstacle_layer 의 drop_cloud 소스는 모델 YAML 에 늘 있다: 노드가 없으면 토픽이 조용할 뿐 아무것도 표시하지 않는다.
collision_monitor 소스는 늘 켜 둘 수 없다: 켜진 소스가 source_timeout 동안 조용하면 로봇을 세운다.

표에 넣을 조건: 앞을 보는 깊이 점구름이 브링업에서 늘 나오고, 바닥을 로봇 앞 약 0.8 m 부터 보는 모델 (tetra_drop_detection README 의 모델 표).
  H·MH: 브링업 realsense_pointcloud 기본 true (D455, 바닥에서 약 0.2 m, 수평).
  S (2026-12-09): 브링업 realsense_pointcloud 기본 true (바닥에서 0.234 m, 수평, 가장 가까운 바닥 base 0.51 m). 광선 추적으로
    15 cm 내림 턱 1.70 m·낭떠러지 1.35 m·15 cm 올림 턱 2.5 m 에서 처음 찍혀 정지 다각형 앞 끝(0.87 m)보다 멀다 (tetra_drop_detection README).
  M 은 넣지 않았다: RealSense·점구름은 2026-12-09 부터 기본으로 켜지만 카메라가 바닥에서 0.10 m 라 1~1.5 m 바닥을 4~7° 로 스친다
    (실제 D455 는 이 각도에서 깊이 구멍이 많아 낭떠러지로 오검출될 수 있고, 광선 추적 잡음 시험에서 한 프레임 15 cm 올림 턱을 놓친다).
  EDU(점구름 꺼짐)·SM(깊이 꺼짐, R270 은 1 채널) 도 넣지 않았다.
"""
import os
from typing import Dict, List

from launch.actions import SetLaunchConfiguration
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

DROP_DETECTION_MODELS: Dict[str, Dict[str, str]] = {
    'h': {'cloud': '/camera1/depth/color/points', 'camera_info': '/camera1/depth/camera_info'},
    'mh': {'cloud': '/camera1/depth/color/points', 'camera_info': '/camera1/depth/camera_info'},
    's': {'cloud': '/camera1/depth/color/points', 'camera_info': '/camera1/depth/camera_info'},
}
OBSTACLE_TOPIC = '/drop_detection/obstacles'


def _installed(package: str) -> bool:
    try:
        from ament_index_python.packages import get_package_share_directory
        get_package_share_directory(package)
        return True
    except Exception:  # PackageNotFoundError: 아직 colcon build 전
        return False


def resolve_drop_detection(context, params_dir: str) -> List:
    """drop_params_file 을 정하고, 켤 때만 drop_detector 노드를 돌려준다."""
    requested = LaunchConfiguration('drop_detection').perform(context).strip().lower() in ('true', '1', 'yes', 'on')
    stem = os.path.splitext(os.path.basename(LaunchConfiguration('params_file').perform(context)))[0]
    model = stem[len('navigation_'):] if stem.startswith('navigation_') else ''
    none_file = os.path.join(params_dir, 'algorithms', 'none.yaml')
    enabled_file = os.path.join(params_dir, 'drop_detection', 'enabled.yaml')
    if not requested:
        return [SetLaunchConfiguration('drop_params_file', none_file)]
    if model not in DROP_DETECTION_MODELS:
        print(f'[navigation_launch] drop_detection refused for model "{model}" (no forward depth cloud that sees the floor)')
        return [SetLaunchConfiguration('drop_params_file', none_file)]
    if not os.path.isfile(enabled_file) or not _installed('tetra_drop_detection'):
        # 소스만 받고 빌드하지 않았을 때: 소스를 켜고 노드가 없으면 collision_monitor 가 로봇을 세운다
        print('[navigation_launch] drop_detection: tetra_drop_detection not built yet (colcon build), staying off')
        return [SetLaunchConfiguration('drop_params_file', none_file)]
    topics = DROP_DETECTION_MODELS[model]
    print(f'[navigation_launch] drop_detection on for model "{model}" ({topics["cloud"]} -> {OBSTACLE_TOPIC})')
    detector = Node(
        package='tetra_drop_detection', executable='drop_detector', name='drop_detector', output='screen',
        respawn=True, respawn_delay=2.0,
        parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time'), 'base_frame': 'base_footprint'}],
        remappings=[('cloud', topics['cloud']), ('camera_info', topics['camera_info']), ('obstacles', OBSTACLE_TOPIC)],
    )
    return [SetLaunchConfiguration('drop_params_file', enabled_file), detector]
