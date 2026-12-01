"""웹 관제가 3D 매핑 엔진 = LIO-SAM 으로 매핑할 때 띄우는 런치 (Livox MID-360 이 달린 3D 브링업 전용).

흐름: /livox/lidar ─ livox_cloud_converter ─> /lio_sam/points ─> LIO-SAM 4 노드 (+ /imu/data)
      ─> /lio_sam/mapping/odometry ─ lio_sam_map_bridge ─> TF map→odom ─> tetra_grid_mapper(2D 스캔) ─> /map
LIO-SAM 은 자기 이름의 프레임(lio_sam_odom, lio_sam_lidar)에만 TF 를 내고, 로봇 map→odom 은 bridge 가 낸다.
그래서 관제 로봇 위치·지도 저장·저장한 지도로 하는 AMCL 2D 주행이 2D 매핑 때와 같다.
매핑 중에는 AMCL(Nav2)을 띄우지 않는다: 둘 다 map→odom 을 낸다.
cartographer_3d_mapping.launch.py 와 같이 RViz·고정 map→odom TF 를 띄우지 않는다 (LIO-SAM 원본 run.launch.py 는 둘 다 띄운다).
"""
import os
from typing import List, Optional, Tuple

from ament_index_python.packages import PackageNotFoundError, get_package_prefix, get_package_share_directory
from launch import LaunchContext, LaunchDescription
from launch.action import Action
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

LIO_SAM_EXECUTABLES = (
    'lio_sam_imuPreintegration',
    'lio_sam_imageProjection',
    'lio_sam_featureExtraction',
    'lio_sam_mapOptimization',
)
# 변환기 출력. lio_sam_mid360.yaml pointCloudTopic 과 같다
LIO_SAM_POINTS_TOPIC = '/lio_sam/points'
# extrinsics_<model>.yaml 이 있는 모델 (URDF 에 livox_frame 이 있는 3D 브링업)
MODELS_WITH_EXTRINSICS = ('mh', 's', 'sm')
DEFAULT_MODEL = 'mh'


def _require_lio_sam_built() -> None:
    """lio_sam 실행 파일이 없으면 이유를 적고 런치를 실패시킨다.

    lio_sam 은 GTSAM 이 없는 로봇에서 빌드를 건너뛴다 (tetra_dependency/LIO-SAM CMakeLists.txt). 그대로 띄우면
    'executable not found' 만 남아 관제에서 원인을 알 수 없다.

    @throws RuntimeError lio_sam 이 없거나 GTSAM 없이 빌드된 경우
    """
    try:
        executable_dir = os.path.join(get_package_prefix('lio_sam'), 'lib', 'lio_sam')
    except PackageNotFoundError as error:
        raise RuntimeError('LIO-SAM (package lio_sam) is not built in this workspace') from error
    missing = [name for name in LIO_SAM_EXECUTABLES if not os.path.isfile(os.path.join(executable_dir, name))]
    if missing:
        raise RuntimeError(
            'LIO-SAM was built without GTSAM on this robot, so it cannot run. '
            'Install it (sudo apt install ros-jazzy-gtsam) and rebuild lio_sam.')


def _resolve_robot_model(requested_model: str) -> str:
    """런치 인자 → robot.env 의 TETRA_ROBOT_MODEL → MH 순으로 모델을 정하고 '3d_' 를 뗀다.

    @param requested_model robot_model 런치 인자 값 (비어 있을 수 있음)
    @returns 소문자 모델 이름 (예: 'mh')
    """
    model = requested_model or os.environ.get('TETRA_ROBOT_MODEL', '') or DEFAULT_MODEL
    model = model.strip().lower()
    return model[len('3d_'):] if model.startswith('3d_') else model


def _extrinsics_file(share_dir: str, robot_model: str) -> Tuple[str, Optional[str]]:
    """모델의 라이다↔IMU 위치 파일과, 없어서 MH 값을 쓸 때의 경고를 돌려준다.

    @param share_dir tetra_lio_sam share 경로
    @param robot_model _resolve_robot_model 결과
    @returns (yaml 경로, 경고 문구 또는 None)
    """
    if robot_model in MODELS_WITH_EXTRINSICS:
        return os.path.join(share_dir, 'params', f'extrinsics_{robot_model}.yaml'), None
    warning = (
        f'LIO-SAM: no lidar/IMU extrinsics for robot model "{robot_model}" - using the MH values. '
        'If this robot has no livox_frame in its URDF, the map bridge cannot place the robot either.')
    return os.path.join(share_dir, 'params', f'extrinsics_{DEFAULT_MODEL}.yaml'), warning


def _lio_sam_nodes(param_files: List[str], imu_topic: str, use_sim_time: bool) -> List[Node]:
    """LIO-SAM 실행 파일 4개.

    name 을 주지 않는다: imuPreintegration 한 프로세스에 노드가 둘(lio_sam_imu_preintegration, lio_sam_transformFusion)이라
    이름을 덮으면 같은 이름 노드가 둘 생긴다.
    """
    overrides = {'pointCloudTopic': LIO_SAM_POINTS_TOPIC, 'imuTopic': imu_topic, 'use_sim_time': use_sim_time}
    return [
        Node(package='lio_sam', executable=executable, output='screen', parameters=[*param_files, overrides])
        for executable in LIO_SAM_EXECUTABLES
    ]


def _launch_setup(context: LaunchContext) -> List[Action]:
    _require_lio_sam_built()
    share_dir = get_package_share_directory('tetra_lio_sam')
    use_sim_time = context.perform_substitution(LaunchConfiguration('use_sim_time')).lower() == 'true'
    imu_topic = context.perform_substitution(LaunchConfiguration('imu_topic'))
    robot_model = _resolve_robot_model(context.perform_substitution(LaunchConfiguration('robot_model')))
    extrinsics_file, extrinsics_warning = _extrinsics_file(share_dir, robot_model)
    param_files = [os.path.join(share_dir, 'params', 'lio_sam_mid360.yaml'), extrinsics_file]

    actions: List[Action] = [LogInfo(msg=f'LIO-SAM mapping: robot model {robot_model}, {extrinsics_file}')]
    if extrinsics_warning:
        actions.append(LogInfo(msg=extrinsics_warning))
    actions.append(Node(
        package='tetra_lio_sam',
        executable='livox_cloud_converter',
        name='livox_cloud_converter',
        output='screen',
        parameters=[{
            'input_topic': LaunchConfiguration('lidar_topic'),
            'output_topic': LIO_SAM_POINTS_TOPIC,
            'use_sim_time': use_sim_time,
        }],
    ))
    actions.extend(_lio_sam_nodes(param_files, imu_topic, use_sim_time))
    actions.append(Node(
        package='tetra_lio_sam',
        executable='map_odom_bridge',
        name='lio_sam_map_bridge',
        output='screen',
        parameters=[{
            'map_frame': 'map',
            'odom_frame': 'odom',
            'base_frame': 'base_footprint',
            # livox_ros_driver2 MID360_launch.py frame_id = URDF livox_frame
            'lidar_frame': 'livox_frame',
            'use_sim_time': use_sim_time,
        }],
    ))
    actions.append(Node(
        package='tetra_grid_mapper',
        executable='grid_mapper_node',
        name='grid_mapper',
        output='screen',
        parameters=[{
            'scan_topic': LaunchConfiguration('scan_topic'),
            'map_frame': 'map',
            'base_frame': 'base_footprint',
            'use_sim_time': use_sim_time,
        }],
    ))
    return actions


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription([
        DeclareLaunchArgument(
            'lidar_topic', default_value='/livox/lidar',
            description='livox_ros_driver2 PointCloud2 (xfer_format 0: x,y,z,intensity,tag,line,timestamp)'),
        DeclareLaunchArgument('imu_topic', default_value='/imu/data', description='9축 IMU (자세 포함, iAHRS)'),
        DeclareLaunchArgument(
            'scan_topic', default_value='/scan',
            description='격자 지도에 쌓을 2D 스캔 (H·MH /scan_merge, 그 밖 /scan)'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument(
            'robot_model', default_value='',
            description='라이다↔IMU 위치를 고를 모델 (mh, s, sm 또는 3d_mh 등). 비우면 robot.env TETRA_ROBOT_MODEL, 그것도 없으면 mh'),
        OpaqueFunction(function=_launch_setup),
    ])
