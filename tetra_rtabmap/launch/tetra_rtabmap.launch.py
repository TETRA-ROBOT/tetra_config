from launch import LaunchDescription
from ament_index_python.packages import get_package_share_directory
from launch.actions import DeclareLaunchArgument, ExecuteProcess, LogInfo, OpaqueFunction, TimerAction, IncludeLaunchDescription
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch.launch_description_sources import PythonLaunchDescriptionSource

import os

# 위치추정이 띄우는 Nav2 의 기본 파라미터 (모델 YAML 이 없을 때). 3D 브링업("3d" 모델)은 S 몸체다
FALLBACK_NAV_MODEL = 's'


def publish_map_once() -> ExecuteProcess:
    """위치추정 시작 뒤 저장된 지도를 한 번 /map 으로 낸다.

    예전에는 런치 프로세스 안에서 rclpy 를 init 하고 최대 20 초 막히는 서비스 호출을 했다 (그동안 런치가 다른 일을 못 했다).
    """
    return ExecuteProcess(
        cmd=['ros2', 'service', 'call', '/rtabmap/publish_map', 'rtabmap_msgs/srv/PublishMap',
             '{global_map: true, optimized: false, graph_only: false}'],
        output='screen',
    )


def nav_params_for(robot_model: str) -> tuple:
    """위치추정 Nav2 가 쓸 navigation_<model>.yaml.

    예전에는 모델과 상관없이 navigation_s.yaml 이라 H·MH 에서 라이다 토픽·footprint 가 맞지 않았다.
    robot_model 인자 → robot.env TETRA_ROBOT_MODEL → S 순 (tetra_lio_sam 과 같은 규칙)
    """
    model = (robot_model or os.environ.get('TETRA_ROBOT_MODEL', '') or FALLBACK_NAV_MODEL).strip().lower()
    params_dir = os.path.join(get_package_share_directory('tetra_navigation2'), 'params')
    params_file = os.path.join(params_dir, f'navigation_{model}.yaml')
    if os.path.isfile(params_file):
        return params_file, None
    fallback = os.path.join(params_dir, f'navigation_{FALLBACK_NAV_MODEL}.yaml')
    return fallback, f'navigation_{model}.yaml 이 없어 navigation_{FALLBACK_NAV_MODEL}.yaml 로 주행을 띄웁니다'


# 센서마다 다른 값. livox 는 예전 값 그대로다 (3D 브링업 MID360).
# realsense: H·MH 전방 D455 점구름(/camera1/depth/color/points). 4 m 에서 끊고(브링업 clip_distance) 시야가 87° 라
# ICP 복셀·대응 거리를 줄이고 격자 거리를 4 m 로 둔다. 바닥 높이 0.5 m(리복스 값)면 낮은 장애물이 바닥이 되어 0.05 m 로 둔다
SENSOR_PROFILES = {
    'livox': {
        'Icp/VoxelSize': '0.15',
        'Icp/MaxCorrespondenceDistance': '1',
        'Grid/RangeMax': '15.0',
        'Grid/MaxGroundHeight': '0.5',
    },
    'realsense': {
        'Icp/VoxelSize': '0.05',
        'Icp/MaxCorrespondenceDistance': '0.15',
        'Grid/RangeMax': '4.0',
        'Grid/MaxGroundHeight': '0.05',
    },
}


def launch_setup(context, *args, **kwargs):
    use_sim_time_str = LaunchConfiguration('use_sim_time').perform(context).lower()
    use_sim_time = (use_sim_time_str == 'true')
    lidar_topic = LaunchConfiguration('lidar_topic').perform(context)
    sensor = LaunchConfiguration('sensor').perform(context)
    if sensor not in SENSOR_PROFILES:
        raise RuntimeError(f"unknown sensor '{sensor}' (livox | realsense)")
    profile = SENSOR_PROFILES[sensor]
    mapping = LaunchConfiguration('mapping').perform(context).lower()
    # 예전에는 이 줄이 없어 런치가 늘 NameError 로 끝났다 (웹 관제 3D 매핑·위치 추정이 뜨지 않음)
    db_name = LaunchConfiguration('db_name').perform(context)
    persistent_maps_dir = os.environ.get('TETRA_MAPS_DIR', '/home/tetra/tetra_integration/persistent/maps')
    os.makedirs(persistent_maps_dir, exist_ok=True)
    db_path = os.path.join(persistent_maps_dir, f'{db_name}.db')
    if mapping == 'false' and not os.path.isfile(db_path):
        legacy_path = f'/home/tetra/.ros/{db_name}.db'
        if os.path.isfile(legacy_path):
            db_path = legacy_path

    incremental_memory = 'true' if mapping == 'true' else 'false'
    initwmwithallnodes = 'false' if mapping == 'true' else 'true'

    if mapping == 'true':
        rviz_config_file = 'rtabmap_mapping.rviz'
    else:
        rviz_config_file = 'tetra_3d_navigation2.rviz'

    rviz_config_dir = os.path.join(
        get_package_share_directory('tetra_rtabmap'),
        'rviz',
        rviz_config_file
    )

    rtabmap_arguments = ['--udb', db_path]

    if mapping == 'false':
        if not os.path.isfile(db_path):
            raise RuntimeError(f"Map file not found at {db_path}")

    rtabmap_arguments.extend([
        'Mem/NotLinkedNodesKept', 'false',
        'Mem/STMSize', '30',
        'Mem/LaserScanNormalK', '20',
        'Optimizer/Strategy','1', # 1: g2o / 2: GTSAM 
        'Icp/VoxelSize', profile['Icp/VoxelSize'],
        'Icp/PointToPlaneK', '20',
        'Icp/PointToPlaneRadius', '0',
        'Icp/PointToPlane', 'true',
        'Icp/Iterations', '10',
        'Icp/Epsilon', '0.001',
        'Icp/MaxTranslation', '0.5', #3.0
        'Icp/MaxRotation', '0.5', #0.78
        'Icp/MaxCorrespondenceDistance', profile['Icp/MaxCorrespondenceDistance'],
        'Icp/Strategy', '1',
        'Icp/OutlierRatio', '0.7',
        'Icp/CorrespondenceRatio', '0.2',
        'Rtabmap/DetectionRate', '10.0',
        'Vis/MaxFeatures', '0', #add...not used 3D images..
        'Vis/MinInliers', '0', #add...not used 3D images..
    ])

    rtabmap_util = Node(
        package='rtabmap_util',
        executable='point_cloud_assembler',
        output='screen',
        parameters=[{
            'max_clouds': 20,
            'assembling_time': 0.1,
            'fixed_frame_id': 'map',
            'use_sim_time': use_sim_time,
        }]
    )

    rtabmap_slam = Node(
        package='rtabmap_slam',
        executable='rtabmap',
        output='screen',
        parameters=[{
            'frame_id': 'base_footprint',
            'subscribe_depth': False,
            'subscribe_rgb': False,
            'subscribe_scan': False,
            'subscribe_scan_cloud': True,
            'approx_sync': True,
            'wait_for_transform': 0.2,
            'use_sim_time': use_sim_time,
            'Mem/IncrementalMemory': incremental_memory,
            'Mem/InitWMWithAllNodes': initwmwithallnodes,
            'Mem/BinDataKept': 'false', # add... default: false
            'Mem/ReduceGraph': 'true', # add... default: false
            'Grid/FromScan': 'true',
            'Grid/RayTracing': 'true',
            'Grid/3D': 'true',
            'Grid/RangeMax': profile['Grid/RangeMax'],
            'Grid/MaxObstacleHeight': '2.0',
            'Grid/MaxGroundHeight': profile['Grid/MaxGroundHeight'],
            'Grid/NormalsSegmentation': 'false',
            'Grid/CellSize': '0.05',
            'database_path': db_path,
            'Optimizer/Strategy': '1',
            'Reg/Force3DoF': 'true', #add.. only 2D pose
            
        }],
        #arguments=rtabmap_arguments,
        arguments=rtabmap_arguments + ['--ros-args', '--log-level', 'WARN'],
        remappings=[
            ('scan_cloud', lidar_topic),
            ('odom', 'odom'),
        ],
    )

    rtabmap_rviz2 = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config_dir],
        parameters=[{'use_sim_time': use_sim_time}],
        output='screen'
    )

    actions = [
        rtabmap_util,
        rtabmap_slam,
    ]

    if mapping == 'false':
        # rtabmap 이 뜬 뒤 저장된 지도를 한 번 낸다. RViz 는 화면 없는 로봇에서 늘 띄우지 않는다 (rviz:=true 일 때만)
        timer_actions = [publish_map_once()]
        if LaunchConfiguration('rviz').perform(context).lower() == 'true':
            timer_actions.append(rtabmap_rviz2)
        actions.append(TimerAction(period=5.0, actions=timer_actions))

        params_file, fallback_note = nav_params_for(LaunchConfiguration('robot_model').perform(context))
        if fallback_note:
            actions.append(LogInfo(msg=fallback_note))
        nav2_launch = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(
                    get_package_share_directory('tetra_navigation2'),
                    'launch',
                    'tetra_3d_navigation.launch.py'
                )
            ),
            launch_arguments={
                'use_sim_time': use_sim_time_str,
                'params_file': params_file,
            }.items()
        )
        actions.append(nav2_launch)

    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('lidar_topic', default_value='/livox/lidar'),
        # 웹 관제는 RealSense 점구름이 나오면 sensor:=realsense lidar_topic:=/camera1/depth/color/points 로 띄운다 (launch-plan.ts)
        DeclareLaunchArgument('sensor', default_value='livox', description='livox | realsense'),
        # 위치추정 Nav2 의 navigation_<model>.yaml. 비우면 robot.env TETRA_ROBOT_MODEL, 그것도 없으면 s
        DeclareLaunchArgument('robot_model', default_value='', description='m | h | mh | s | sm | edu'),
        DeclareLaunchArgument('rviz', default_value='false', description='위치추정 때 RViz 를 띄운다'),
        DeclareLaunchArgument('mapping', default_value='true', description='true: mapping, false: localization'),
        DeclareLaunchArgument('db_name', default_value='rtabmap', description='Name of the .db file without extension'),
        OpaqueFunction(function=launch_setup),
    ])


