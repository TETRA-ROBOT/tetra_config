from launch import LaunchDescription
from ament_index_python.packages import get_package_share_directory
from launch.actions import DeclareLaunchArgument, ExecuteProcess, LogInfo, OpaqueFunction, TimerAction, IncludeLaunchDescription
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch.launch_description_sources import PythonLaunchDescriptionSource

import os
import sys

# 같은 폴더의 rtabmap_settings.py. realpath: symlink 설치면 install 쪽에는 빌드 전까지 새 파일이 없어 소스 폴더에서 읽는다
sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from rtabmap_settings import core_arguments, node_parameters, sensor_profile  # noqa: E402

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


def sick_fusion_nodes(mapping: bool, lidar_topic: str, scan_topic: str, map_yaml: str, use_sim_time: bool) -> list:
    """use_sick:=true 일 때 RTAB-Map 둘레에 붙이는 노드 (tetra_util tetra_sick_fusion, tetra_grid_mapper).

    - 위치 추정(ICP): Livox 점구름에 SICK 스캔을 붙인 /livox_sick/points 를 RTAB-Map 에 넣는다
    - 지도: RTAB-Map 격자는 Livox 광선이 SICK 만 보는 낮은 물체를 지운다 (2026-12-21 S 창고: SICK 벽의 약 40 % 가 빈칸).
      그래서 SICK 끼리 쌓은 2D 격자(매핑: tetra_grid_mapper, 위치 추정: 그때 합쳐 저장한 PGM)를 따로 두고 칸마다 합쳐 /map 으로 낸다.
      RTAB-Map 의 /map·/rtabmap/get_map 은 이름을 바꿔 두고(아래 remappings) 합치는 노드가 예전 이름으로 낸다 → 관제·Nav2 는 그대로
    """
    common = {'use_sim_time': use_sim_time}
    nodes = [Node(
        package='tetra_sick_fusion', executable='cloud_merge', name='sick_cloud_merge', output='screen',
        parameters=[{**common, 'cloud_topic': lidar_topic, 'scan_topic': scan_topic, 'output_topic': SICK_FUSED_CLOUD}],
    )]
    merge_params = {**common, 'primary_topic': RTABMAP_LIVOX_GRID, 'primary_get_map_service': RTABMAP_LIVOX_GET_MAP}
    if mapping:
        nodes.append(Node(
            package='tetra_grid_mapper', executable='grid_mapper_node', name='sick_grid_mapper', output='screen',
            parameters=[{**common, 'scan_topic': scan_topic, 'map_frame': 'map', 'base_frame': 'base_footprint'}],
            remappings=[('map', '/sick_grid')],
        ))
        merge_params['secondary_topic'] = '/sick_grid'
    else:
        merge_params['static_map_yaml'] = map_yaml if os.path.isfile(map_yaml) else ''
    nodes.append(Node(package='tetra_sick_fusion', executable='grid_merge', name='sick_grid_merge',
                      output='screen', parameters=[merge_params]))
    return nodes


SICK_FUSED_CLOUD = '/livox_sick/points'
RTABMAP_LIVOX_GRID = '/rtabmap/grid_livox'
RTABMAP_LIVOX_GET_MAP = '/rtabmap/get_map_livox'


def launch_setup(context, *args, **kwargs):
    use_sim_time_str = LaunchConfiguration('use_sim_time').perform(context).lower()
    use_sim_time = (use_sim_time_str == 'true')
    lidar_topic = LaunchConfiguration('lidar_topic').perform(context)
    sensor = LaunchConfiguration('sensor').perform(context)
    profile = sensor_profile(sensor)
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

    rtabmap_arguments.extend(core_arguments(profile))

    # SICK 을 같이 쓰는 것은 리복스일 때만 (RealSense 프로필은 근거리용이라 합치지 않는다)
    use_sick = LaunchConfiguration('use_sick').perform(context).lower() == 'true' and sensor == 'livox'
    rtabmap_remappings = [('scan_cloud', SICK_FUSED_CLOUD if use_sick else lidar_topic)]
    if use_sick:
        rtabmap_remappings += [('map', RTABMAP_LIVOX_GRID), ('/rtabmap/get_map', RTABMAP_LIVOX_GET_MAP)]

    # point_cloud_assembler 는 띄우지 않는다: rtabmap 이 lidar_topic 을 바로 받고 아무도 /cloud 를 내지 않아 경고만 남겼고,
    # 2026-12-07 14:07 끌 때 abort(SIGABRT)해 Ubuntu 오류 창(apport)이 키오스크 위에 떴다. 모아 쓰려면 tetra_rtabmap_mapping.launch.py 를 본다

    rtabmap_slam = Node(
        package='rtabmap_slam',
        executable='rtabmap',
        output='screen',
        # 값과 이유는 rtabmap_settings.py (오도메트리는 TF 의 EKF odom→base_footprint 로 받는다)
        parameters=[node_parameters(profile, mapping == 'true', db_path, use_sim_time)],
        arguments=rtabmap_arguments + ['--ros-args', '--log-level', 'WARN'],
        remappings=rtabmap_remappings,
    )

    rtabmap_rviz2 = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config_dir],
        parameters=[{'use_sim_time': use_sim_time}],
        output='screen'
    )

    actions = [rtabmap_slam]
    if use_sick:
        map_yaml = os.path.join(persistent_maps_dir, f'{db_name}.yaml')
        actions += sick_fusion_nodes(mapping == 'true', lidar_topic, LaunchConfiguration('sick_scan_topic').perform(context),
                                     map_yaml, use_sim_time)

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
        # 관제 관리자 설정 'SICK 2D 라이다도 같이 사용'(rtabmap_use_sick). 리복스일 때만 효과가 있다 (sick_fusion_nodes)
        DeclareLaunchArgument('use_sick', default_value='false', description='true: SICK 2D 스캔을 위치 추정·지도에 같이 쓴다'),
        DeclareLaunchArgument('sick_scan_topic', default_value='/scan_filtered', description='use_sick 일 때 쓸 2D 스캔'),
        OpaqueFunction(function=launch_setup),
    ])


