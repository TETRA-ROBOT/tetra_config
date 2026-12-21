"""웹 관제가 매핑 모드에서 띄우는 Cartographer 2D SLAM (2026-12-15 부터 모든 모델 기본, launch-plan.ts resolveSlamLaunch).

Nav2 는 끄지 않고 lifecycle 로 일시정지만 하므로(service-caller.ts runMapping) 여기서는 SLAM 노드만 띄운다.
모델별 cartographer_<model>.launch.py 와 다른 점:
  - RViz 를 띄우지 않는다 (로봇 PC 에 화면이 없을 수 있고, 지도는 웹 관제가 /map 으로 받는다).
  - map→odom 고정 TF 를 발행하지 않는다. Cartographer 가 map→odom 을 직접 발행하므로 같은 변환을 두 곳에서 내면
    TF 가 두 값 사이를 오가 지도와 로봇 위치가 튄다.
  - cartographer_node 를 -collect_metrics 로 띄운다. 웹 관제가 read_metrics 로 스캔 매칭 점수를 읽어 매핑 정확도로 보여 준다.
scan_topic: tetra_lds_2d.lua 는 2D 스캔 하나(scan)를 받는다. H·MH 는 두 라이다를 합친 /scan_merge 만 내므로
웹 관제가 scan_topic:=/scan_merge 를 넘긴다 (launch-plan.ts). 예전에는 /scan 을 기다리며 지도를 만들지 못했다.
M 은 오검출을 지운 /scan_masked 를 넘긴다.
/map: Cartographer 는 0~100 확률을 내서 trinary_map_relay.py 가 slam_toolbox 와 같은 0·100·-1 로 바꿔 낸다
(맵핑 중 Nav2 static layer·웹 관제 경계 찾기가 벽을 빈 칸으로 읽지 않게).
이어서 맵핑(load_state_filename): 지도를 저장할 때 웹 관제가 /write_state 로 남긴 <지도>.pbstream 을 얼린 채(frozen) 불러오고,
새 궤적은 start_trajectory_at_pose.py 가 initial_pose(불러온 지도 좌표 x,y,yaw)에서 시작한다. /map 에 예전 지도가 처음부터 보이고
새로 본 곳이 그 위에 이어 그려진다 (루프 닫기가 예전 서브맵과도 맞춘다).
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _parse_pose(text: str) -> tuple:
    """'x,y,yaw' (m, m, rad) → 숫자 셋. 틀리면 원점."""
    try:
        x, y, yaw = (float(part) for part in text.split(','))
        return x, y, yaw
    except ValueError:
        return 0.0, 0.0, 0.0


def _slam_nodes(context) -> list:
    config_dir = LaunchConfiguration('cartographer_config_dir').perform(context)
    basename = LaunchConfiguration('configuration_basename').perform(context)
    state_file = LaunchConfiguration('load_state_filename').perform(context).strip()
    use_sim_time = LaunchConfiguration('use_sim_time')
    arguments = ['-configuration_directory', config_dir, '-configuration_basename', basename, '-collect_metrics']
    nodes = []
    if state_file:
        # 기본 토픽으로 바로 시작하면 새 궤적이 불러온 지도와 상관없는 자리(원점)에서 시작한다. 시작은 아래 노드가 자세를 주고 한다
        arguments += ['-load_state_filename', state_file, '-load_frozen_state=true', '-start_trajectory_with_default_topics=false']
        x, y, yaw = _parse_pose(LaunchConfiguration('initial_pose').perform(context))
        nodes.append(Node(
            package='tetra_cartographer',
            executable='start_trajectory_at_pose.py',
            name='cartographer_trajectory_starter',
            output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'configuration_directory': config_dir,
                'configuration_basename': basename,
                'x': x, 'y': y, 'yaw': yaw,
            }],
        ))
    nodes.insert(0, Node(
        package='cartographer_ros',
        executable='cartographer_node',
        name='cartographer_node',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
        arguments=arguments,
        # 바퀴 odom 대신 EKF 출력(odom→base_footprint TF 와 같은 값)을 쓴다
        remappings=[('/odom', '/odometry/filtered'), ('scan', LaunchConfiguration('scan_topic'))],
    ))
    return nodes


def generate_launch_description() -> LaunchDescription:
    default_config_dir = os.path.join(get_package_share_directory('tetra_cartographer'), 'config')

    use_sim_time = LaunchConfiguration('use_sim_time')
    resolution = LaunchConfiguration('resolution')
    publish_period_sec = LaunchConfiguration('publish_period_sec')

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('cartographer_config_dir', default_value=default_config_dir),
        DeclareLaunchArgument(
            'configuration_basename', default_value='tetra_edu_2d.lua',
            description='Cartographer lua file in cartographer_config_dir'),
        # 웹 관제의 지도 저장(PGM)과 Nav2 지도 해상도에 맞춘다
        DeclareLaunchArgument('resolution', default_value='0.05'),
        # 웹 관제는 /map 을 받아 화면에 그리고, 저장할 때 최근 지도인지(SLAM_MAP_MAX_AGE_MS) 확인한다
        DeclareLaunchArgument('publish_period_sec', default_value='1.0'),
        DeclareLaunchArgument(
            'scan_topic', default_value='scan',
            description='LaserScan topic for tetra_lds_2d.lua (H/MH: /scan_merge)'),

        DeclareLaunchArgument(
            'load_state_filename', default_value='',
            description='Saved Cartographer state (.pbstream) to continue mapping from (frozen)'),
        DeclareLaunchArgument(
            'initial_pose', default_value='0,0,0',
            description='Robot pose on the loaded map as x,y,yaw (m, m, rad), used with load_state_filename'),
        OpaqueFunction(function=_slam_nodes),
        Node(
            package='cartographer_ros',
            executable='cartographer_occupancy_grid_node',
            name='cartographer_occupancy_grid_node',
            output='screen',
            parameters=[{'use_sim_time': use_sim_time}],
            arguments=['-resolution', resolution, '-publish_period_sec', publish_period_sec],
            # 확률 지도는 아래 relay 가 받아 세 값으로 바꿔 /map 으로 낸다
            remappings=[('map', 'map_probability')],
        ),
        Node(
            package='tetra_cartographer',
            executable='trinary_map_relay.py',
            name='cartographer_trinary_map',
            output='screen',
            parameters=[{'use_sim_time': use_sim_time}],
        ),
    ])
