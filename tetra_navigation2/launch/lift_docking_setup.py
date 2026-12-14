# 작업대 전진 도킹 서버 (lift_docking_server). 모델 YAML 에 그 블록이 있을 때만 띄운다 (지금은 M, navigation_m.yaml 끝 설명).
# Jazzy docking_server 는 dock_backwards 를 서버 전체 값으로 두고 실행 중에 바꾸지 못한다. 충전기에 후진으로 붙는 M 이
# ㄷ 자 작업대에는 앞으로 들어가야 해서 도킹 서버를 하나 더 띄운다. 액션 이름을 바꿔 기본 서버의 dock_robot 과 겹치지 않게 한다.
from typing import List

import yaml
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

LIFT_DOCKING_SERVER = 'lift_docking_server'


def has_lift_docking_server(params_path: str) -> bool:
    try:
        with open(params_path, encoding='utf-8') as params_file:
            params = yaml.safe_load(params_file) or {}
    except OSError:
        return False
    return isinstance(params.get(LIFT_DOCKING_SERVER), dict)


def resolve_lift_docking(context, configured_params, remappings) -> List:
    """params_file 에 lift_docking_server 블록이 있으면 그 서버와 그것만 맡는 lifecycle manager 를 돌려준다."""
    params_path = LaunchConfiguration('params_file').perform(context)
    if not has_lift_docking_server(params_path):
        return []
    print(f'[navigation_launch] {LIFT_DOCKING_SERVER}: forward lift-port docking server (lift_dock_robot)')
    log_level = LaunchConfiguration('log_level')
    autostart = LaunchConfiguration('autostart')
    return [
        Node(
            package='opennav_docking',
            executable='opennav_docking',
            name=LIFT_DOCKING_SERVER,
            output='screen',
            respawn=LaunchConfiguration('use_respawn'),
            respawn_delay=2.0,
            parameters=[configured_params],
            arguments=['--ros-args', '--log-level', log_level],
            # cmd_vel 은 기본 서버와 같이 휠 드라이버가 받는 cmd_vel_nav2 로. 액션 이름은 lift_ 를 붙여 기본 서버와 나눈다
            remappings=remappings + [
                ('cmd_vel', 'cmd_vel_nav2'),
                ('dock_robot', 'lift_dock_robot'),
                ('undock_robot', 'lift_undock_robot'),
            ],
        ),
        # 기본 lifecycle_manager_navigation 에 넣지 않는다: 이 서버가 못 떠도 주행 전체가 멈추지 않게
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_lift_docking',
            output='screen',
            arguments=['--ros-args', '--log-level', log_level],
            parameters=[{'autostart': autostart}, {'node_names': [LIFT_DOCKING_SERVER]}],
        ),
    ]
