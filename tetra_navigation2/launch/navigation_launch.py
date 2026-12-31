# Copyright (c) 2018 Intel Corporation
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

import os
import sys

import tempfile

import yaml
from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction, SetEnvironmentVariable,
    SetLaunchConfiguration,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, LaunchConfiguration, PythonExpression
from launch_ros.actions import LoadComposableNodes, SetParameter
from launch_ros.actions import Node
from launch_ros.descriptions import ComposableNode, ParameterFile
from nav2_common.launch import RewrittenYaml

# 같은 폴더의 런치 모듈 (tetra_bringup 의 tetra_serial_ports.py 와 같은 방식)
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from drop_detection_setup import resolve_drop_detection  # noqa: E402
from lift_docking_setup import resolve_lift_docking  # noqa: E402
from speed_polygons_setup import resolve_speed_polygons  # noqa: E402

# lifecycle bond 심장박동을 이만큼 못 받으면 Nav2 전체를 내렸다 다시 올린다 (Jazzy 기본 4 s).
# 부하가 높을 때(load 20 넘음) behavior_server 가 4 s 동안 답하지 못해 작업 시작 순간 Nav2 가 통째로 리셋됐다
# (실기 S 2026-12-30 13:14: 언도킹 거절 → 충전기 위에서 출발 실패). 진짜 죽은 노드는 조금 늦게 알아챌 뿐이다
NAV2_BOND_TIMEOUT_S = 10.0


# 관리자 설정 → 주행 설정에서 고른 경로 추적 제어기·전역 경로 계획기 (관제 API 가 controller:=, planner:= 로 넘긴다).
# params/algorithms/<kind>_<id>[_<model>].yaml 을 모델 YAML 위에 덧씌운다. 플러그인 이름(FollowPath·GridBased)은 그대로라
# BT·경로 지정 주행·관제의 속도 파라미터 넣기가 바뀌지 않는다. 고른 플러그인이 모델 YAML 과 같으면 모델 튜닝값을 그대로 쓴다
_ALGORITHM_TARGETS = (
    ('controller', 'controller_server', 'FollowPath'),
    ('planner', 'planner_server', 'GridBased'),
)


def _yaml_plugin(params: dict, server: str, plugin_id: str) -> str:
    return str(((params.get(server) or {}).get('ros__parameters') or {}).get(plugin_id, {}).get('plugin', ''))


def _resolve_algorithm_params(context, algorithms_dir: str):
    """<kind>_params_file 을 정한다: 덧씌울 알고리즘 파일, 없거나 모델과 같으면 none.yaml"""
    params_path = LaunchConfiguration('params_file').perform(context)
    with open(params_path, encoding='utf-8') as base_file:
        base = yaml.safe_load(base_file) or {}
    # navigation_mh.yaml -> mh. 모델에 맞춘 파일(controller_mppi_mh.yaml)이 있으면 공용 파일보다 먼저 쓴다
    stem = os.path.splitext(os.path.basename(params_path))[0]
    model = stem[len('navigation_'):] if stem.startswith('navigation_') else ''
    actions = []
    for kind, server, plugin_id in _ALGORITHM_TARGETS:
        choice = LaunchConfiguration(kind).perform(context).strip()
        chosen = os.path.join(algorithms_dir, 'none.yaml')
        if choice and choice != 'default':
            candidates = [os.path.join(algorithms_dir, f'{kind}_{choice}_{model}.yaml'),
                          os.path.join(algorithms_dir, f'{kind}_{choice}.yaml')]
            found = next((path for path in candidates if os.path.isfile(path)), None)
            if found is None:
                print(f'[navigation_launch] unknown {kind} "{choice}", keeping {params_path}')
            else:
                with open(found, encoding='utf-8') as override_file:
                    override = yaml.safe_load(override_file) or {}
                if _yaml_plugin(override, server, plugin_id) != _yaml_plugin(base, server, plugin_id):
                    chosen = found
                    print(f'[navigation_launch] {kind} "{choice}": {found}')
        actions.append(SetLaunchConfiguration(f'{kind}_params_file', chosen))
    return actions


# 관리자 설정 → 주행 설정 "막혔을 때 후진" (관제 API 가 reverse_driving:=true 로 넘긴다, TetraSingleManagement lib/robot/reverse-driving.ts).
# 뒤를 보는 센서가 지역 costmap(BackUp 충돌 검사)과 collision_monitor(후진 정지 다각형) 둘 다에 있는 모델만 허용한다.
# M 은 2026-12-08 부터 뒤 Cyglidar(/scan2)·뒤 초음파(/range_points_*)를 collision_monitor 에도 넣었다. SM·EDU 는 뒤 센서가 없다.
# 관제 쪽 표와 같게 둔다 (한쪽을 고치면 다른 쪽도)
_REVERSE_DRIVING_MODELS = ('h', 'mh', 's', 'm')
_REVERSE_BT_FILES = (
    'navigate_to_pose_w_replanning_and_recovery_reverse.xml',
    'navigate_through_poses_w_replanning_and_recovery_reverse.xml',
)


def _resolve_reverse_params(context, reverse_dir: str, bt_dir: str):
    """reverse_params_file 을 정한다: 허용 모델 + reverse_driving:=true 면 reverse_allowed.yaml, 아니면 forward_only.yaml"""
    requested = LaunchConfiguration('reverse_driving').perform(context).strip().lower() in ('true', '1', 'yes')
    stem = os.path.splitext(os.path.basename(LaunchConfiguration('params_file').perform(context)))[0]
    model = stem[len('navigation_'):] if stem.startswith('navigation_') else ''
    chosen = os.path.join(reverse_dir, 'forward_only.yaml')
    if requested:
        missing = [name for name in _REVERSE_BT_FILES if not os.path.isfile(os.path.join(bt_dir, name))]
        if model not in _REVERSE_DRIVING_MODELS:
            print(f'[navigation_launch] reverse_driving refused for model "{model}" (rear not covered by costmap and collision_monitor)')
        elif missing:
            # colcon build 전이라 BT 가 설치돼 있지 않으면 bt_navigator 가 뜨지 못한다 → 후진 없이 띄운다
            print(f'[navigation_launch] reverse_driving: BT not installed ({", ".join(missing)}), driving forward only')
        else:
            chosen = os.path.join(reverse_dir, 'reverse_allowed.yaml')
            print(f'[navigation_launch] reverse_driving on for model "{model}"')
    if not os.path.isfile(chosen):
        # 이 launch 파일은 symlink 로 설치돼 바로 바뀌지만 새 params 폴더는 colcon build 뒤에야 생긴다. 없는 파일을 넘기면 Nav2 가 뜨지 않는다
        print(f'[navigation_launch] {chosen} not installed yet (colcon build tetra_navigation2), keeping model params')
        chosen = os.path.join(os.path.dirname(reverse_dir), 'algorithms', 'none.yaml')
    return [SetLaunchConfiguration('reverse_params_file', chosen)]


# 2D 지도(AMCL) 주행은 2D 라이다만 장애물로 본다 (실기 S 2026-12-31: 2D 롱런이 리복스 STVL 층을 같이 써서 비교가 섞였다).
# obstacle_3d:=false 면 지역 costmap plugins 에서 3D 점구름 층(STVL)을 뺀 덮어쓰기 파일을 만든다.
# 3D 주행(tetra_3d_navigation, RTAB-Map)은 기본값 true 로 그대로 쓴다. 새 파일 없이 동작하게 임시 파일로 만든다
_POINT_CLOUD_LAYER_PLUGINS = ('spatio_temporal_voxel_layer',)


def _resolve_obstacle_params(context, algorithms_dir: str):
    """obstacle_params_file 을 정한다: obstacle_3d:=false 면 3D 점구름 층을 뺀 local_costmap plugins, 아니면 none.yaml"""
    chosen = os.path.join(algorithms_dir, 'none.yaml')
    use_3d = LaunchConfiguration('obstacle_3d').perform(context).strip().lower() not in ('false', '0', 'no')
    if not use_3d:
        params_path = LaunchConfiguration('params_file').perform(context)
        with open(params_path, encoding='utf-8') as base_file:
            base = yaml.safe_load(base_file) or {}
        local = (((base.get('local_costmap') or {}).get('local_costmap') or {}).get('ros__parameters') or {})
        plugins = list(local.get('plugins') or [])
        dropped = [name for name in plugins
                   if any(key in str((local.get(name) or {}).get('plugin', '')).lower() for key in _POINT_CLOUD_LAYER_PLUGINS)]
        if dropped:
            kept = [name for name in plugins if name not in dropped]
            override = {'local_costmap': {'local_costmap': {'ros__parameters': {'plugins': kept}}}}
            fd, chosen = tempfile.mkstemp(prefix='nav2_obstacle_2d_', suffix='.yaml')
            with os.fdopen(fd, 'w', encoding='utf-8') as out:
                yaml.safe_dump(override, out)
            print(f'[navigation_launch] obstacle_3d off: local costmap without {", ".join(dropped)} -> {kept}')
    return [SetLaunchConfiguration('obstacle_params_file', chosen)]


def generate_launch_description():
    # Get the launch directory
    bringup_dir = get_package_share_directory('tetra_navigation2')

    namespace = LaunchConfiguration('namespace')
    use_sim_time = LaunchConfiguration('use_sim_time')
    autostart = LaunchConfiguration('autostart')
    params_file = LaunchConfiguration('params_file')
    use_composition = LaunchConfiguration('use_composition')
    container_name = LaunchConfiguration('container_name')
    container_name_full = (namespace, '/', container_name)
    use_respawn = LaunchConfiguration('use_respawn')
    log_level = LaunchConfiguration('log_level')

    lifecycle_nodes = [
        'controller_server',
        'smoother_server',
        'planner_server',
        'behavior_server',
        'velocity_smoother',
        'collision_monitor',
        'bt_navigator',
        'waypoint_follower',
        'docking_server',
    ]

    # Map fully qualified names to relative ones so the node's namespace can be prepended.
    # In case of the transforms (tf), currently, there doesn't seem to be a better alternative
    # https://github.com/ros/geometry2/issues/32
    # https://github.com/ros/robot_state_publisher/pull/30
    # TODO(orduno) Substitute with `PushNodeRemapping`
    #              https://github.com/ros2/launch_ros/issues/56
    remappings = [('/tf', 'tf'), ('/tf_static', 'tf_static')]

    # Create our own temporary YAML files that include substitutions
    param_substitutions = {'autostart': autostart}

    configured_params = ParameterFile(
        RewrittenYaml(
            source_file=params_file,
            root_key=namespace,
            param_rewrites=param_substitutions,
            convert_types=True,
        ),
        allow_substs=True,
    )

    # 주행 설정의 알고리즘 파라미터 (_resolve_algorithm_params). 모델 YAML 다음에 넣어 같은 이름을 덮는다
    def algorithm_params(kind):
        return ParameterFile(
            RewrittenYaml(
                source_file=LaunchConfiguration(f'{kind}_params_file'),
                root_key=namespace,
                param_rewrites={},
                convert_types=True,
            ),
            allow_substs=True,
        )

    controller_params = algorithm_params('controller')
    planner_params = algorithm_params('planner')
    # 막혔을 때 후진 (_resolve_reverse_params). 알고리즘 파일 다음에 넣어 MPPI vx_min 을 덮는다
    reverse_params = algorithm_params('reverse')
    # 턱·낭떠러지 감지 (drop_detection_setup.py). collision_monitor 의 drop_cloud 소스만 켠다
    drop_params = algorithm_params('drop')
    # 속도별 정지 다각형 (speed_polygons_setup.py). 모델 YAML 의 forward_fast 를 속도 칸으로 나눈다
    speed_polygon_params = algorithm_params('speed_polygons')
    # 2D 주행이면 3D 점구름 장애물 층을 뺀다 (_resolve_obstacle_params). controller_server 안의 local_costmap 에 들어간다
    obstacle_params = algorithm_params('obstacle')

    stdout_linebuf_envvar = SetEnvironmentVariable(
        'RCUTILS_LOGGING_BUFFERED_STREAM', '1'
    )

    declare_namespace_cmd = DeclareLaunchArgument(
        'namespace', default_value='', description='Top-level namespace'
    )

    declare_use_sim_time_cmd = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='Use simulation (Gazebo) clock if true',
    )

    declare_params_file_cmd = DeclareLaunchArgument(
        'params_file',
        default_value=os.path.join(bringup_dir, 'params', 'nav2_params.yaml'),
        description='Full path to the ROS2 parameters file to use for all launched nodes',
    )

    declare_autostart_cmd = DeclareLaunchArgument(
        'autostart',
        default_value='true',
        description='Automatically startup the nav2 stack',
    )

    declare_use_composition_cmd = DeclareLaunchArgument(
        'use_composition',
        default_value='False',
        description='Use composed bringup if True',
    )

    declare_container_name_cmd = DeclareLaunchArgument(
        'container_name',
        default_value='nav2_container',
        description='the name of conatiner that nodes will load in if use composition',
    )

    # 노드 하나가 죽으면 lifecycle bond 로 Nav2 전체가 내려가고 다시 뜨지 않았다 (관제는 주행이 멈춘 이유를 모름).
    # 다시 띄우면 Jazzy lifecycle_manager(attempt_respawn_reconnection 기본 true)가 그 노드를 다시 활성화한다.
    # 관제가 Nav2 를 내릴 때(런치 종료)는 respawn 하지 않는다
    declare_use_respawn_cmd = DeclareLaunchArgument(
        'use_respawn',
        default_value='True',
        description='Whether to respawn if a node crashes. Applied when composition is disabled.',
    )

    # 관리자 설정 → 주행 설정 (관제 API launch-plan.ts). default 면 모델 YAML 그대로
    declare_controller_cmd = DeclareLaunchArgument(
        'controller', default_value='default',
        description='Path follower in params/algorithms (rpp, mppi, dwb, graceful) or default',
    )
    declare_planner_cmd = DeclareLaunchArgument(
        'planner', default_value='default',
        description='Global planner in params/algorithms (navfn, smac_2d, smac_hybrid, theta_star) or default',
    )

    declare_reverse_driving_cmd = DeclareLaunchArgument(
        'reverse_driving', default_value='false',
        description='Allow a short BackUp recovery and slow MPPI reversing (models with rear sensing only: h, mh, s)',
    )

    declare_obstacle_3d_cmd = DeclareLaunchArgument(
        'obstacle_3d', default_value='true',
        description='Use 3D point cloud layers (STVL: Livox/RealSense) in the local costmap. 2D-map driving passes false',
    )
    declare_drop_detection_cmd = DeclareLaunchArgument(
        'drop_detection', default_value=EnvironmentVariable('TETRA_DROP_DETECTION', default_value='false'),
        description='Stop at 10 cm+ steps up / drop-offs seen by the front depth camera (models h, mh; drop_detection_setup.py)',
    )

    declare_log_level_cmd = DeclareLaunchArgument(
        'log_level', default_value='info', description='log level'
    )
    # controller_server 는 제어 주기 경고를 초마다 내 ~/.ros/log 의 로그 하나가 1.4 GB 까지 컸다. 그래서 기본은 error 다.
    # 주행 문제를 볼 때만 controller_log_level:=warn 으로 띄운다
    declare_controller_log_level_cmd = DeclareLaunchArgument(
        'controller_log_level', default_value='error', description='controller_server log level'
    )

    load_nodes = GroupAction(
        condition=IfCondition(PythonExpression(['not ', use_composition])),
        actions=[
            SetParameter('use_sim_time', use_sim_time),
            Node(
                package='nav2_controller',
                executable='controller_server',
                output='screen',
                respawn=use_respawn,
                respawn_delay=2.0,
                parameters=[configured_params, controller_params, reverse_params, obstacle_params],
                arguments=['--ros-args', '--log-level', LaunchConfiguration('controller_log_level')],
                remappings=remappings + [('cmd_vel', 'cmd_vel_nav')],
            ),
            Node(
                package='nav2_smoother',
                executable='smoother_server',
                name='smoother_server',
                output='screen',
                respawn=use_respawn,
                respawn_delay=2.0,
                parameters=[configured_params],
                arguments=['--ros-args', '--log-level', log_level],
                remappings=remappings,
            ),
            Node(
                package='nav2_planner',
                executable='planner_server',
                name='planner_server',
                output='screen',
                respawn=use_respawn,
                respawn_delay=2.0,
                parameters=[configured_params, planner_params],
                arguments=['--ros-args', '--log-level', log_level],
                remappings=remappings,
            ),
            Node(
                package='nav2_behaviors',
                executable='behavior_server',
                name='behavior_server',
                output='screen',
                respawn=use_respawn,
                respawn_delay=2.0,
                parameters=[configured_params],
                arguments=['--ros-args', '--log-level', log_level],
                remappings=remappings + [('cmd_vel', 'cmd_vel_nav')],
            ),
            Node(
                package='nav2_bt_navigator',
                executable='bt_navigator',
                name='bt_navigator',
                output='screen',
                respawn=use_respawn,
                respawn_delay=2.0,
                parameters=[configured_params, reverse_params],
                arguments=['--ros-args', '--log-level', log_level],
                remappings=remappings,
            ),
            Node(
                package='nav2_waypoint_follower',
                executable='waypoint_follower',
                name='waypoint_follower',
                output='screen',
                respawn=use_respawn,
                respawn_delay=2.0,
                parameters=[configured_params],
                arguments=['--ros-args', '--log-level', log_level],
                remappings=remappings,
            ),
            Node(
                package='nav2_velocity_smoother',
                executable='velocity_smoother',
                name='velocity_smoother',
                output='screen',
                respawn=use_respawn,
                respawn_delay=2.0,
                parameters=[configured_params],
                arguments=['--ros-args', '--log-level', log_level],
                remappings=remappings
                + [('cmd_vel', 'cmd_vel_nav')],
            ),
            Node(
                package='nav2_collision_monitor',
                executable='collision_monitor',
                name='collision_monitor',
                output='screen',
                respawn=use_respawn,
                respawn_delay=2.0,
                parameters=[configured_params, drop_params, speed_polygon_params],
                arguments=['--ros-args', '--log-level', log_level],
                remappings=remappings,
            ),
            Node(
                package='opennav_docking',
                executable='opennav_docking',
                name='docking_server',
                output='screen',
                respawn=use_respawn,
                respawn_delay=2.0,
                parameters=[configured_params],
                arguments=['--ros-args', '--log-level', log_level],
                # docking_server 는 기본 cmd_vel 로 발행하는데 휠 드라이버는 cmd_vel 을 구독하지 않는다.
                # Nav2 기본 구성처럼 최종 출력(collision_monitor 출력과 같은 cmd_vel_nav2)으로 보낸다
                remappings=remappings + [('cmd_vel', 'cmd_vel_nav2')],
            ),
            Node(
                package='nav2_lifecycle_manager',
                executable='lifecycle_manager',
                name='lifecycle_manager_navigation',
                output='screen',
                arguments=['--ros-args', '--log-level', log_level],
                parameters=[{'autostart': autostart}, {'node_names': lifecycle_nodes}, {'bond_timeout': NAV2_BOND_TIMEOUT_S}],
            ),
        ],
    )

    load_composable_nodes = GroupAction(
        condition=IfCondition(use_composition),
        actions=[
            SetParameter('use_sim_time', use_sim_time),
            LoadComposableNodes(
                target_container=container_name_full,
                composable_node_descriptions=[
                    ComposableNode(
                        package='nav2_controller',
                        plugin='nav2_controller::ControllerServer',
                        name='controller_server',
                        parameters=[configured_params, controller_params, reverse_params, obstacle_params],
                        remappings=remappings + [('cmd_vel', 'cmd_vel_nav')],
                    ),
                    ComposableNode(
                        package='nav2_smoother',
                        plugin='nav2_smoother::SmootherServer',
                        name='smoother_server',
                        parameters=[configured_params],
                        remappings=remappings,
                    ),
                    ComposableNode(
                        package='nav2_planner',
                        plugin='nav2_planner::PlannerServer',
                        name='planner_server',
                        parameters=[configured_params, planner_params],
                        remappings=remappings,
                    ),
                    ComposableNode(
                        package='nav2_behaviors',
                        plugin='behavior_server::BehaviorServer',
                        name='behavior_server',
                        parameters=[configured_params],
                        remappings=remappings + [('cmd_vel', 'cmd_vel_nav')],
                    ),
                    ComposableNode(
                        package='nav2_bt_navigator',
                        plugin='nav2_bt_navigator::BtNavigator',
                        name='bt_navigator',
                        parameters=[configured_params, reverse_params],
                        remappings=remappings,
                    ),
                    ComposableNode(
                        package='nav2_waypoint_follower',
                        plugin='nav2_waypoint_follower::WaypointFollower',
                        name='waypoint_follower',
                        parameters=[configured_params],
                        remappings=remappings,
                    ),
                    ComposableNode(
                        package='nav2_velocity_smoother',
                        plugin='nav2_velocity_smoother::VelocitySmoother',
                        name='velocity_smoother',
                        parameters=[configured_params],
                        remappings=remappings
                        + [('cmd_vel', 'cmd_vel_nav')],
                    ),
                    ComposableNode(
                        package='nav2_collision_monitor',
                        plugin='nav2_collision_monitor::CollisionMonitor',
                        name='collision_monitor',
                        parameters=[configured_params, drop_params, speed_polygon_params],
                        remappings=remappings,
                    ),
                    ComposableNode(
                        package='opennav_docking',
                        plugin='opennav_docking::DockingServer',
                        name='docking_server',
                        parameters=[configured_params],
                        remappings=remappings + [('cmd_vel', 'cmd_vel_nav2')],
                    ),
                    ComposableNode(
                        package='nav2_lifecycle_manager',
                        plugin='nav2_lifecycle_manager::LifecycleManager',
                        name='lifecycle_manager_navigation',
                        parameters=[
                            {'autostart': autostart, 'node_names': lifecycle_nodes, 'bond_timeout': NAV2_BOND_TIMEOUT_S}
                        ],
                    ),
                ],
            ),
        ],
    )

    # Create the launch description and populate
    ld = LaunchDescription()

    # Set environment variables
    ld.add_action(stdout_linebuf_envvar)

    # Declare the launch options
    ld.add_action(declare_namespace_cmd)
    ld.add_action(declare_use_sim_time_cmd)
    ld.add_action(declare_params_file_cmd)
    ld.add_action(declare_autostart_cmd)
    ld.add_action(declare_use_composition_cmd)
    ld.add_action(declare_container_name_cmd)
    ld.add_action(declare_use_respawn_cmd)
    ld.add_action(declare_log_level_cmd)
    ld.add_action(declare_controller_log_level_cmd)
    ld.add_action(declare_controller_cmd)
    ld.add_action(declare_planner_cmd)
    ld.add_action(declare_reverse_driving_cmd)
    ld.add_action(declare_drop_detection_cmd)
    ld.add_action(declare_obstacle_3d_cmd)
    ld.add_action(OpaqueFunction(function=_resolve_obstacle_params, args=[os.path.join(bringup_dir, 'params', 'algorithms')]))
    ld.add_action(OpaqueFunction(
        function=_resolve_algorithm_params,
        args=[os.path.join(bringup_dir, 'params', 'algorithms')],
    ))
    ld.add_action(OpaqueFunction(
        function=_resolve_reverse_params,
        args=[os.path.join(bringup_dir, 'params', 'reverse_driving'), os.path.join(bringup_dir, 'behavior_trees')],
    ))
    ld.add_action(OpaqueFunction(function=resolve_drop_detection, args=[os.path.join(bringup_dir, 'params')]))
    ld.add_action(OpaqueFunction(
        function=resolve_speed_polygons,
        args=[os.path.join(bringup_dir, 'params', 'algorithms', 'none.yaml')],
    ))
    # 작업대 전진 도킹 서버 (lift_docking_setup.py, 모델 YAML 에 lift_docking_server 가 있을 때만)
    ld.add_action(OpaqueFunction(function=resolve_lift_docking, args=[configured_params, remappings]))
    # Add the actions to launch all of the navigation nodes
    ld.add_action(load_nodes)
    ld.add_action(load_composable_nodes)

    # 경로 지정 주행용 Route Server (자체 lifecycle manager). 설치 경로는 symlink 라 이 파일 수정은 바로 반영되지만
    # 새 launch 파일은 colcon build 후에야 생기므로, 없으면 건너뛰어 Nav2 기동이 깨지지 않게 한다
    route_server_launch = os.path.join(bringup_dir, 'launch', 'route_server_launch.py')
    if os.path.exists(route_server_launch):
        ld.add_action(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(route_server_launch),
            launch_arguments={'use_sim_time': use_sim_time}.items(),
        ))

    return ld
