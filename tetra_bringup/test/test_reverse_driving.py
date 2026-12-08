"""막혔을 때 후진 (tetra_navigation2 reverse_driving:=true) 시험: BT XML 노드 이름, 파라미터 덧씌우기, 모델 제한.

python3 -m pytest tetra_bringup/test/test_reverse_driving.py (ROS 2 Jazzy 를 source 한 셸, tetra_config 폴더에서)
"""
import os
import sys
import xml.etree.ElementTree as ET

import pytest
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
NAV_PKG = os.path.normpath(os.path.join(HERE, '..', '..', 'tetra_navigation2'))
BT_DIR = os.path.join(NAV_PKG, 'behavior_trees')
PARAMS_DIR = os.path.join(NAV_PKG, 'params')
REVERSE_DIR = os.path.join(PARAMS_DIR, 'reverse_driving')
NAV2_TREE_NODES = '/opt/ros/jazzy/share/nav2_behavior_tree/nav2_tree_nodes.xml'

# BehaviorTree.CPP 4 기본 노드 (nav2_tree_nodes.xml 에 없는 것)
BTCPP_BUILTINS = {'root', 'BehaviorTree', 'Sequence', 'Fallback', 'ReactiveSequence', 'ReactiveFallback', 'Parallel', 'Inverter'}

sys.path.insert(0, os.path.join(NAV_PKG, 'launch'))


def _nav2_node_ids():
    tree = ET.parse(NAV2_TREE_NODES)
    return {element.get('ID') for element in tree.getroot().iter() if element.get('ID')}


def _bt_files():
    return sorted(name for name in os.listdir(BT_DIR) if name.endswith('.xml'))


@pytest.mark.skipif(not os.path.isfile(NAV2_TREE_NODES), reason='nav2_behavior_tree (Jazzy) not installed')
@pytest.mark.parametrize('name', _bt_files())
def test_bt_uses_only_known_jazzy_nodes(name):
    known = _nav2_node_ids() | BTCPP_BUILTINS
    tags = {element.tag for element in ET.parse(os.path.join(BT_DIR, name)).getroot().iter()}
    assert tags - known == set()


@pytest.mark.parametrize('kind', ['to_pose', 'through_poses'])
def test_reverse_bt_only_adds_one_short_slow_backup(kind):
    base = ET.parse(os.path.join(BT_DIR, f'navigate_{kind}_w_replanning_and_recovery.xml')).getroot()
    reverse = ET.parse(os.path.join(BT_DIR, f'navigate_{kind}_w_replanning_and_recovery_reverse.xml')).getroot()
    backups = list(reverse.iter('BackUp'))
    assert len(backups) == 1 and not list(base.iter('BackUp'))
    backup = backups[0]
    assert float(backup.get('backup_dist')) <= 0.3
    assert float(backup.get('backup_speed')) <= 0.05
    assert float(backup.get('time_allowance')) <= 15
    # 회전 복구(Spin)는 넣지 않는다 (예전처럼 제자리 회전으로 안테나 쪽을 휘두르지 않게)
    assert not list(reverse.iter('Spin'))
    # BackUp 은 복구 RoundRobin 안, 대기(Wait) 다음에만
    round_robin = next(reverse.iter('RoundRobin'))
    children = [child.tag for child in round_robin]
    assert children == ['Sequence', 'Wait', 'BackUp']
    # 나머지 구조는 기본 TETRA BT 와 같다
    strip = lambda root: [e.tag for e in root.iter() if e.tag != 'BackUp']  # noqa: E731
    assert strip(base) == strip(reverse)


def test_overlay_files_parse_and_point_to_existing_bts():
    allowed = yaml.safe_load(open(os.path.join(REVERSE_DIR, 'reverse_allowed.yaml'), encoding='utf-8'))
    forward = yaml.safe_load(open(os.path.join(REVERSE_DIR, 'forward_only.yaml'), encoding='utf-8'))
    bt = allowed['bt_navigator']['ros__parameters']
    for key in ('default_nav_to_pose_bt_xml', 'default_nav_through_poses_bt_xml'):
        name = os.path.basename(bt[key])
        assert name.endswith('_reverse.xml') and os.path.isfile(os.path.join(BT_DIR, name))
    assert forward['controller_server']['ros__parameters']['FollowPath']['vx_min'] == 0.0
    assert -0.25 <= allowed['controller_server']['ros__parameters']['FollowPath']['vx_min'] < 0
    assert 'bt_navigator' not in forward  # 끄면 모델 YAML 의 BT(EDU 전용 포함) 그대로


def _model_yaml(model):
    return yaml.safe_load(open(os.path.join(PARAMS_DIR, f'navigation_{model}.yaml'), encoding='utf-8'))


def _rear_topics(model):
    """뒤를 보는 스캔 토픽 (URDF laser_link2 / 뒤 SICK). H·MH 의 /scan_merge 는 앞뒤 라이다를 합친 것"""
    return {
        'h': {'/scan_filtered_2', '/scan_merge'}, 'mh': {'/scan_filtered_2', '/scan_merge'}, 's': {'/scan2', 'scan2'},
        # M: 새 차체는 뒤 Cyglidar, 예전 차체는 뒤 초음파 (한 로봇에는 하나만 있다)
        'm': {'/scan2', '/range_points_rl', '/range_points_rr', '/range_points_dl', '/range_points_dr'},
    }[model]


def _launch_module():
    pytest.importorskip('launch')
    pytest.importorskip('nav2_common')
    import navigation_launch  # noqa: E402
    return navigation_launch


def test_allowed_models_see_behind_in_costmap_and_collision_monitor():
    models = _launch_module()._REVERSE_DRIVING_MODELS
    assert set(models) == {'h', 'mh', 's', 'm'}
    for model in models:
        params = _model_yaml(model)
        rear = _rear_topics(model)
        layer = params['local_costmap']['local_costmap']['ros__parameters']['obstacle_layer']
        local_topics = {str(layer[name]['topic']).split()[0] for name in layer['observation_sources'].split() if name in layer}
        assert local_topics & rear, f'{model}: no rear source in local costmap'
        monitor = params['collision_monitor']['ros__parameters']
        monitor_topics = {str(monitor[name]['topic']) for name in monitor['observation_sources']}
        assert monitor_topics & rear, f'{model}: no rear source in collision_monitor'
        assert 'backup' in params['behavior_server']['ros__parameters']['behavior_plugins']
        halt = monitor[monitor['polygons'][0]]
        assert any(float(halt[name]['linear_max']) < 0 for name in halt['velocity_polygons']), f'{model}: no reverse stop polygon'


def test_m_rear_sources_do_not_stop_robot_when_variant_is_absent():
    """M 은 차체마다 뒤 센서가 다르다 (Cyglidar 또는 초음파). 없는 쪽이 invalid source 로 로봇을 세우지 않게 source_timeout 0"""
    monitor = _model_yaml('m')['collision_monitor']['ros__parameters']
    rear = _rear_topics('m')
    rear_sources = [name for name in monitor['observation_sources'] if str(monitor[name]['topic']) in rear]
    assert {str(monitor[name]['topic']) for name in rear_sources} == rear
    for name in rear_sources:
        assert float(monitor[name]['source_timeout']) == 0.0, name


def test_m_sonar_has_its_own_backward_stop_polygon():
    """초음파는 센서마다 한 점이라 min_points 6 다각형으로는 서지 않는다 → 초음파 전용 min_points 1 후진 다각형"""
    monitor = _model_yaml('m')['collision_monitor']['ros__parameters']
    sonar = [name for name in monitor['observation_sources'] if str(monitor[name]['topic']).startswith('/range_points_')]
    polygon = monitor['VelocityPolygonRearSonar']
    assert 'VelocityPolygonRearSonar' in monitor['polygons']
    assert polygon['action_type'] == 'stop' and int(polygon['min_points']) == 1
    assert sorted(polygon['sources_names']) == sorted(sonar)
    ranges = sorted((float(polygon[n]['linear_min']), float(polygon[n]['linear_max'])) for n in polygon['velocity_polygons'])
    assert ranges[0][1] == ranges[1][0], 'velocity ranges must touch'
    assert ranges[0][0] <= -0.5 and ranges[-1][1] >= 1.0


def _resolve(params_file, reverse):
    from launch import LaunchContext
    module = _launch_module()
    context = LaunchContext()
    context.launch_configurations['params_file'] = params_file
    context.launch_configurations['reverse_driving'] = reverse
    for action in module._resolve_reverse_params(context, REVERSE_DIR, BT_DIR):
        action.visit(context)
    return os.path.basename(context.launch_configurations['reverse_params_file'])


@pytest.mark.parametrize('model', ['h', 'mh', 's', 'm'])
def test_launch_picks_reverse_overlay_for_allowed_models(model):
    assert _resolve(os.path.join(PARAMS_DIR, f'navigation_{model}.yaml'), 'true') == 'reverse_allowed.yaml'
    assert _resolve(os.path.join(PARAMS_DIR, f'navigation_{model}.yaml'), 'false') == 'forward_only.yaml'


@pytest.mark.parametrize('model', ['sm', 'edu'])
def test_launch_refuses_reverse_without_rear_sensing(model):
    assert _resolve(os.path.join(PARAMS_DIR, f'navigation_{model}.yaml'), 'true') == 'forward_only.yaml'


def test_launch_falls_back_when_overlay_not_installed(tmp_path):
    from launch import LaunchContext
    module = _launch_module()
    context = LaunchContext()
    context.launch_configurations['params_file'] = os.path.join(PARAMS_DIR, 'navigation_h.yaml')
    context.launch_configurations['reverse_driving'] = 'true'
    for action in module._resolve_reverse_params(context, str(tmp_path / 'params' / 'reverse_driving'), BT_DIR):
        action.visit(context)
    assert context.launch_configurations['reverse_params_file'].endswith(os.path.join('algorithms', 'none.yaml'))
