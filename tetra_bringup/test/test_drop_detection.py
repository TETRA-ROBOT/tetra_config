"""턱·낭떠러지 감지 (tetra_navigation2 drop_detection:=true, tetra_util tetra_drop_detection) 연결 시험.

python3 -m pytest tetra_bringup/test/test_drop_detection.py (ROS 2 Jazzy 를 source 한 셸, tetra_config 폴더에서)
"""
import os
import sys

import pytest
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
NAV_PKG = os.path.normpath(os.path.join(HERE, '..', '..', 'tetra_navigation2'))
PARAMS_DIR = os.path.join(NAV_PKG, 'params')
ALL_MODELS = ('h', 'mh', 'm', 's', 'sm', 'edu')
MARK_Z = 0.05  # drop_detector 표시 높이 (base_footprint, 바닥 + 5 cm)

sys.path.insert(0, os.path.join(NAV_PKG, 'launch'))


def _setup_module():
    pytest.importorskip('launch')
    pytest.importorskip('launch_ros')
    import drop_detection_setup  # noqa: E402
    return drop_detection_setup


def _model_yaml(model):
    with open(os.path.join(PARAMS_DIR, f'navigation_{model}.yaml'), encoding='utf-8') as params_file:
        return yaml.safe_load(params_file)


def _obstacle_layer(params, costmap):
    return params[costmap][costmap]['ros__parameters']['obstacle_layer']


def test_supported_models_are_h_mh_and_s():
    # M 은 카메라가 바닥에서 0.10 m 라 바닥을 4~7° 로 스쳐 넣지 않았다 (drop_detection_setup.py 설명)
    assert set(_setup_module().DROP_DETECTION_MODELS) == {'h', 'mh', 's'}


@pytest.mark.parametrize('model', ['h', 'mh', 's'])
@pytest.mark.parametrize('costmap', ['local_costmap', 'global_costmap'])
def test_costmaps_mark_but_never_clear_with_the_drop_cloud(model, costmap):
    topic = _setup_module().OBSTACLE_TOPIC
    layer = _obstacle_layer(_model_yaml(model), costmap)
    assert 'drop_cloud' in layer['observation_sources'].split()
    source = layer['drop_cloud']
    assert source['topic'] == topic and source['data_type'] == 'PointCloud2'
    assert source['marking'] is True and source['clearing'] is False
    assert float(source['min_obstacle_height']) < MARK_Z < float(source['max_obstacle_height'])


@pytest.mark.parametrize('model', ['h', 'mh', 's'])
def test_collision_monitor_source_is_off_unless_the_overlay_turns_it_on(model):
    """켜진 소스가 조용하면 collision_monitor 가 로봇을 세우므로 모델 YAML 에서는 꺼 둔다"""
    monitor = _model_yaml(model)['collision_monitor']['ros__parameters']
    assert 'drop_cloud' in monitor['observation_sources']
    source = monitor['drop_cloud']
    assert source['type'] == 'pointcloud' and source['topic'] == _setup_module().OBSTACLE_TOPIC
    assert source['enabled'] is False
    assert float(source['min_height']) < MARK_Z < float(source['max_height'])
    # 표시 4 점 x 2 칸(20 cm) 이 정지 다각형 min_points 를 넘어야 한다
    stop = monitor[monitor['polygons'][0]]
    assert stop['action_type'] == 'stop' and int(stop['min_points']) <= 8


def test_overlay_only_enables_the_collision_monitor_source():
    with open(os.path.join(PARAMS_DIR, 'drop_detection', 'enabled.yaml'), encoding='utf-8') as overlay_file:
        overlay = yaml.safe_load(overlay_file)
    assert overlay == {'collision_monitor': {'ros__parameters': {'drop_cloud': {'enabled': True}}}}


@pytest.mark.parametrize('model', ['m', 'sm', 'edu'])
def test_unsupported_models_have_no_drop_source(model):
    monitor = _model_yaml(model)['collision_monitor']['ros__parameters']
    assert 'drop_cloud' not in monitor['observation_sources']


def _resolve(model, requested, installed=True, monkeypatch=None):
    from launch import LaunchContext
    module = _setup_module()
    if monkeypatch is not None:
        monkeypatch.setattr(module, '_installed', lambda package: installed)
    context = LaunchContext()
    context.launch_configurations['params_file'] = os.path.join(PARAMS_DIR, f'navigation_{model}.yaml')
    context.launch_configurations['drop_detection'] = requested
    context.launch_configurations['use_sim_time'] = 'false'
    actions = module.resolve_drop_detection(context, PARAMS_DIR)
    for action in actions:
        if type(action).__name__ == 'SetLaunchConfiguration':
            action.visit(context)
    nodes = [action for action in actions if type(action).__name__ == 'Node']
    return os.path.basename(context.launch_configurations['drop_params_file']), nodes


@pytest.mark.parametrize('model', ['h', 'mh', 's'])
def test_launch_enables_detector_for_supported_models(model, monkeypatch):
    chosen, nodes = _resolve(model, 'true', monkeypatch=monkeypatch)
    assert chosen == 'enabled.yaml' and len(nodes) == 1
    assert _resolve(model, 'false', monkeypatch=monkeypatch) == ('none.yaml', [])


@pytest.mark.parametrize('model', ['m', 'sm', 'edu'])
def test_launch_refuses_models_without_a_floor_seeing_cloud(model, monkeypatch):
    assert _resolve(model, 'true', monkeypatch=monkeypatch) == ('none.yaml', [])


def test_launch_stays_off_when_detector_not_built(monkeypatch):
    assert _resolve('h', 'true', installed=False, monkeypatch=monkeypatch) == ('none.yaml', [])
