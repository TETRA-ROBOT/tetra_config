"""속도별 정지 다각형 (tetra_navigation2/launch/speed_polygons_setup.py) 시험.

python3 -m pytest tetra_bringup/test/test_speed_polygons.py (ROS 2 Jazzy 를 source 한 셸, tetra_config 폴더에서)
"""
import os
import sys

import pytest
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
NAV_PKG = os.path.normpath(os.path.join(HERE, '..', '..', 'tetra_navigation2'))
PARAMS_DIR = os.path.join(NAV_PKG, 'params')
ALL_MODELS = ('h', 'mh', 'm', 's', 'sm', 'edu')

sys.path.insert(0, os.path.join(NAV_PKG, 'launch'))


def _setup():
    pytest.importorskip('launch')
    import speed_polygons_setup  # noqa: E402
    return speed_polygons_setup


def _monitor(model):
    with open(os.path.join(PARAMS_DIR, f'navigation_{model}.yaml'), encoding='utf-8') as params_file:
        return yaml.safe_load(params_file)['collision_monitor']['ros__parameters']


def _front(points):
    return max(x for x, _ in (yaml.safe_load(points) if isinstance(points, str) else points))


def _merged(monitor, overrides):
    merged = dict(monitor)
    for name, values in overrides.items():
        merged[name] = {**monitor.get(name, {}), **values}
    return merged


def test_formula_matches_hand_made_m_bands():
    # 모델 YAML 의 손으로 잡은 M 칸 (creep 0.15, slow 0.45, fast 1.0) 이 같은 식에서 나왔다
    setup = _setup()
    monitor = _monitor('m')
    halt = monitor['VelocityPolygonHalt']
    base = _front(halt['forward_fast']['points']) - setup.stopping_distance(1.0)
    for band, speed in (('forward_creep', 0.15), ('forward_slow', 0.45)):
        assert abs(base + setup.stopping_distance(speed) - _front(halt[band]['points'])) < 0.015


@pytest.mark.parametrize('model', ALL_MODELS)
def test_stop_polygon_is_split_and_contiguous(model):
    setup = _setup()
    monitor = _monitor(model)
    overrides, _ = setup.speed_polygon_overrides(monitor)
    stop_names = [n for n in monitor['polygons'] if monitor[n].get('type') == 'velocity_polygon'
                  and monitor[n].get('action_type') == 'stop' and 'forward_fast' in (monitor[n].get('velocity_polygons') or [])]
    assert stop_names, f'{model}: no stop polygon with forward_fast'
    merged = _merged(monitor, overrides)
    for name in stop_names:
        polygon = merged[name]
        assert 'forward_fast' not in polygon['velocity_polygons']
        fast = monitor[name]['forward_fast']
        fast_front = _front(fast['points'])
        generated = [b for b in polygon['velocity_polygons'] if b.startswith('forward_') and b in overrides[name]]
        previous_max, previous_front = None, 0.0
        for band in generated:
            values = polygon[band]
            if previous_max is not None:
                assert values['linear_min'] == previous_max
            front = _front(values['points'])
            assert front >= previous_front
            if values['linear_max'] == 1.0:
                assert abs(front - fast_front) <= 0.011  # 1.0 m/s 칸 = 예전 forward_fast
            previous_max, previous_front = values['linear_max'], front
        assert polygon[generated[0]]['linear_min'] == fast['linear_min']
        assert previous_max == setup.TOP_SPEED


@pytest.mark.parametrize('model', ALL_MODELS)
def test_every_velocity_polygon_covers_forward_to_top_speed(model):
    # 덮지 않는 속도에서는 직전 다각형이 남는다 (CONTEXT 8)
    setup = _setup()
    monitor = _monitor(model)
    overrides, _ = setup.speed_polygon_overrides(monitor)
    merged = _merged(monitor, overrides)
    for name in merged['polygons']:
        polygon = merged[name]
        if polygon.get('type') != 'velocity_polygon':
            continue
        tops = [float(polygon[b]['linear_max']) for b in polygon['velocity_polygons'] if b in polygon]
        assert max(tops) >= setup.TOP_SPEED, f'{model} {name}'


def test_override_file_round_trips(tmp_path, monkeypatch):
    setup = _setup()
    overrides, notes = setup.speed_polygon_overrides(_monitor('m'))
    assert notes
    out = tmp_path / 'o.yaml'
    out.write_text(yaml.safe_dump({'collision_monitor': {'ros__parameters': overrides}}))
    loaded = yaml.safe_load(out.read_text())['collision_monitor']['ros__parameters']
    bands = loaded['VelocityPolygonHalt']['velocity_polygons']
    assert 'forward_creep' in bands and 'forward_1_00_1_25' in bands
    assert isinstance(loaded['VelocityPolygonHalt']['forward_1_00_1_25']['points'], str)
