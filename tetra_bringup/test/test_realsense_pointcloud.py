"""bringup_common.realsense_pointcloud_arguments 시험 (python3 -m pytest test/test_realsense_pointcloud.py).
관제 지도 '실제 색' 보기(pointcloud_color_mode=rgb)는 점구름의 rgb 필드가 있어야 한다."""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'launch'))
import pytest  # noqa: E402

bringup_common = pytest.importorskip('bringup_common')


def test_color_on_adds_rgb_texture_and_keeps_untextured_points():
    args = bringup_common.realsense_pointcloud_arguments('true', 'true')
    assert args['pointcloud.stream_filter'] == '2'
    # 컬러 시야 밖 깊이 점도 남아 STVL·RTAB-Map·MoveIt 이 받는 xyz 점은 예전과 같다
    assert args['pointcloud.allow_no_texture_points'] == 'true'


def test_color_off_is_xyz_only_like_before():
    assert bringup_common.realsense_pointcloud_arguments('true', 'false')['pointcloud.stream_filter'] == '0'


def test_launch_configuration_becomes_expression():
    from launch import LaunchContext
    from launch.substitutions import LaunchConfiguration
    context = LaunchContext()
    context.launch_configurations['c'] = 'false'
    value = bringup_common.realsense_texture_filter(LaunchConfiguration('c'))
    assert value.perform(context) == '0'
    context.launch_configurations['c'] = 'true'
    assert value.perform(context) == '2'


# --- M·S (2026-12-09): 점구름을 H·MH 와 같은 값으로 기본으로 켜고, Nav2 STVL 에는 realsense_nav_cloud 로만 넣는다 ---
import importlib.util  # noqa: E402

import yaml  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
LAUNCH_DIR = os.path.join(HERE, '..', 'launch')
NAV_PARAMS = os.path.join(HERE, '..', '..', 'tetra_navigation2', 'params')


def _context(**configurations: str):
    from launch import LaunchContext
    context = LaunchContext()
    context.launch_configurations.update(configurations)
    return context


def _launch_entities(model: str) -> list:
    """모델 브링업의 LaunchDescription 최상위 항목 (빌드·설치된 센서 패키지가 없으면 건너뜀)."""
    from ament_index_python.packages import PackageNotFoundError
    spec = importlib.util.spec_from_file_location(
        f'bringup_{model}', os.path.join(LAUNCH_DIR, f'tetra_bringup_{model}.launch.py'))
    module = importlib.util.module_from_spec(spec)
    try:
        spec.loader.exec_module(module)
        return module.generate_launch_description().entities
    except PackageNotFoundError as missing:
        pytest.skip(f'패키지 없음: {missing}')


def _defaults(entities: list) -> dict:
    from launch.actions import DeclareLaunchArgument
    # 앞 인자를 기본값으로 쓰는 인자(M emg_releases_servo = use_ultrasonic)가 있어 순서대로 채운다
    context = _context()
    for entity in entities:
        if isinstance(entity, DeclareLaunchArgument):
            context.launch_configurations[entity.name] = ''.join(
                str(part.perform(context)) for part in entity.default_value)
    return context.launch_configurations


@pytest.mark.parametrize('model', ['m', 's'])
def test_m_and_s_bringups_publish_the_cloud_by_default(model: str) -> None:
    defaults = _defaults(_launch_entities(model))
    assert defaults['realsense_pointcloud'] == 'true'
    assert defaults['realsense_pointcloud_color'] == 'true'
    assert defaults['realsense_nav_cloud'] == 'false'
    if model == 'm':
        assert defaults['use_realsense'] == 'true'


@pytest.mark.parametrize('model', ['m', 's'])
def test_m_and_s_include_realsense_with_the_shared_pointcloud_arguments(model: str) -> None:
    from launch.actions import IncludeLaunchDescription
    includes = [entity for entity in _launch_entities(model) if isinstance(entity, IncludeLaunchDescription)]
    camera = [entity for entity in includes
              if dict(entity.launch_arguments).get('decimation_filter.enable') is not None]
    assert len(camera) == 1
    arguments = dict(camera[0].launch_arguments)
    assert arguments['depth_module.depth_profile'] == '640x480x15' and arguments['clip_distance'] == '4.0'


def test_nav_cloud_filter_runs_only_when_asked() -> None:
    actions = bringup_common.realsense_camera_actions()
    nav_filter = actions[1]
    defaults = {'realsense_pointcloud': 'true', 'realsense_nav_cloud': 'false'}
    assert not nav_filter.condition.evaluate(_context(**defaults))
    assert nav_filter.condition.evaluate(_context(**{**defaults, 'realsense_nav_cloud': 'true'}))
    assert not nav_filter.condition.evaluate(
        _context(realsense_pointcloud='false', realsense_nav_cloud='true'))


@pytest.mark.parametrize('model', ['m', 's'])
def test_m_and_s_costmaps_do_not_read_the_display_cloud(model: str) -> None:
    """켜진 점구름이 바로 STVL 장애물이 되면 M·S 주행이 실기 확인 없이 바뀐다"""
    with open(os.path.join(NAV_PARAMS, f'navigation_{model}.yaml'), encoding='utf-8') as params_file:
        params = yaml.safe_load(params_file)
    layer = params['local_costmap']['local_costmap']['ros__parameters']['stvl_layer']
    topics = [layer[source]['topic'] for source in layer['observation_sources'].split()]
    assert bringup_common.REALSENSE_POINTCLOUD_TOPIC not in topics
    assert bringup_common.REALSENSE_NAV_CLOUD_TOPIC in topics
