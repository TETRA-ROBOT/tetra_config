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
