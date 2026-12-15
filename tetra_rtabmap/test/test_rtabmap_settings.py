"""rtabmap_settings 시험 (tetra_rtabmap 폴더에서 python3 -m pytest test/test_rtabmap_settings.py).
값 하나로 지도가 통째로 비거나(법선) 로봇과 지도가 어긋난(바퀴 /odom) 적이 있어 묶어 둔다."""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'launch'))
import pytest  # noqa: E402

settings = pytest.importorskip('rtabmap_settings')


def _as_dict(arguments: list) -> dict:
    assert len(arguments) % 2 == 0
    return dict(zip(arguments[0::2], arguments[1::2]))


@pytest.mark.parametrize('sensor', ['livox', 'realsense'])
def test_scans_are_stored_without_normals_so_octomap_keeps_the_grid(sensor):
    # 법선이 붙은 점구름은 RTAB-Map 0.23 OctoMap 이 지역 격자를 버려 /map 이 비었다 (2026-12-15 M 녹화 재생)
    arguments = _as_dict(settings.core_arguments(settings.sensor_profile(sensor)))
    assert arguments['Mem/LaserScanNormalK'] == '0'
    # 점-면 ICP 는 맞출 때 법선을 계산한다
    assert arguments['Icp/PointToPlane'] == 'true'
    assert int(arguments['Icp/PointToPlaneK']) > 0


def test_registration_is_icp_without_unused_visual_settings():
    arguments = _as_dict(settings.core_arguments(settings.sensor_profile('realsense')))
    assert arguments['Reg/Strategy'] == '1'
    assert 'Vis/MinInliers' not in arguments


def test_odometry_comes_from_the_ekf_tf_not_the_wheel_topic():
    params = settings.node_parameters(settings.sensor_profile('realsense'), True, '/tmp/x.db', False)
    assert params['odom_frame_id'] == 'odom'
    assert params['frame_id'] == 'base_footprint'


def test_grid_uses_the_cloud_with_ray_tracing():
    params = settings.node_parameters(settings.sensor_profile('realsense'), True, '/tmp/x.db', False)
    assert params['Grid/Sensor'] == '0'
    assert params['Grid/RayTracing'] == 'true'
    assert params['Grid/MaxGroundHeight'] == '0.05'
    # 3 m 밖 RealSense 바닥 잡음(±0.12 m)이 0.05 m 바닥 높이를 넘어 낮은 장애물로 찍힌다
    assert float(params['Grid/RangeMax']) <= 3.0


def test_mapping_and_localization_memory_modes():
    profile = settings.sensor_profile('livox')
    mapping = settings.node_parameters(profile, True, '/tmp/x.db', False)
    localization = settings.node_parameters(profile, False, '/tmp/x.db', True)
    assert (mapping['Mem/IncrementalMemory'], mapping['Mem/InitWMWithAllNodes']) == ('true', 'false')
    assert (localization['Mem/IncrementalMemory'], localization['Mem/InitWMWithAllNodes']) == ('false', 'true')
    assert localization['use_sim_time'] is True


def test_unknown_sensor_is_rejected():
    with pytest.raises(RuntimeError):
        settings.sensor_profile('kinect')
