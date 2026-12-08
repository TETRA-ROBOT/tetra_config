"""bringup_common.dual_laser_merger_node 시험 (python3 -m pytest test/test_laser_merger.py).
라이다 외부 보정은 URDF(관제 센서 장착 위치)에만 둔다. 노드 오프셋이 0 이 아니면 지도(/scan_merge)와 센서 장착 위치 화면이 어긋난다."""
import os
import sys

LAUNCH_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'launch')
sys.path.insert(0, LAUNCH_DIR)
import pytest  # noqa: E402
import yaml  # noqa: E402

bringup_common = pytest.importorskip('bringup_common')


def merger_parameters():
    """{이름: 값 문자열}. launch_ros 는 넘긴 dict 를 (TextSubstitution,) 묶음으로 바꿔 들고 있다"""
    from launch import LaunchContext
    context = LaunchContext()
    node = bringup_common.dual_laser_merger_node()
    params = {}
    for entry in node._Node__parameters:
        for key, value in entry.items():
            def text(parts):
                if isinstance(parts, (list, tuple)):
                    return ''.join(text(part) for part in parts)
                return parts.perform(context) if hasattr(parts, 'perform') else str(parts)
            # 문자열 값은 YAML 문서('/scan_merge\n...\n')로 들고 있다
            params[text(key)] = yaml.safe_load(text(value))
    return params


def test_no_calibration_offsets_in_the_merger():
    params = merger_parameters()
    for name in ('laser_1_x_offset', 'laser_1_y_offset', 'laser_1_yaw_offset',
                 'laser_2_x_offset', 'laser_2_y_offset', 'laser_2_yaw_offset'):
        assert float(params[name]) == 0.0, name
    assert params['merged_scan_topic'] == '/scan_merge'


@pytest.mark.parametrize('model', ['h', 'mh'])
def test_h_and_mh_use_the_shared_merger(model):
    with open(os.path.join(LAUNCH_DIR, f'tetra_bringup_{model}.launch.py'), encoding='utf-8') as source:
        text = source.read()
    assert 'dual_laser_merger_node()' in text
    # 예제 런치(뒤 라이다 -4 cm, 컴포넌트 컨테이너)를 다시 포함하지 않는다
    assert "'/demo_laser_merger.launch.py'" not in text
