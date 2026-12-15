"""2D 라이다 마스크 노드(tetra_util/tetra_scan_mask) 연결 시험 (python3 -m pytest test/test_lidar_mask_wiring.py).

마스크 노드는 주행·지도가 이미 보던 토픽을 바꾸지 않는 자리에 끼운다 (구역이 없으면 그대로 넘긴다).
관제 API 는 노드를 이름 끝 laser_mask 로 찾아 regions_json 을 넣는다 (TetraSingleManagement lib/robot/lidar-masks/).
"""
import json
import os
import sys
from pathlib import Path

import pytest

PACKAGE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE / 'launch'))

# 모델 → 런치에 있어야 할 lidar_mask_node(...) 호출
EXPECTED_CALLS = {
    'm': ["lidar_mask_node('front_laser_mask', '/scan', '/scan_masked', model='m')"],
    'h': ["lidar_mask_node('front_laser_mask', '/scan_front', '/scan_front_masked')",
          "lidar_mask_node('rear_laser_mask', '/scan_rear', '/scan_rear_masked')"],
    'mh': ["lidar_mask_node('front_laser_mask', '/scan_front', '/scan_front_masked')",
           "lidar_mask_node('rear_laser_mask', '/scan_rear', '/scan_rear_masked')"],
    's': ["lidar_mask_node('front_laser_mask', '/scan', '/scan_masked')"],
    'sm': ["lidar_mask_node('laser_mask', '/scan_unmasked', '/scan')"],
    'edu': ["lidar_mask_node('laser_mask', '/scan_unmasked', '/scan')"],
}


def _source(model: str) -> str:
    return (PACKAGE / 'launch' / f'tetra_bringup_{model}.launch.py').read_text(encoding='utf-8')


@pytest.mark.parametrize('model', sorted(EXPECTED_CALLS))
def test_bringup_starts_mask_nodes(model: str) -> None:
    source = _source(model)
    for call in EXPECTED_CALLS[model]:
        assert call in source


@pytest.mark.parametrize('model', ['h', 'mh'])
def test_shadow_filters_read_masked_scans(model: str) -> None:
    source = _source(model)
    assert "shadow_filter('front', '/scan_front_masked', '/scan_filtered_1')" in source
    assert "shadow_filter('rear', '/scan_rear_masked', '/scan_filtered_2')" in source


def test_m_and_s_shadow_filters_follow_the_mask() -> None:
    assert "remappings=[('scan', '/scan_masked'), ('scan_filtered', '/scan_filtered')]" in _source('m')
    assert "('scan', '/scan_masked'), ('scan_filtered', '/scan_filtered')" in _source('s')
    # M 의 예전 laser_filters 빔 마스크는 노드로 바뀌었다 (같은 이름이 둘이면 관제 노드 상태가 '확인 불가')
    assert 'laser_ghost_mask_m.yaml' not in _source('m')


@pytest.mark.parametrize('model', ['sm', 'edu'])
def test_pointcloud_scan_goes_through_the_mask(model: str) -> None:
    assert "('scan', '/scan_unmasked')" in _source(model)


def test_m_default_region_file_is_valid() -> None:
    data = json.loads((PACKAGE / 'params' / 'lidar_masks_default_m.json').read_text(encoding='utf-8'))
    assert data['frame'] == 'base_link'
    assert len(data['regions']) == 1
    points = data['regions'][0]['points']
    assert 3 <= len(points) <= 32
    # 전방 SICK 오검출 자리 (base_link 약 x 0.30, y -0.24) 를 둘러싼다
    xs = [point[0] for point in points]
    ys = [point[1] for point in points]
    assert min(xs) < 0.30 < max(xs) and min(ys) < -0.24 < max(ys)


def test_mask_node_reads_the_persistent_file(monkeypatch: pytest.MonkeyPatch, tmp_path: Path) -> None:
    lidar_masks = pytest.importorskip('lidar_masks')
    monkeypatch.setenv('PERSISTENT_DIR', str(tmp_path))
    assert lidar_masks.lidar_masks_file_path() == os.path.join(str(tmp_path), 'lidar_masks.json')
