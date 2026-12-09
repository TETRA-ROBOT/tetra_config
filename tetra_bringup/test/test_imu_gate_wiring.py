"""IMU 를 EKF 에 쓰는 모든 모델이 정지 중 회전을 0 으로 바꾸는 게이트를 거치는지 (tetra_util/tetra_imu_gate).

게이트 없이 imu/data 를 바로 받으면 서 있는 동안 자이로 영점 오차가 방향으로 쌓인다 (실기 H 2026-12-09 약 -16°/h).
"""

from pathlib import Path

import pytest
import yaml

PACKAGE = Path(__file__).resolve().parents[1]
GATED_MODELS = ['m', 'h', 'mh', 's', 'sm']


def _ekf_parameters(model: str) -> dict:
    with open(PACKAGE / 'params' / f'ekf_{model}.yaml', encoding='utf-8') as stream:
        return yaml.safe_load(stream)['ekf_filter_node']['ros__parameters']


@pytest.mark.parametrize('model', GATED_MODELS)
def test_ekf_reads_gated_imu(model: str) -> None:
    assert _ekf_parameters(model)['imu0'] == 'imu/data_gated'


@pytest.mark.parametrize('model', GATED_MODELS)
def test_bringup_starts_the_gate(model: str) -> None:
    source = (PACKAGE / 'launch' / f'tetra_bringup_{model}.launch.py').read_text(encoding='utf-8')
    assert 'imu_standstill_gate_node()' in source
    assert 'imu_gate_node,' in source


def test_edu_ekf_does_not_use_imu() -> None:
    # EDU 는 바퀴 방향만 써서 게이트가 필요 없다. IMU 를 켜면 게이트도 같이 넣어야 한다
    assert 'imu0' not in _ekf_parameters('edu')
