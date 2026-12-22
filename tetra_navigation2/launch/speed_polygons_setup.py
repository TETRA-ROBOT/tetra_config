"""collision_monitor 정지 다각형을 속도에 맞춰 잘게 나눈다 (2026-12-22). navigation_launch.py 가 부른다.

왜: 모델 YAML 의 앞 정지 다각형 forward_fast 는 0.45 ~ 2.0 m/s 를 한 칸으로 덮고, 크기는 1.0 m/s 정지거리에 맞춰져 있다.
  - 1.0 m/s 보다 빠르면 정지거리보다 짧아 안전하지 않다 (관제가 1.0 으로 묶어 둔 까닭).
  - 0.45 ~ 1.0 m/s 에서는 필요보다 길어, 목표 앞 설비가 들어와 로봇이 선 채로 Failed to make progress 로 끝났다 (실기 M 2026-12-22).
collision_monitor 는 명령 속도로 다각형을 고르므로, 칸을 잘게 나누면 정지 영역이 속도를 따라 늘고 준다.

어떻게: 모델 YAML 의 forward_fast 앞 끝을 1.0 m/s 설계값으로 보고, 같은 식으로 각 칸 위 속도의 정지거리를 더한다.
  앞 끝(v) = forward_fast 앞 끝 - 정지거리(1.0) + 정지거리(v)
  정지거리(v) = v * 0.238 s(스캔 주기 + 처리 지연) + v^2 / (2 * 1.5 m/s^2) + v * 0.025 s
  1.5 m/s^2 는 바퀴 드라이버 정지 램프(30 Hz, 주기당 0.05 m/s, tetra_wheel_driver motion_guard.hpp RampLinear)다.
  모델 YAML 의 forward_creep(0.15)·forward_slow(0.45)·forward_fast(1.0) 모두 이 식으로 1 cm 안에서 맞는다 (test/test_speed_polygons.py).
  뒤 끝·폭·회전 범위는 forward_fast 그대로다. 0.45 m/s 아래 칸(손으로 맞춘 creep·slow)은 건드리지 않는다.
감속(slowdown) 다각형은 맨 위 앞 칸이 2.0 m/s 보다 낮게 끝나면(1.5) 2.0 까지 늘린다: 덮지 않는 속도에서는 직전 다각형이 남는다.

관제(TetraSingleManagement lib/robot/drive-profile)가 같은 식으로 앞 여유 거리를 재 명령 속도를 먼저 줄인다. 식을 바꾸면 두 곳을 같이 고친다.
"""
import math
import os
import tempfile
from typing import Dict, List, Optional, Tuple

import yaml
from launch.actions import SetLaunchConfiguration
from launch.substitutions import LaunchConfiguration

# 정지거리 식의 상수 (모델 YAML collision_monitor 주석의 MH 식, 관제 drive-profile 과 같은 값)
REACTION_S = 0.238
EXTRA_S = 0.025
WHEEL_STOP_DECEL = 1.5
# forward_fast 가 맞춰진 속도
DESIGN_SPEED = 1.0
# 1.0 m/s 위·아래 칸 경계 (m/s). 맨 위는 바퀴 드라이버 max_linear_velocity
BAND_EDGES = (0.45, 0.6, 0.8, 1.0, 1.25, 1.5, 1.75, 2.0)
TOP_SPEED = BAND_EDGES[-1]
FAST_BAND = 'forward_fast'


def stopping_distance(speed: float) -> float:
    """@return 정지 명령부터 설 때까지 가는 거리 (m)"""
    return speed * REACTION_S + speed * speed / (2.0 * WHEEL_STOP_DECEL) + speed * EXTRA_S


def _parse_points(points) -> List[List[float]]:
    return yaml.safe_load(points) if isinstance(points, str) else points


def _format_points(points: List[List[float]]) -> str:
    return '[' + ', '.join(f'[{x:.2f}, {y:.3f}]' for x, y in points) + ']'


def _band_name(low: float, high: float) -> str:
    return f'forward_{low:.2f}_{high:.2f}'.replace('.', '_')


def _ceil_cm(value: float) -> float:
    # 부동소수 꼬리로 1 cm 올라가지 않게 0.1 mm 아래는 버린다
    return math.ceil(round(value, 4) * 100.0) / 100.0


def fast_bands(fast: dict) -> Dict[str, dict]:
    """forward_fast 한 칸을 BAND_EDGES 칸들로 나눈다. @return 칸 이름 -> 칸 파라미터"""
    points = _parse_points(fast['points'])
    front = max(x for x, _ in points)
    rear = min(x for x, _ in points)
    half_width = max(abs(y) for _, y in points)
    base = front - stopping_distance(DESIGN_SPEED)
    bands: Dict[str, dict] = {}
    for low, high in zip(BAND_EDGES, BAND_EDGES[1:]):
        band_front = _ceil_cm(base + stopping_distance(high))
        bands[_band_name(low, high)] = {
            'points': _format_points([[band_front, half_width], [band_front, -half_width], [rear, -half_width], [rear, half_width]]),
            'linear_min': low,
            'linear_max': high,
            'theta_min': fast.get('theta_min', -2.0),
            'theta_max': fast.get('theta_max', 2.0),
        }
    return bands


def _extend_top_forward(polygon: dict) -> Dict[str, dict]:
    """맨 위 앞 칸이 TOP_SPEED 보다 낮게 끝나면 그 칸들을 TOP_SPEED 까지 늘린다. @return 바꾼 칸"""
    names = polygon.get('velocity_polygons') or []
    top = max((float(polygon[name]['linear_max']) for name in names if name in polygon), default=TOP_SPEED)
    if top >= TOP_SPEED:
        return {}
    return {name: {'linear_max': TOP_SPEED} for name in names if name in polygon and float(polygon[name]['linear_max']) == top}


def speed_polygon_overrides(collision_monitor_params: dict) -> Tuple[dict, List[str]]:
    """@return (collision_monitor ros__parameters 에 덧씌울 값, 알림 줄)"""
    overrides: dict = {}
    notes: List[str] = []
    for name in collision_monitor_params.get('polygons') or []:
        polygon = collision_monitor_params.get(name) or {}
        if polygon.get('type') != 'velocity_polygon':
            continue
        bands = polygon.get('velocity_polygons') or []
        if polygon.get('action_type') == 'stop' and FAST_BAND in bands and FAST_BAND in polygon:
            generated = fast_bands(polygon[FAST_BAND])
            at = bands.index(FAST_BAND)
            overrides[name] = {'velocity_polygons': bands[:at] + list(generated) + bands[at + 1:], **generated}
            fronts = ', '.join(f'{band["linear_max"]:.2f}->{_parse_points(band["points"])[0][0]:.2f}' for band in generated.values())
            notes.append(f'{name}: {FAST_BAND} split by speed (m/s -> front m) {fronts}')
            continue
        extended = _extend_top_forward(polygon)
        if extended:
            overrides[name] = extended
            notes.append(f'{name}: {", ".join(extended)} linear_max -> {TOP_SPEED}')
    return overrides, notes


def _collision_monitor_params(params_path: str) -> Optional[dict]:
    with open(params_path, encoding='utf-8') as params_file:
        params = yaml.safe_load(params_file) or {}
    return ((params.get('collision_monitor') or {}).get('ros__parameters')) or None


def resolve_speed_polygons(context, none_file: str) -> List:
    """speed_polygons_params_file 을 정한다: 모델 YAML 로 만든 덧씌울 파일, 만들 것이 없으면 none.yaml"""
    params_path = LaunchConfiguration('params_file').perform(context)
    monitor = _collision_monitor_params(params_path)
    overrides, notes = speed_polygon_overrides(monitor) if monitor else ({}, [])
    if not overrides:
        return [SetLaunchConfiguration('speed_polygons_params_file', none_file)]
    stem = os.path.splitext(os.path.basename(params_path))[0]
    # 한 PC 에 로봇 여럿(도메인별)일 수 있어 파일 이름에 프로세스 번호를 붙인다
    out_path = os.path.join(tempfile.gettempdir(), f'tetra_speed_polygons_{stem}_{os.getpid()}.yaml')
    with open(out_path, 'w', encoding='utf-8') as out_file:
        yaml.safe_dump({'collision_monitor': {'ros__parameters': overrides}}, out_file, sort_keys=False)
    for note in notes:
        print(f'[navigation_launch] speed polygons: {note}')
    return [SetLaunchConfiguration('speed_polygons_params_file', out_path)]
