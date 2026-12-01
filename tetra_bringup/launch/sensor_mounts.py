"""관리자가 조정한 센서 장착 위치·방향을 URDF 에 끼워 넣는다 (관제 관리자 설정 → 센서 장착 위치).

센서를 URDF 값대로 딱 맞게 달기 어려워서, 로봇마다 PERSISTENT_DIR/sensor_mounts.json 에 관절 origin 을 따로 둔다.
브링업이 URDF 를 만든 직후 이 값을 넣어 처음부터 모든 노드가 맞는 TF 를 받는다 (robot_state_publisher_node, rb10_arm.launch.py).
관제 API 는 실행 중에 같은 규칙으로 robot_state_publisher 의 robot_description 파라미터를 바꾼다
(TetraSingleManagement tetra-single-api/src/lib/robot/sensor-mounts/sensor-mount-urdf.ts). 두 구현을 같이 고친다.

파일 모양: {"version": 1, "joints": {"<관절 이름>": {"base": {"xyz": [3], "rpy": [3]}, "xyz": [3], "rpy": [3]}}}
  base = 저장할 때의 URDF 기본값. URDF 기본값이 그 사이에 바뀌었으면(모델을 바꿨거나 URDF 를 고쳤으면) 낡은 값이라 넣지 않는다.
바꾼 관절 앞에는 기본값을 주석으로 남긴다. 실행 중 URDF 가 이미 바뀐 상태여도 API 가 원래 값으로 되돌릴 수 있게 하려는 것이다:
  <!-- tetra-sensor-mount joint="laser_flag" default-xyz="0.38013 -0.38013 0.15182" default-rpy="0 0 -0.78539815" -->
"""
import json
import math
import os
import re
from typing import Dict, List, Optional, Tuple

# usb_camera.launch.py 와 같은 규칙: 실행 스크립트·관제 API 가 PERSISTENT_DIR 로 정하고, 없을 때만 기본값
DEFAULT_PERSISTENT_DIR = '/home/tetra/tetra_integration/persistent'
MOUNTS_FILE_NAME = 'sensor_mounts.json'
# 기본값이 같다고 볼 허용 오차 (URDF 의 소수 자리 표기 차이만 넘긴다)
BASE_TOLERANCE_M = 1e-4
BASE_TOLERANCE_RAD = 1e-4

Origin = Tuple[List[float], List[float]]


def mounts_file_path() -> str:
    return os.path.join(os.environ.get('PERSISTENT_DIR') or DEFAULT_PERSISTENT_DIR, MOUNTS_FILE_NAME)


def load_sensor_mounts(path: Optional[str] = None) -> Dict[str, dict]:
    """저장된 관절별 값. 파일이 없거나 깨졌으면 빈 값 (브링업은 기본 URDF 로 뜬다)."""
    try:
        with open(path or mounts_file_path(), 'r', encoding='utf-8') as file:
            data = json.load(file)
    except (OSError, ValueError):
        return {}
    joints = data.get('joints') if isinstance(data, dict) else None
    return joints if isinstance(joints, dict) else {}


def _numbers(text: Optional[str]) -> List[float]:
    values = [float(part) for part in (text or '0 0 0').split()]
    return values if len(values) == 3 else [0.0, 0.0, 0.0]


def _vector(value: object) -> Optional[List[float]]:
    if not isinstance(value, list) or len(value) != 3:
        return None
    try:
        numbers = [float(item) for item in value]
    except (TypeError, ValueError):
        return None
    return numbers if all(math.isfinite(item) for item in numbers) else None


def _close(first: Origin, second: Origin) -> bool:
    return (all(abs(a - b) <= BASE_TOLERANCE_M for a, b in zip(first[0], second[0]))
            and all(abs(a - b) <= BASE_TOLERANCE_RAD for a, b in zip(first[1], second[1])))


def _format(values: List[float]) -> str:
    return ' '.join(f'{value:.10g}' for value in values)


def _mask_comments(text: str) -> str:
    """XML 주석을 같은 길이의 공백으로 가린다. 찾은 위치를 원본에 그대로 쓰려는 것이다.

    xacro 결과에는 주석으로 남긴 옛 origin 이 진짜 origin 앞에 있을 수 있다 (SM laser_flag 의 <!--<origin .../>-->).
    가리지 않으면 그 주석을 기본값으로 읽고, 고칠 때도 주석 안을 고쳐 실제 URDF 에는 반영되지 않는다.
    """
    return re.sub(r'<!--.*?-->', lambda match: ' ' * len(match.group(0)), text, flags=re.DOTALL)


def _joint_block(urdf: str, joint: str) -> Optional[re.Match]:
    """주석 밖의 관절. 돌려준 match 의 위치는 원본 urdf 에도 맞다 (내용은 가린 문자열이므로 원본에서 잘라 쓴다)."""
    pattern = r'(<joint\b[^>]*\bname="' + re.escape(joint) + r'"[^>]*>)(.*?)(</joint>)'
    return re.search(pattern, _mask_comments(urdf), re.DOTALL)


def _origin_tag(urdf: str, block: re.Match) -> Optional[Tuple[int, int]]:
    """관절 안 첫 <origin> (주석 밖)의 원본 위치."""
    origin = re.search(r'<origin\b[^>]*/?>', block.group(2))
    if origin is None:
        return None
    start = block.start(2) + origin.start()
    return start, start + len(origin.group(0))


def _attribute(tag: str, name: str) -> Optional[str]:
    match = re.search(r'\b' + name + r'="([^"]*)"', tag)
    return match.group(1) if match else None


def joint_origin(urdf: str, joint: str) -> Optional[Origin]:
    """URDF 의 그 관절 origin. 관절이 없으면 None, origin 이 없으면 0."""
    block = _joint_block(urdf, joint)
    if block is None:
        return None
    span = _origin_tag(urdf, block)
    if span is None:
        return [0.0, 0.0, 0.0], [0.0, 0.0, 0.0]
    tag = urdf[span[0]:span[1]]
    return _numbers(_attribute(tag, 'xyz')), _numbers(_attribute(tag, 'rpy'))


def comment_defaults(urdf: str) -> Dict[str, Origin]:
    """앞서 넣은 주석의 기본값 (관절 이름 → origin)."""
    defaults = {}
    for match in re.finditer(r'<!--\s*tetra-sensor-mount\s+([^>]*?)-->', urdf):
        body = match.group(1)
        joint = _attribute(body, 'joint')
        if joint:
            defaults[joint] = (_numbers(_attribute(body, 'default-xyz')), _numbers(_attribute(body, 'default-rpy')))
    return defaults


def set_joint_origin(urdf: str, joint: str, origin: Origin, default: Origin) -> str:
    """관절 origin 을 바꾸고 바로 앞에 기본값 주석을 둔다 (있으면 고친다)."""
    urdf = re.sub(r'<!--\s*tetra-sensor-mount\s+joint="' + re.escape(joint) + r'"[^>]*?-->\s*', '', urdf)
    block = _joint_block(urdf, joint)
    if block is None:
        return urdf
    attributes = f'xyz="{_format(origin[0])}" rpy="{_format(origin[1])}"'
    span = _origin_tag(urdf, block)
    if span is None:
        urdf = urdf[:block.start(2)] + f'<origin {attributes}/>' + urdf[block.start(2):]
    else:
        # <origin ...></origin> 꼴이면 여는 태그만 바꾼다
        closing = '/>' if urdf[span[0]:span[1]].endswith('/>') else '>'
        urdf = urdf[:span[0]] + f'<origin {attributes}{closing}' + urdf[span[1]:]
    comment = (f'<!-- tetra-sensor-mount joint="{joint}" default-xyz="{_format(default[0])}" '
               f'default-rpy="{_format(default[1])}" -->\n  ')
    return urdf[:block.start()] + comment + urdf[block.start():]


def apply_sensor_mounts(urdf: str, mounts: Dict[str, dict]) -> Tuple[str, List[str], List[str]]:
    """저장된 값을 URDF 에 넣는다.

    returns: (URDF, 넣은 관절, 기본값이 바뀌어 넣지 않은 관절)
    """
    defaults = comment_defaults(urdf)
    applied, stale = [], []
    for joint, entry in sorted(mounts.items()):
        current = joint_origin(urdf, joint)
        if current is None or not isinstance(entry, dict):
            continue
        default = defaults.get(joint, current)
        base = entry.get('base') if isinstance(entry.get('base'), dict) else {}
        base_xyz, base_rpy = _vector(base.get('xyz')), _vector(base.get('rpy'))
        xyz, rpy = _vector(entry.get('xyz')), _vector(entry.get('rpy'))
        if None in (base_xyz, base_rpy, xyz, rpy):
            continue
        if not _close((base_xyz, base_rpy), default):
            stale.append(joint)
            continue
        urdf = set_joint_origin(urdf, joint, (xyz, rpy), default)
        applied.append(joint)
    return urdf, applied, stale


def apply_saved_sensor_mounts(urdf: str) -> str:
    """브링업용: 저장 파일을 읽어 넣고 결과를 로그로 남긴다."""
    urdf, applied, stale = apply_sensor_mounts(urdf, load_sensor_mounts())
    if applied:
        print(f'[sensor_mounts] adjusted sensor mounts from {mounts_file_path()}: {", ".join(applied)}')
    if stale:
        print(f'[sensor_mounts] WARNING: URDF default changed, saved mount ignored for: {", ".join(stale)} '
              '(관리자 설정 → 센서 장착 위치에서 다시 맞추세요)')
    return urdf
