"""2D 라이다 마스크 노드 (tetra_util/tetra_scan_mask): 관리자가 그린 몸체 좌표 다각형 안의 스캔 점을 NaN 으로 지운다.

구역은 로봇별 PERSISTENT_DIR/lidar_masks.json (관제 관리자 설정 → 라이다 마스크가 쓴다, 옵션 아님: 옵션은 /info 로 통째로 나간다).
노드가 뜰 때 직접 읽는다(respawn 뒤에도 마지막 저장값). 파일이 없으면 모델 기본 파일(params/lidar_masks_default_<model>.json)을 쓴다.
관제는 저장하면서 같은 JSON 을 노드 파라미터 regions_json 으로 넣어 재시작 없이 바로 바꾼다. 구역이 없으면 스캔을 그대로 넘긴다.
관제가 노드를 이름 끝(laser_mask)으로 찾으므로 이름은 <위치>_laser_mask 또는 laser_mask 로 둔다.
"""
import os
from typing import Optional

from ament_index_python.packages import get_package_share_directory
from launch_ros.actions import Node

# sensor_mounts.py·usb_camera.launch.py 와 같은 규칙: 실행 스크립트·관제 API 가 PERSISTENT_DIR 로 정하고, 없을 때만 기본값
DEFAULT_PERSISTENT_DIR = '/home/tetra/tetra_integration/persistent'
MASKS_FILE_NAME = 'lidar_masks.json'


def lidar_masks_file_path() -> str:
    return os.path.join(os.environ.get('PERSISTENT_DIR') or DEFAULT_PERSISTENT_DIR, MASKS_FILE_NAME)


def default_masks_file(model: str) -> str:
    """모델 기본 구역 파일. 없는 모델은 빈 문자열 (구역 없음)."""
    path = os.path.join(get_package_share_directory('tetra_bringup'), 'params', f'lidar_masks_default_{model}.json')
    return path if os.path.exists(path) else ''


def lidar_mask_node(name: str, scan_topic: str, masked_topic: str, model: Optional[str] = None) -> Node:
    """scan_topic → masked_topic. 구역은 base_link 기준 (관제 센서 장착 위치 겹쳐 보기와 같은 프레임).

    @param name - 노드 이름 (front_laser_mask, rear_laser_mask, laser_mask)
    @param model - 모델 기본 구역 파일을 고를 모델 (m 만 있다). None 이면 기본 구역 없음
    """
    return Node(
        package='tetra_scan_mask',
        executable='scan_mask',
        name=name,
        output='screen',
        # 이 노드가 죽으면 그 뒤의 필터·costmap·지도 라이다가 모두 멈춘다
        respawn=True,
        respawn_delay=1.0,
        remappings=[('scan', scan_topic), ('scan_masked', masked_topic)],
        parameters=[{
            'base_frame': 'base_link',
            'regions_file': lidar_masks_file_path(),
            'default_regions_file': default_masks_file(model) if model else '',
        }],
    )
