"""dock_marker_detector.launch.py 시험 (python3 -m pytest test/test_dock_marker_detector.py).
aruco_ros 는 camera_info D 가 4 개가 아니면 왜곡을 버리므로 보정한 영상을 넘기는지 본다."""
import importlib.util
import os

import pytest

pytest.importorskip('launch_ros')
LAUNCH_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'launch', 'dock_marker_detector.launch.py')
spec = importlib.util.spec_from_file_location('dock_marker_detector', LAUNCH_FILE)
detector = importlib.util.module_from_spec(spec)
spec.loader.exec_module(detector)


def _text(substitutions) -> str:
    return ''.join(part.text for part in substitutions)


def _remaps(node) -> dict:
    return {_text(source): _text(target) for source, target in node._Node__remappings}


def test_aruco_reads_rectified_image_when_image_proc_exists():
    nodes = detector.aruco_nodes('/camera/image_raw', '/camera/camera_info', 'camera', 0.1, rectify=True)
    rectify, aruco, relay = nodes
    assert rectify.node_package == 'image_proc' and rectify.node_executable == 'rectify_node'
    assert _remaps(rectify)['image'] == '/camera/image_raw'
    assert _remaps(rectify)['image_rect'] == detector.ARUCO_RECT_IMAGE
    assert _remaps(aruco)['/image'] == detector.ARUCO_RECT_IMAGE
    assert _remaps(aruco)['/camera_info'] == '/camera/camera_info'
    assert relay.node_executable == 'marker_relay'


def test_aruco_falls_back_to_raw_image_without_image_proc():
    nodes = detector.aruco_nodes('/camera1/color/image_raw', '/camera1/color/camera_info', 'camera1_color_optical_frame', 0.1, rectify=False)
    aruco = [node for node in nodes if getattr(node, 'node_executable', None) == 'marker_publisher'][0]
    assert _remaps(aruco)['/image'] == '/camera1/color/image_raw'


def test_camera_per_model():
    assert detector.camera_for_model('m')[0] == '/camera/image_raw'
    assert detector.camera_for_model('MH')[0] == '/camera1/color/image_raw'
