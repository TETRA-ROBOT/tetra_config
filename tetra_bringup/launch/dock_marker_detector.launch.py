"""도킹용 카메라 마커 검출기 (ArUco 또는 AR 태그) + 중계 노드.

브링업에는 넣지 않는다. 관제 API 가 도크 검출 방식(dock_detection, 도킹 위치별 설정 포함)이 aruco / ar_track_alvar 일 때만
이 launch 를 띄우고, 다른 방식으로 바꾸면 끈다 (TetraSingleManagement lib/robot/dock-marker-detector.ts).
그래서 방식을 바꿔도 브링업을 다시 띄우지 않고, 안 쓰는 검출기가 카메라 영상을 처리하지 않는다.
AprilTag(apriltag_ros)는 충전기 보호 구역·도킹 버튼도 쓰므로 예전처럼 브링업이 늘 띄운다.

검출기 출력은 tetra_dock_markers marker_relay 가 AprilTag 와 같은 축으로 돌려 TF aruco:<id> / alvar:<id> 와
/dock_markers/<marker>/detections(AprilTagDetectionArray, 번호만)로 낸다. tetra_docking 플러그인은 이것을 태그처럼 쓴다.

인자
  marker       aruco | ar_track_alvar
  model        로봇 모델. 카메라를 고른다 (m·s: 후면 usb_cam, 나머지: 전방 RealSense 컬러)
  marker_size  마커 검은 정사각형 한 변 (m)
"""

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# 모델별 도킹 카메라 (navigation_*.yaml tetra_charging_dock camera_frame 과 같은 카메라)
USB_CAMERA = ('/camera/image_raw', '/camera/camera_info', 'camera')
REALSENSE_COLOR = ('/camera1/color/image_raw', '/camera1/color/camera_info', 'camera1_color_optical_frame')
USB_CAMERA_MODELS = {'m', 's'}


def camera_for_model(model: str) -> tuple:
    """(영상 토픽, camera_info 토픽, 광학 프레임)"""
    return USB_CAMERA if model.lower() in USB_CAMERA_MODELS else REALSENSE_COLOR


# aruco 검출기에 넘기는 왜곡 보정 영상 (rectify 노드 출력)
ARUCO_RECT_IMAGE = '/dock_aruco/image_rect'


def _package_installed(package: str) -> bool:
    try:
        get_package_share_directory(package)
        return True
    except PackageNotFoundError:
        return False


def aruco_nodes(image_topic: str, info_topic: str, camera_frame: str, marker_size: float, rectify: bool = None) -> list:
    """aruco_ros marker_publisher (+ 왜곡 보정).

    aruco_ros 는 camera_info D 가 정확히 4 개일 때만 왜곡 계수를 쓰고, usb_cam·RealSense 의 plumb_bob(5 개)이면
    "length of camera_info D vector is not 4, assuming zero distortion" 경고와 함께 왜곡을 버린다 (2026-12-08 dock_aruco 로그).
    그래서 image_proc rectify_node 로 보정한 영상을 넘기고 image_is_rectified 로 P(보정 영상의 투영)를 쓰게 한다.
    image_proc 가 없으면 예전처럼 원본 영상(왜곡 무시)으로 띄운다.
    """
    if rectify is None:
        rectify = _package_installed('image_proc')
    nodes = []
    detector_image = image_topic
    if rectify:
        nodes.append(Node(
            package='image_proc',
            executable='rectify_node',
            name='dock_aruco_rectify',
            output='screen',
            parameters=[{'interpolation': 1}],
            remappings=[('image', image_topic), ('camera_info', info_topic), ('image_rect', ARUCO_RECT_IMAGE)],
        ))
        detector_image = ARUCO_RECT_IMAGE
    else:
        nodes.append(LogInfo(msg='image_proc 가 없어 ArUco 검출기가 카메라 왜곡을 보정하지 않습니다 (sudo apt install ros-jazzy-image-proc)'))
    nodes.append(Node(
        package='aruco_ros',
        executable='marker_publisher',
        name='dock_aruco',
        output='screen',
        parameters=[{
            'marker_size': marker_size,
            'image_is_rectified': rectify,
            'reference_frame': '',
            'camera_frame': camera_frame,
        }],
        remappings=[('/image', detector_image), ('/camera_info', info_topic)],
    ))
    nodes.append(relay_node('aruco', '/dock_aruco/markers'))
    return nodes


def alvar_nodes(image_topic: str, info_topic: str, marker_size: float) -> list:
    detector = Node(
        package='ar_track_alvar',
        executable='individualMarkersNoKinect',
        name='dock_alvar',
        output='screen',
        parameters=[{
            # ar_track_alvar 는 cm 단위다
            'marker_size': marker_size * 100.0,
            'max_new_marker_error': 0.08,
            'max_track_error': 0.2,
            'max_frequency': 10.0,
            'output_frame': '',
            'cam_image_topic': image_topic,
            'cam_info_topic': info_topic,
        }],
        remappings=[
            ('ar_pose_marker', '/dock_alvar/ar_pose_marker'),
            ('visualization_marker', '/dock_alvar/visualization_marker'),
        ],
    )
    return [detector, relay_node('ar_track_alvar', '/dock_alvar/ar_pose_marker')]


def relay_node(source: str, input_topic: str) -> Node:
    return Node(
        package='tetra_dock_markers',
        executable='marker_relay',
        name='dock_marker_relay',
        output='screen',
        parameters=[{'source': source, 'input_topic': input_topic}],
    )


def launch_setup(context, *args, **kwargs) -> list:
    marker = LaunchConfiguration('marker').perform(context)
    model = LaunchConfiguration('model').perform(context)
    marker_size = float(LaunchConfiguration('marker_size').perform(context))
    image_topic, info_topic, camera_frame = camera_for_model(model)
    if marker == 'aruco':
        return aruco_nodes(image_topic, info_topic, camera_frame, marker_size)
    if marker == 'ar_track_alvar':
        return alvar_nodes(image_topic, info_topic, marker_size)
    raise RuntimeError(f'marker must be aruco or ar_track_alvar, got {marker!r}')


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription([
        DeclareLaunchArgument('marker', default_value='aruco', description='aruco | ar_track_alvar'),
        DeclareLaunchArgument('model', default_value='mh', description='Robot model (chooses the docking camera)'),
        DeclareLaunchArgument('marker_size', default_value='0.1', description='Marker edge length (m)'),
        OpaqueFunction(function=launch_setup),
    ])
