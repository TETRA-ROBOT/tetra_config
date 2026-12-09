"""TETRA 브링업 공용: 모델과 상관없이 같은 노드(URDF 발행, 조이스틱, rosbridge, 위치 발행, EKF, 후면 카메라 + AprilTag)를 만든다.

모델별 launch 파일 10개가 이 블록들을 각자 복사해 갖고 있었다. 한 곳만 고치고 나머지를 빠뜨리는 일이 실제로 있었다:
apriltag 의 undistort_corners 가 tetra_bringup_m 에만 들어가고, 같은 카메라를 쓰는 tetra_3d_bringup 에는 빠졌다 (2026-11-16 고침).

모델마다 다른 것(센서, 직렬 포트, xacro 폴더·인자, EKF 파라미터 파일)은 각 launch 파일이 인자로 넘긴다.
쓰는 법은 tetra_serial_ports.py 와 같다: launch 파일에서 sys.path 에 이 폴더를 넣고 import 한다.
"""

import os
from typing import Dict, List, Optional

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import Action
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.some_substitutions_type import SomeSubstitutionsType
from launch.substitutions import (
    Command, LaunchConfiguration, PathJoinSubstitution, PythonExpression,
)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

from sensor_mounts import apply_saved_sensor_mounts
# 조이스틱 노드는 joy_profile 에 따라 고르므로 따로 둔다. 모델 런치는 예전처럼 bringup_common 에서 가져간다
from joystick_launch import joy_profile_parameter, joystick_node  # noqa: F401

ROSBRIDGE_PORT = 9090


def use_sim_time_argument() -> DeclareLaunchArgument:
    """robot_state_publisher·joint_state_publisher 가 읽는 use_sim_time 인자. 두 노드보다 앞에 넣는다."""
    return DeclareLaunchArgument('use_sim_time', default_value='false')


def joint_state_publisher_node(source_list: list[str] | None = None) -> Node:
    """바퀴·캐스터 관절 값을 0 으로 발행한다.

    바퀴·캐스터는 돌아가는 관절(continuous)이라 관절 값이 없으면 robot_state_publisher 가 그 링크의 TF 를 내지 못한다.
    /joint_states 를 내는 노드가 없어 RViz RobotModel 이 "No transform from [base_l_wheel_link] ..." 오류를 냈다.
    휠 드라이버는 바퀴 각도를 내지 않으므로 0 으로 고정해 발행한다 (모델을 그리기 위한 값이고 주행 계산에는 쓰지 않는다)

    Args:
        source_list: 실제 관절 값을 받을 JointState 토픽 (예: MH 리프트·팬틸트 '/module_joint_states'). 받은 관절은 0 대신 그 값을 낸다
    """
    parameters = {'use_sim_time': LaunchConfiguration('use_sim_time')}
    if source_list:
        parameters['source_list'] = source_list
    return Node(
        package='joint_state_publisher',
        executable='joint_state_publisher',
        name='joint_state_publisher',
        output='screen',
        parameters=[parameters],
    )


def robot_state_publisher_node(
    xacro_folder: Optional[str] = None,
    xacro_arguments: Optional[Dict[str, SomeSubstitutionsType]] = None,
    description_as_string: bool = False,
) -> OpaqueFunction:
    """URDF 를 xacro 로 만들어 TF 를 발행한다.

    관리자가 조정한 센서 장착 위치(PERSISTENT_DIR/sensor_mounts.json, sensor_mounts.py)를 xacro 결과에 넣어서 띄운다.
    그래서 xacro 를 런치 시점에 실행하고(OpaqueFunction) 문자열로 넘긴다. description_as_string 은 예전 호출과 맞추려고 남겼다
    (문자열로 넘기면 늘 str 로 못박는다).

    xacro_folder: tetra_description/urdf 아래 모델 폴더 ('tetraDS', 'tetra_s', 'tetra_mh' 등). None 이면 urdf/tetra.xacro (M 몸체)
    xacro_arguments: xacro 인자 {이름: 값}. 값은 문자열이나 LaunchConfiguration (예: {'m_rear_sonar': LaunchConfiguration('use_ultrasonic')})
    description_as_string: xacro 결과를 문자열로 못박는다. 그냥 두면 launch 가 YAML 로 읽으려 해서, URDF 주석에 ': ' 가 들어가면
        'Unable to parse ... as yaml' 로 브링업 전체가 뜨지 않는다 (EDU)
    """
    xacro_path = ['urdf', xacro_folder, 'tetra.xacro'] if xacro_folder else ['urdf', 'tetra.xacro']
    xacro_command = ['xacro ', PathJoinSubstitution([FindPackageShare('tetra_description'), *xacro_path])]
    for argument_name, argument_value in (xacro_arguments or {}).items():
        xacro_command += [f' {argument_name}:=', argument_value]
    del description_as_string  # 이제 늘 문자열로 넘긴다 (아래 ParameterValue)

    def launch_setup(context) -> List[Node]:
        urdf = apply_saved_sensor_mounts(Command(xacro_command).perform(context))
        return [Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[{
                'use_sim_time': LaunchConfiguration('use_sim_time'),
                # URDF 주석에 ': ' 가 있으면 YAML 로 읽다가 브링업이 안 뜬다 (EDU). 문자열로 못박는다
                'robot_description': ParameterValue(urdf, value_type=str),
            }],
        )]

    return OpaqueFunction(function=launch_setup)


# 관제 API 가 /ros/cam 으로 이 포트의 스트림을 중계하고, /ros/isValidCam 은 이 노드가 떠 있어야 메뉴에 카메라 버튼을 띄운다
WEB_VIDEO_SERVER_PORT = 8080


def web_video_server_node() -> Node:
    """카메라 영상을 웹 관제에 MJPEG 로 내준다. 보는 사람이 있을 때만 인코딩한다.

    예전에는 모델 launch 마다 따로 적어 H·S·SM 에는 빠져 있었고(메뉴에 카메라 버튼이 안 보임),
    MH 는 8081 로 띄워 API(8080)가 영상을 못 받았다.
    """
    return Node(
        package='web_video_server',
        executable='web_video_server',
        output='screen',
        parameters=[{'quality': 1, 'port': WEB_VIDEO_SERVER_PORT}],
    )


def rosbridge_nodes(max_message_size: Optional[int] = None) -> List[Node]:
    """rosbridge 웹소켓(9090)과 rosapi.

    max_message_size: 한 메시지의 최대 크기(바이트). None 이면 rosbridge 기본값을 쓴다 (M·MH 만 10 MB 로 올려 쓴다)
    """
    rosbridge_parameters = {'port': ROSBRIDGE_PORT}
    if max_message_size is not None:
        rosbridge_parameters['max_message_size'] = max_message_size
    return [
        Node(
            package='rosbridge_server',
            executable='rosbridge_websocket',
            output='screen',
            parameters=[rosbridge_parameters],
        ),
        Node(
            package='rosapi',
            executable='rosapi_node',
            output='screen',
        ),
    ]


def robot_pose_publisher_node() -> Node:
    """웹 관제가 로봇 위치로 쓰는 /footprint 를 TF(map/odom → base_footprint)에서 발행한다."""
    return Node(package='tetra_bringup', executable='robot_pose_publisher.py', name='robot_pose_publisher', output='screen')


def ekf_node(params_file_name: str) -> Node:
    """휠 오도메트리 + IMU 융합.

    params_file_name: tetra_bringup/params 안의 모델별 파일 이름 (예: 'ekf_m.yaml')
    """
    return Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        output='screen',
        parameters=[os.path.join(get_package_share_directory('tetra_bringup'), 'params', params_file_name)],
        arguments=['--ros-args', '--log-level', 'error'],
        # 예전 launch 파일마다 주석으로 남아 있던 줄: remappings=[('/odometry/filtered', '/odom')]
    )


def imu_standstill_gate_node() -> Node:
    """imu/data → imu/data_gated. 바퀴가 서 있는 동안 IMU 회전 속도를 0 으로 바꿔 자이로 영점 오차로 EKF 방향이 흐르지 않게 한다.

    밀어 돌림·들어 옮김·바퀴 헛돎처럼 큰 회전(2°/s 또는 10 초에 2° 넘음)은 그대로 넘긴다 (tetra_util/tetra_imu_gate/gate.py).
    EKF 파라미터의 imu0 를 imu/data_gated 로 바꾼 모델(M·H·MH·S·SM)에서 넣는다. EDU 는 EKF 가 IMU 를 쓰지 않는다.
    """
    return Node(
        package='tetra_imu_gate',
        executable='imu_standstill_gate',
        name='imu_standstill_gate',
        output='screen',
    )


def usb_camera_include() -> IncludeLaunchDescription:
    """후면 usb_cam 을 로봇별 카메라 보정 파일로 띄운다 (usb_camera.launch.py)."""
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [get_package_share_directory('tetra_bringup'), '/launch/usb_camera.launch.py']),
    )


def usb_camera_apriltag_include(undistort_corners: bool = False) -> IncludeLaunchDescription:
    """usb_cam 영상(/camera/image_raw)에서 AprilTag 를 찾는다 (apriltag_detection.launch.py).

    undistort_corners: 태그 모서리의 렌즈 왜곡을 보정한 뒤 자세를 구한다. M 후면 usb_cam 은 왜곡(k1 0.17)이 커서,
        보정 전 영상 그대로 자세를 구하면 태그가 중앙을 벗어날수록 yaw 가 휘어 후진 도킹 중 목표가 로봇 회전을 따라 돌았다 (2026-11-10 실기)
    """
    source = PythonLaunchDescriptionSource(
        [get_package_share_directory('apriltag_ros'), '/launch/apriltag_detection.launch.py'])
    if not undistort_corners:
        return IncludeLaunchDescription(source)
    return IncludeLaunchDescription(source, launch_arguments={'undistort_corners': 'true'}.items())


def usb_camera_with_apriltag(undistort_corners: bool = False) -> List[IncludeLaunchDescription]:
    """후면 usb_cam 과 그 영상의 AprilTag 검출. 같은 카메라를 쓰는 launch 가 왜곡 보정 여부를 한 인자로 정하게 묶었다."""
    return [usb_camera_include(), usb_camera_apriltag_include(undistort_corners)]


def persistent_dir() -> str:
    """로봇별 저장소. 실행 스크립트(start_real_robot.sh)와 관제 API 가 환경 변수 PERSISTENT_DIR 로 정한다 (usb_camera.launch.py 와 같은 규칙)."""
    return os.environ.get('PERSISTENT_DIR') or '/home/tetra/tetra_integration/persistent'


def lidar_dock_detector_node(params_file_name: str) -> Node:
    """2D 스캔에서 스테이션의 도킹 마커(V 자 홈)를 찾아 /vdock/detected_pose 로 낸다 (line_docking_detector).

    관제 옵션 dock_detection 이 lidar 일 때 도킹 플러그인(tetra_docking)이 AprilTag 대신 이 자세를 쓴다.
    태그 모드에서는 아무도 쓰지 않지만, 옵션을 바꿀 때 브링업을 다시 띄우지 않게 항상 띄운다.
    Nav2 기본 검출 토픽(detected_dock_pose)은 쓰지 않는다: SimpleChargingDock 이 그 토픽을 받으면 태그 모드의 검출을 덮어쓴다.

    params_file_name: tetra_bringup/params 의 모델 기본값. 스테이션마다 홈 모양이 다를 수 있어
    PERSISTENT_DIR/docking/vdock.yaml 이 있으면 그 값을 위에 덮는다 (노드 이름 vdock_detector 아래에 쓴다).
    """
    params = [os.path.join(get_package_share_directory('tetra_bringup'), 'params', params_file_name)]
    robot_override = os.path.join(persistent_dir(), 'docking', 'vdock.yaml')
    if os.path.isfile(robot_override):
        params.append(robot_override)
    return Node(
        package='line_docking_detector',
        executable='line_detector_node',
        name='vdock_detector',
        output='screen',
        parameters=params,
        remappings=[
            ('docking_target_pose', '/vdock/detected_pose'),
            ('line_detection_markers', '/vdock/markers'),
        ],
    )


def realsense_apriltag_node(detector_parameters: Optional[Dict[str, object]] = None) -> Node:
    """RealSense 컬러 영상(/camera1/color/image_raw)에서 36h11, 0.1 m 태그를 찾는다.

    공용 apriltag_detection.launch.py 는 usb_cam(/camera/image_raw)을 구독해 RealSense 영상을 받지 못한다.
    전방 RealSense 로 도킹하는 모델(MH, SM, EDU)이 이 노드를 직접 띄운다.

    detector_parameters: 검출기 추가 파라미터 (예: {'detector.decimate': 1.0})
    """
    return Node(
        package='apriltag_ros',
        executable='apriltag_node',
        name='apriltag_node',
        output='screen',
        parameters=[{'family': '36h11', 'size': 0.1, **(detector_parameters or {})}],
        remappings=[
            ('/image_rect', '/camera1/color/image_raw'),
            ('/camera_info', '/camera1/color/camera_info'),
        ],
    )


# RealSense 점구름 (realsense2_camera pointcloud 필터가 ~/depth/color/points 로 낸다. 노드 이름 camera1, 네임스페이스 없음)
REALSENSE_POINTCLOUD_TOPIC = '/camera1/depth/color/points'


# 점구름 색: rs_launch pointcloud.stream_filter 값 (rs2_stream: 0 = 없음(xyz 만), 2 = 컬러)
REALSENSE_TEXTURE_NONE = '0'
REALSENSE_TEXTURE_COLOR = '2'


def realsense_texture_filter(color: SomeSubstitutionsType) -> SomeSubstitutionsType:
    """색을 입힐지(true|false)를 rs_launch pointcloud.stream_filter 값으로 바꾼다."""
    if isinstance(color, str):
        return REALSENSE_TEXTURE_COLOR if color.strip().lower() == 'true' else REALSENSE_TEXTURE_NONE
    return PythonExpression([
        f"'{REALSENSE_TEXTURE_COLOR}' if '", color, f"'.strip().lower() == 'true' else '{REALSENSE_TEXTURE_NONE}'"])


def realsense_pointcloud_arguments(enable: SomeSubstitutionsType = 'true',
                                   color: SomeSubstitutionsType = 'true') -> Dict[str, SomeSubstitutionsType]:
    """rs_launch.py 에 넘길 점구름 인자. Nav2 장애물(STVL)·RTAB-Map 3D 매핑·MoveIt·관제 지도 3D 점구름이 이 구름을 쓴다.

    - 깊이 640x480 을 15 Hz 로 받고 decimation 4 로 160x120(최대 19,200 점)으로 줄인다. costmap 칸(5 cm)보다 촘촘하다
      (3 m 에서 점 간격 약 2.8 cm). 깊이를 줄이지 않으면 30 Hz x 30만 점이라 CPU·DDS 부담이 크다.
    - color(기본 true, 브링업 인자 realsense_pointcloud_color): 컬러 영상으로 점마다 `rgb`(FLOAT32 자리에 B·G·R 바이트) 필드를 붙인다.
      관제 지도의 '실제 색' 보기(옵션 pointcloud_color_mode=rgb)가 쓴다. 2026-12-07 전에는 xyz 만이었다.
      allow_no_texture_points=true 라 컬러 시야 밖 깊이 점도 그대로 남는다(색 0,0,0): xyz 소비자(STVL·RTAB-Map·MoveIt)가 받는 점은 예전과 같다.
      비용: 점 하나 12 → 16 바이트(최대 19,200 점 x 15 Hz = 3.5 → 4.6 MB/s, 구독자가 있을 때만), 점마다 텍스처 좌표 한 번 찾기.
      컬러 스트림(AprilTag 도킹)은 이미 켜져 있어 더 켜는 스트림은 없다. 문제가 되면 realsense_pointcloud_color:=false 로 예전대로.
    - 4 m 넘는 깊이는 버린다(clip_distance). D455 는 4 m 에서 오차가 약 8 cm 라 장애물로 쓰지 않고, 점 수만 늘린다.
    - 메시지는 구독자가 있을 때만 만든다 (pointcloud_filter.cpp). 프레임은 camera1_depth_optical_frame.
    - decimation 은 발행되는 깊이 영상(/camera1/depth/image_rect_raw)도 160x120 으로 줄인다. 깊이 영상을 쓰는 곳은 없다.
    """
    return {
        # rs_launch.py 가 인자로 받지 않는 decimation 배율(4)은 이 파일로 넘긴다
        'config_file': os.path.join(get_package_share_directory('tetra_bringup'), 'params', 'realsense_pointcloud.yaml'),
        'pointcloud.enable': enable,
        'pointcloud.stream_filter': realsense_texture_filter(color),
        'pointcloud.stream_index_filter': '0',
        'pointcloud.allow_no_texture_points': 'true',
        'pointcloud.ordered_pc': 'false',
        'depth_module.depth_profile': '640x480x15',
        'decimation_filter.enable': enable,
        'clip_distance': '4.0',
    }


# Nav2 장애물용 RealSense 점구름 (realsense_nav_cloud_node). navigation_mh.yaml STVL realsense_cloud 가 이 토픽을 본다
REALSENSE_NAV_CLOUD_TOPIC = '/camera1/depth/color/points_nav'
# 이보다 가까운 깊이(광학축 z)는 Nav2 장애물로 표시하지 않는다. STVL 이 지우는 절두체의 최소 거리(navigation_mh.yaml min_z)와 같게 둔다:
# 그 안쪽에 찍힌 점은 지울 수도 없어 시야를 벗어날 때까지(voxel_decay 3 s) 남는다
REALSENSE_NAV_MIN_DEPTH_M = 0.4


def realsense_nav_cloud_node(condition: Optional[object] = None) -> Node:
    """RealSense 점구름에서 카메라가 잴 수 없는 가까운 점을 뺀 Nav2 장애물용 구름을 낸다 (pcl_ros PassThrough).

    D455 는 0.4 m 안쪽 깊이를 제대로 재지 못한다. 도킹 마지막 구간에서 카메라가 충전기에 0.3 m 까지 다가가면 그 거리의
    잘못된 깊이가 충전기 앞 빈 바닥에 장애물로 찍혀, 도킹 제어기의 충돌 검사가 멈췄다 (실기 MH 2026-11-30 ~ 12-01:
    STVL 을 넣은 11-25 뒤 도킹 10번 중 실패 5번이 모두 'Collision detected', 그 전 25번은 0번).
    관제 지도 3D 점구름·MoveIt 은 원래 토픽(/camera1/depth/color/points)을 그대로 본다.
    받는 쪽(Nav2)이 없으면 입력도 구독하지 않는다 (pcl_ros Filter 의 지연 구독).
    """
    return Node(
        package='pcl_ros',
        executable='filter_passthrough_node',
        name='realsense_nav_cloud_filter',
        output='screen',
        parameters=[{
            # 점구름 프레임은 camera1_depth_optical_frame 이라 z 가 깊이다
            'filter_field_name': 'z',
            'filter_limit_min': REALSENSE_NAV_MIN_DEPTH_M,
            # 먼 쪽은 드라이버 clip_distance(4 m)가 이미 자른다 (PassThrough 기본 최대 1 m 를 덮는다)
            'filter_limit_max': 10.0,
            'filter_limit_negative': False,
            'keep_organized': False,
        }],
        remappings=[('input', '/camera1/depth/color/points'), ('output', REALSENSE_NAV_CLOUD_TOPIC)],
        condition=condition,
    )


def realsense_pointcloud_launch_arguments() -> List[DeclareLaunchArgument]:
    """M·S 브링업의 RealSense 점구름 인자 (H·MH 와 같은 이름·기본값, realsense_nav_cloud 만 M·S 용).

    realsense_nav_cloud 기본 false: navigation_{m,s}.yaml 의 STVL 은 /camera1/depth/color/points_nav 를 보는데,
    점구름을 켠 2026-12-09 에 그 구름은 내지 않았다. M·S STVL 값(높이 0.03·0.1 m, voxel_min_points 0, 지우는 절두체 0.03·0.1 m 부터)은
    RealSense 로 실기 시험한 적이 없고, MH 는 같은 구름이 도킹 충돌 검사를 멈춘 일이 있다 (realsense_nav_cloud_node 설명).
    그래서 관제 지도·턱 감지용으로만 켜고 Nav2 장애물은 실기에서 확인한 뒤 이 인자로 켠다.
    """
    return [
        DeclareLaunchArgument('realsense_pointcloud', default_value='true',
                              description='RealSense 점구름 /camera1/depth/color/points (160x120, 15 Hz, 4 m 까지)'),
        DeclareLaunchArgument('realsense_pointcloud_color', default_value='true',
                              description='점구름에 컬러 rgb 필드 (관제 지도 실제 색 보기). false 면 xyz 만'),
        DeclareLaunchArgument('realsense_nav_cloud', default_value='false',
                              description='Nav2 STVL 장애물용 구름 /camera1/depth/color/points_nav 도 낸다 (M·S 실기 확인 뒤)'),
    ]


def realsense_camera_actions(use_realsense: SomeSubstitutionsType = 'true') -> List[Action]:
    """앞 RealSense(camera1) + 점구름(realsense_pointcloud_arguments) + 켤 때만 Nav2 장애물 구름 (M·S).

    realsense_pointcloud_launch_arguments() 의 인자를 읽는다. use_realsense: 카메라 자체를 띄울지 (M 의 use_realsense 인자).
    """
    from launch.conditions import IfCondition  # 이 함수만 쓴다

    camera = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare('realsense2_camera'), 'launch', 'rs_launch.py'])),
        launch_arguments=realsense_pointcloud_arguments(
            LaunchConfiguration('realsense_pointcloud'), LaunchConfiguration('realsense_pointcloud_color')).items(),
        condition=IfCondition(use_realsense),
    )
    nav_cloud_on = IfCondition(PythonExpression([
        "'", use_realsense, "'.lower() == 'true' and '",
        LaunchConfiguration('realsense_pointcloud'), "'.lower() == 'true' and '",
        LaunchConfiguration('realsense_nav_cloud'), "'.lower() == 'true'"]))
    return [camera, realsense_nav_cloud_node(condition=nav_cloud_on)]


def _package_installed(package: str) -> bool:
    try:
        get_package_share_directory(package)
        return True
    except PackageNotFoundError:
        return False


def depth_point_cloud_xyz_node(
    depth_image_topic: str,
    points_topic: str,
    name: str,
    condition: Optional[object] = None,
) -> Action:
    """깊이 영상(16UC1 mm 또는 32FC1 m)과 같은 폴더의 camera_info 로 점구름(xyz)을 만든다 (depth_image_proc point_cloud_xyz).

    camera_info 는 image_transport 규칙대로 영상 토픽 옆의 camera_info 를 받는다 (remap 으로 바꿀 수 없다).
    구독자가 없으면 깊이 영상도 구독하지 않는다 (depth_image_proc 의 지연 연결).
    depth_image_proc 가 없으면 경고만 남기고 이 노드를 뺀다: 없는 패키지 하나로 브링업 전체가 "package not found" 로 멈췄다.
    package.xml 에 넣지 않은 까닭: 넣으면 그 패키지가 없는 로봇의 현장 업데이트가 rosdep 검사에서 멈춘다 (sudo 로 설치해야 함).
    """
    if not _package_installed('depth_image_proc'):
        return LogInfo(
            msg=f'depth_image_proc 가 없어 {name}({points_topic}) 를 띄우지 않습니다. '
                'sudo apt install ros-jazzy-depth-image-proc 로 설치하세요',
            condition=condition,
        )
    return Node(
        package='depth_image_proc',
        executable='point_cloud_xyz_node',
        name=name,
        output='screen',
        parameters=[{'queue_size': 2}],
        remappings=[('image_rect', depth_image_topic), ('points', points_topic)],
        condition=condition,
    )


def dual_laser_merger_node() -> Node:
    """앞·뒤 SICK 라이다(/scan_filtered_1·2)를 laser_merge 프레임의 /scan_merge 하나로 합친다 (H·MH 공용).

    외부 보정(장착 위치)은 URDF 에만 둔다(관리자 설정 → 센서 장착 위치가 고치는 곳). 노드의 laser_*_offset 을 쓰면
    관제의 센서 장착 위치 화면(원본 스캔 + URDF)과 지도(/scan_merge)가 그만큼 다르게 보인다.
    H 는 2026-12-08 까지 예제 런치(demo_laser_merger.launch.py, 뒤 라이다 -4 cm)를 그대로 띄워 두 화면이 4 cm 어긋났다.
    """
    return Node(
        package='dual_laser_merger',
        executable='dual_laser_merger_node',
        name='dual_laser_merger',
        output='screen',
        parameters=[{
            'laser_1_topic': '/scan_filtered_1',
            'laser_2_topic': '/scan_filtered_2',
            'merged_scan_topic': '/scan_merge',
            'target_frame': 'laser_merge',
            # 앞·뒤 스캔은 최대 33 ms 차이로 짝지어진다. 도는 중(0.8 rad/s)에는 1.5° 어긋나므로 odom 으로 같은 시각에 맞춘다
            # (dual_laser_merger fixed_frame, 0002 패치 필요)
            'fixed_frame': 'odom',
            'laser_1_x_offset': 0.0,
            'laser_1_y_offset': 0.0,
            'laser_1_yaw_offset': 0.0,
            # 뒤 라이다를 laser_link2 x 로 -4 cm 옮기던 값은 이 로봇에서 앞 라이다와 3.4 cm 어긋나게 만들었다
            # (2026-11-20 정지 스캔 ICP: URDF 만 쓰면 겹치는 벽 차이 6 mm, -0.04 를 넣으면 34 mm). 외부 보정은 URDF 에 둔다
            'laser_2_x_offset': 0.0,
            'laser_2_y_offset': 0.0,
            'laser_2_yaw_offset': 0.0,
            # odom 움직임 보정은 스캔 시각의 odom TF 를 이 시간만큼 기다린다. 0.01 이면 EKF TF 가 10~20 ms 늦을 때마다
            # 'extrapolation into the future' 로 합친 스캔을 버려 /scan_merge 가 15 Hz → 12 Hz 로 줄었다 (2026-11-24 맵핑 중 초당 1.6 번).
            # 같은 값이 앞·뒤 스캔 짝짓기 벌점(ApproximateTime age penalty)이라 표준 기본값 0.1 로 둔다
            'tolerance': 0.1,
            'queue_size': 1000,
            'angle_increment': 0.005818,  # 0.333 deg = SICK TiM5xx 해상도. 0.001 이면 6284칸 중 85% 가 inf 라 AMCL max_beams 60 이 유효 빔 7개만 쓴다
            'scan_time': 0.067,
            'range_min': 0.01,
            'range_max': 20.0,
            'min_height': -1.0,
            'max_height': 1.0,
            'angle_min': -3.141592654,
            'angle_max': 3.141592654,
            'inf_epsilon': 1.0,
            'use_inf': True,
            'allowed_radius': 0.45,
            'enable_shadow_filter': False,
            'enable_average_filter': False,
        }],
    )


def model_bringup_include(model: str) -> IncludeLaunchDescription:
    """모델의 2D 브링업(tetra_bringup_<model>.launch.py) 전체. 명령줄 인자는 그대로 그 런치에 간다.

    3D 브링업이 이것에 MID-360 만 더한다. 예전 3D 브링업은 2D 를 복사한 뒤 갈라져
    MH 에 뒤 라이다·dual_laser_merger·herkulex 가 없고(collision_monitor 가 늘 정지, AMCL 스캔 없음),
    SM 에 R270 대신 SICK·Cyglidar 를 띄우고, 모두 web_video_server 가 없었다.
    """
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('tetra_bringup'), 'launch', f'tetra_bringup_{model}.launch.py')),
    )


def livox_mid360_include() -> IncludeLaunchDescription:
    """Livox MID-360 3D 라이다 (/livox/lidar, 프레임 livox_frame). 3D 매핑 엔진(RTAB-Map 리복스·LIO-SAM)이 쓴다."""
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('livox_ros_driver2'), 'launch_ROS2', 'MID360_launch.py')),
    )
