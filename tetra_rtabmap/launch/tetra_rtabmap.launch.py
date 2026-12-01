from launch import LaunchDescription
from ament_index_python.packages import get_package_share_directory
from launch.actions import DeclareLaunchArgument, OpaqueFunction, TimerAction, IncludeLaunchDescription
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch.launch_description_sources import PythonLaunchDescriptionSource

import os
import rclpy
from rclpy.node import Node as RclpyNode
from rtabmap_msgs.srv import PublishMap


def call_publish_map_service(context):
    rclpy.init()
    node = RclpyNode('publish_map_client')

    client = node.create_client(PublishMap, '/rtabmap/publish_map')

    if not client.wait_for_service(timeout_sec=10.0):
        node.get_logger().error('Service /rtabmap/publish_map not available')
        rclpy.shutdown()
        return []

    request = PublishMap.Request()
    request.global_map = True
    request.optimized = False
    request.graph_only = False

    future = client.call_async(request)
    rclpy.spin_until_future_complete(node, future, timeout_sec=10.0)

    if future.result() is not None:
        node.get_logger().info('PublishMap service called successfully')
    else:
        node.get_logger().error('Failed to call PublishMap service')

    node.destroy_node()
    rclpy.shutdown()

    return []


# 센서마다 다른 값. livox 는 예전 값 그대로다 (3D 브링업 MID360).
# realsense: H·MH 전방 D455 점구름(/camera1/depth/color/points). 4 m 에서 끊고(브링업 clip_distance) 시야가 87° 라
# ICP 복셀·대응 거리를 줄이고 격자 거리를 4 m 로 둔다. 바닥 높이 0.5 m(리복스 값)면 낮은 장애물이 바닥이 되어 0.05 m 로 둔다
SENSOR_PROFILES = {
    'livox': {
        'Icp/VoxelSize': '0.15',
        'Icp/MaxCorrespondenceDistance': '1',
        'Grid/RangeMax': '15.0',
        'Grid/MaxGroundHeight': '0.5',
    },
    'realsense': {
        'Icp/VoxelSize': '0.05',
        'Icp/MaxCorrespondenceDistance': '0.15',
        'Grid/RangeMax': '4.0',
        'Grid/MaxGroundHeight': '0.05',
    },
}


def launch_setup(context, *args, **kwargs):
    use_sim_time_str = LaunchConfiguration('use_sim_time').perform(context).lower()
    use_sim_time = (use_sim_time_str == 'true')
    lidar_topic = LaunchConfiguration('lidar_topic').perform(context)
    imu_topic = LaunchConfiguration('imu_topic').perform(context)
    sensor = LaunchConfiguration('sensor').perform(context)
    if sensor not in SENSOR_PROFILES:
        raise RuntimeError(f"unknown sensor '{sensor}' (livox | realsense)")
    profile = SENSOR_PROFILES[sensor]
    mapping = LaunchConfiguration('mapping').perform(context).lower()
    # 예전에는 이 줄이 없어 런치가 늘 NameError 로 끝났다 (웹 관제 3D 매핑·위치 추정이 뜨지 않음)
    db_name = LaunchConfiguration('db_name').perform(context)
    persistent_maps_dir = os.environ.get('TETRA_MAPS_DIR', '/home/tetra/tetra_integration/persistent/maps')
    os.makedirs(persistent_maps_dir, exist_ok=True)
    db_path = os.path.join(persistent_maps_dir, f'{db_name}.db')
    if mapping == 'false' and not os.path.isfile(db_path):
        legacy_path = f'/home/tetra/.ros/{db_name}.db'
        if os.path.isfile(legacy_path):
            db_path = legacy_path

    incremental_memory = 'true' if mapping == 'true' else 'false'
    initwmwithallnodes = 'false' if mapping == 'true' else 'true'

    if mapping == 'true':
        rviz_config_file = 'rtabmap_mapping.rviz'
    else:
        rviz_config_file = 'tetra_3d_navigation2.rviz'

    rviz_config_dir = os.path.join(
        get_package_share_directory('tetra_rtabmap'),
        'rviz',
        rviz_config_file
    )

    rtabmap_arguments = ['--udb', db_path]

    if mapping == 'false':
        if not os.path.isfile(db_path):
            raise RuntimeError(f"Map file not found at {db_path}")

    rtabmap_arguments.extend([
        'Mem/NotLinkedNodesKept', 'false',
        'Mem/STMSize', '30',
        'Mem/LaserScanNormalK', '20',
        'Optimizer/Strategy','1', # 1: g2o / 2: GTSAM 
        'Icp/VoxelSize', profile['Icp/VoxelSize'],
        'Icp/PointToPlaneK', '20',
        'Icp/PointToPlaneRadius', '0',
        'Icp/PointToPlane', 'true',
        'Icp/Iterations', '10',
        'Icp/Epsilon', '0.001',
        'Icp/MaxTranslation', '0.5', #3.0
        'Icp/MaxRotation', '0.5', #0.78
        'Icp/MaxCorrespondenceDistance', profile['Icp/MaxCorrespondenceDistance'],
        'Icp/Strategy', '1',
        'Icp/OutlierRatio', '0.7',
        'Icp/CorrespondenceRatio', '0.2',
        'Rtabmap/DetectionRate', '10.0',
        'Vis/MaxFeatures', '0', #add...not used 3D images..
        'Vis/MinInliers', '0', #add...not used 3D images..
    ])

    rtabmap_util = Node(
        package='rtabmap_util',
        executable='point_cloud_assembler',
        output='screen',
        parameters=[{
            'max_clouds': 20,
            'assembling_time': 0.1,
            'fixed_frame_id': 'map',
            'use_sim_time': use_sim_time,
        }]
    )

    rtabmap_slam = Node(
        package='rtabmap_slam',
        executable='rtabmap',
        output='screen',
        parameters=[{
            'frame_id': 'base_footprint',
            'subscribe_depth': False,
            'subscribe_rgb': False,
            'subscribe_scan': False,
            'subscribe_scan_cloud': True,
            'approx_sync': True,
            'wait_for_transform': 0.2,
            'use_sim_time': use_sim_time,
            'Mem/IncrementalMemory': incremental_memory,
            'Mem/InitWMWithAllNodes': initwmwithallnodes,
            'Mem/BinDataKept': 'false', # add... default: false
            'Mem/ReduceGraph': 'true', # add... default: false
            'Grid/FromScan': 'true',
            'Grid/RayTracing': 'true',
            'Grid/3D': 'true',
            'Grid/RangeMax': profile['Grid/RangeMax'],
            'Grid/MaxObstacleHeight': '2.0',
            'Grid/MaxGroundHeight': profile['Grid/MaxGroundHeight'],
            'Grid/NormalsSegmentation': 'false',
            'Grid/CellSize': '0.05',
            'database_path': db_path,
            'Optimizer/Strategy': '1',
            'Reg/Force3DoF': 'true', #add.. only 2D pose
            
        }],
        #arguments=rtabmap_arguments,
        arguments=rtabmap_arguments + ['--ros-args', '--log-level', 'WARN'],
        remappings=[
            ('scan_cloud', lidar_topic),
            ('odom', 'odom'),
        ],
    )

    rtabmap_rviz2 = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config_dir],
        parameters=[{'use_sim_time': use_sim_time}],
        output='screen'
    )

    actions = [
        rtabmap_util,
        rtabmap_slam,
    ]

    if mapping == 'false':
        # Call PublishMap after 2 seconds...
        publish_map_timer = TimerAction(
            period= 5.0,
            actions=[
                OpaqueFunction(function=call_publish_map_service),
                rtabmap_rviz2,
                ]
        )
        actions.append(publish_map_timer)

        # tetra_navigation2 launch...
        nav2_launch = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(
                    get_package_share_directory('tetra_navigation2'),
                    'launch',
                    'tetra_3d_navigation.launch.py'
                )
            ),
            launch_arguments={
                'use_sim_time': use_sim_time_str
            }.items()
        )
        actions.append(nav2_launch)

    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('lidar_topic', default_value='/livox/lidar'),
        # 웹 관제는 RealSense 점구름이 나오면 sensor:=realsense lidar_topic:=/camera1/depth/color/points 로 띄운다 (launch-plan.ts)
        DeclareLaunchArgument('sensor', default_value='livox', description='livox | realsense'),
        DeclareLaunchArgument('imu_topic', default_value='/imu/data'),
        DeclareLaunchArgument('mapping', default_value='true', description='true: mapping, false: localization'),
        DeclareLaunchArgument('db_name', default_value='rtabmap', description='Name of the .db file without extension'),
        OpaqueFunction(function=launch_setup),
    ])


