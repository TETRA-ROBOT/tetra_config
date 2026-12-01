"""웹 관제가 3D 매핑 엔진 = Cartographer 로 매핑할 때 띄우는 런치 (launch-plan.ts resolveSlamLaunch).

Cartographer 3D(tetra_realsense_3d.lua)가 RealSense 점구름 + IMU + 2D 스캔으로 자세를 잡아 map→odom 을 내고,
tetra_grid_mapper 가 그 자세로 2D 스캔을 쌓아 /map 을 낸다. 관제는 2D 매핑과 같은 /map 을 그리고 PGM 지도로 저장하며,
저장한 지도로는 예전처럼 AMCL 2D 주행을 한다.
cartographer_occupancy_grid_node 를 쓰지 않는 까닭: 3D 서브맵의 그림은 위에서 내려다본 점유 복셀이라 빈 곳이 비어 있지 않고
'모름'으로 남는다 (빔이 지나간 칸을 그리지 않는다). AMCL·지도 편집에는 빈 곳이 있어야 한다.
cartographer_mapping.launch.py 와 같이 RViz·고정 map→odom TF 를 띄우지 않는다.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    config_dir = os.path.join(get_package_share_directory('tetra_cartographer'), 'config')
    use_sim_time = LaunchConfiguration('use_sim_time')
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('configuration_basename', default_value='tetra_realsense_3d.lua'),
        DeclareLaunchArgument(
            'cloud_topic', default_value='/camera1/depth/color/points',
            description='3D 점구름 (RealSense. 리복스만 있는 로봇은 /livox/lidar)'),
        DeclareLaunchArgument('imu_topic', default_value='/imu/data'),
        DeclareLaunchArgument(
            'scan_topic', default_value='/scan_merge',
            description='2D 스캔. Cartographer 와 격자 지도가 같이 쓴다 (H·MH /scan_merge, 그 밖 /scan)'),
        Node(
            package='cartographer_ros',
            executable='cartographer_node',
            name='cartographer_node',
            output='screen',
            parameters=[{'use_sim_time': use_sim_time}],
            arguments=[
                '-configuration_directory', config_dir,
                '-configuration_basename', LaunchConfiguration('configuration_basename'),
            ],
            remappings=[
                # 바퀴 odom 대신 EKF 출력(odom→base_footprint TF 와 같은 값)을 쓴다 (2D 런치와 같다)
                ('/odom', '/odometry/filtered'),
                ('points2', LaunchConfiguration('cloud_topic')),
                ('imu', LaunchConfiguration('imu_topic')),
                ('scan', LaunchConfiguration('scan_topic')),
            ],
        ),
        Node(
            package='tetra_grid_mapper',
            executable='grid_mapper_node',
            name='grid_mapper',
            output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'scan_topic': LaunchConfiguration('scan_topic'),
                'map_frame': 'map',
                'base_frame': 'base_footprint',
            }],
        ),
    ])
