#!/usr/bin/env python3

import os
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# 같은 디렉터리의 공용 모듈: 직렬 포트 스캔(tetra_serial_ports), 모델 공통 노드(bringup_common)
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from tetra_serial_ports import serial_port_actions  # noqa: E402
from lidar_masks import lidar_mask_node  # noqa: E402
from bringup_common import (  # noqa: E402
    ekf_node,
    imu_standstill_gate_node,
    joint_state_publisher_node,
    joy_profile_parameter,
    joystick_node,
    realsense_camera_actions,
    realsense_pointcloud_launch_arguments,
    robot_pose_publisher_node,
    robot_state_publisher_node,
    rosbridge_nodes,
    usb_camera_with_apriltag,
    use_sim_time_argument,
    web_video_server_node,
)


# this is the function launch  system will look for
def generate_launch_description():

    # tetra_wheel_driver Board
    tetra_wheel_driver_node = Node(
        package='tetra_wheel_driver', 
        executable='tetra_wheel_driver',
        # 노드 하나가 죽어도 런치는 살아 있어 브링업 서비스가 다시 띄우지 않는다 (2026-12-02). 드라이버는 스스로 다시 뜬다
        respawn=True,
        respawn_delay=2.0,
        output='screen',
        parameters=[
            {
                # 바퀴 반지름·간격을 모델별로 고른다. 빠지면 M 값으로 주행해 회전 속도와 오도메트리가 틀어진다
                "robot_model": "s",
                # 조이스틱 종류 (브링업 인자 joy_profile: logitech | dualsense). joy 노드와 같은 값을 본다
                **joy_profile_parameter(),
                "port": LaunchConfiguration('wheel_port'),
                "ekf_option": True,  # default: False
            }
        ]
    )
    
    # EKF Localization
    ekf_localization_node = ekf_node('ekf_s.yaml')
    # 바퀴가 서 있으면 IMU 회전 속도를 0 으로 바꿔 EKF 방향이 흐르지 않게 한다 (ekf_s.yaml imu0: imu/data_gated, tetra_util/tetra_imu_gate)
    imu_gate_node = imu_standstill_gate_node()
    
    # tetra_power_driver Board
    tetra_power_driver_node = Node(
        package='tetra_power_driver', 
        executable='tetra_power_driver',
        # 노드 하나가 죽어도 런치는 살아 있어 브링업 서비스가 다시 띄우지 않는다 (2026-12-02). 드라이버는 스스로 다시 뜬다
        respawn=True,
        respawn_delay=2.0,
        output='screen',
        parameters=[
            {"port": LaunchConfiguration('power_port')},
            {"conveyor_option": False},
            {"ultrasonic_option": False}
        ]
    )
    
    # IMU Sensor
    iahrs_driver_node = Node(
        package='iahrs_driver', 
        executable='iahrs_driver',
        # 노드 하나가 죽어도 런치는 살아 있어 브링업 서비스가 다시 띄우지 않는다 (2026-12-02). 드라이버는 스스로 다시 뜬다
        respawn=True,
        respawn_delay=2.0,
        output='screen',
        parameters=[
            {"port": LaunchConfiguration('imu_port')},
            {"m_bSingle_TF_option": False} # default: True
        ]
    )
    
    # Joystick
    joy_node = joystick_node()
    
    # tetra_URDF
    use_sim_time = use_sim_time_argument()
    jsp_node = joint_state_publisher_node()
    rsp_node = robot_state_publisher_node(xacro_folder='tetra_s')
    
    # rosbridge_server + rosapi
    rosbridge_server, rosapi_node = rosbridge_nodes()

    
    
    # create and return launch description object
    return LaunchDescription(
        [
            # RealSense 점구름 (2026-12-09 부터 기본 켬, 관제 지도·턱 감지용). navigation_s.yaml STVL 은 realsense_nav_cloud:=true 일 때만 받는다
            *realsense_pointcloud_launch_arguments(),
            # 드라이버 노드보다 먼저 와야 노드가 스캔한 포트를 받는다
            *serial_port_actions({'wheel': '/dev/ttyS0', 'power': '/dev/ttyS1', 'imu': '/dev/IMU'}),
            tetra_wheel_driver_node,
            ekf_localization_node,
            imu_gate_node,
            tetra_power_driver_node, 
            iahrs_driver_node,
            joy_node,
            use_sim_time,
            rsp_node,
            jsp_node,
            # 웹 관제가 로봇 위치로 쓰는 /footprint 를 TF(map/odom → base_footprint)에서 발행
            robot_pose_publisher_node(),
            rosbridge_server,
            rosapi_node,
            
            # 후면 USB 카메라 + AprilTag (bringup_common.py)
            *usb_camera_with_apriltag(),

		# sick_tim_571
		IncludeLaunchDescription(
		PythonLaunchDescriptionSource(
			[get_package_share_directory('sick_scan_xd'), '/launch/sick_tim_5xx.launch.py']),
		),
		
		# 관리자 라이다 마스크 구역 /scan → /scan_masked (lidar_masks.py). 구역이 없으면 그대로 넘긴다
		lidar_mask_node('front_laser_mask', '/scan', '/scan_masked', model='s'),

		# laser filter (shadow_filter) /scan_masked → /scan_filtered (costmap 입력). 예전 laser_filters 예제 런치
		# (examples/shadow_filter_example.launch.py)와 같은 노드 이름·파라미터이고 입력만 마스크 뒤로 바꿨다. AMCL 은 원본 /scan 그대로
		Node(
			package='laser_filters',
			executable='scan_to_scan_filter_chain',
			name='scan_to_scan_filter_chain',
			remappings=[('scan', '/scan_masked'), ('scan_filtered', '/scan_filtered')],
			parameters=[os.path.join(get_package_share_directory('laser_filters'), 'examples', 'shadow_filter_example.yaml')],
		),
		
		# cygbot 2D lidar
		IncludeLaunchDescription(
		PythonLaunchDescriptionSource(
			[get_package_share_directory('cyglidar_d2_ros2'), '/launch/cyglidar.launch.py']),
		),
		
		# realsense D455 + 점구름 /camera1/depth/color/points (H·MH 와 같은 값, bringup_common.realsense_camera_actions).
		# 예전에는 rs_launch 기본값(깊이 640x480x30, 점구름 꺼짐)이었다
		*realsense_camera_actions(),

		# Livox MID-360 (3D LiDAR)
		#IncludeLaunchDescription(
		#PythonLaunchDescriptionSource(
		#	[get_package_share_directory('livox_ros_driver2'), '/launch_ROS2/MID360_launch.py']),
		#),
        
            # 웹 관제 카메라 영상 (bringup_common.web_video_server_node)
            web_video_server_node(),
        ]
    )
