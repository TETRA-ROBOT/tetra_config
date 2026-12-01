-- Cartographer 3D: 전방 RealSense 점구름(H·MH 기본 장착) + IMU(/imu/data) + EKF 오도메트리 + 2D 라이다 합친 스캔.
-- 웹 관제가 관리자 설정 3D 매핑 엔진 = Cartographer 로 매핑할 때 cartographer_3d_mapping.launch.py 가 쓴다.
-- RealSense 는 시야 87°·4 m(브링업 clip_distance)라 넓은 곳에서 혼자서는 스캔 맞춤이 약하다.
-- 그래서 늘 달려 있는 2D 라이다(/scan_merge, 360°)도 같이 넣는다. 3D 궤적 빌더는 2D 스캔을 그 높이의 3D 점으로 받는다.
-- 3D 는 IMU 가 반드시 필요하고 tracking_frame 이 IMU 프레임이어야 한다.
include "map_builder.lua"
include "trajectory_builder.lua"

options = {
  map_builder = MAP_BUILDER,
  trajectory_builder = TRAJECTORY_BUILDER,
  map_frame = "map",
  tracking_frame = "imu_link",
  published_frame = "odom",
  odom_frame = "odom",
  provide_odom_frame = false,
  -- 바닥을 달리는 로봇이다. map→odom 에 기울기를 싣지 않아야 관제 지도·격자 지도가 평면으로 맞는다
  publish_frame_projected_to_2d = true,
  use_odometry = true,
  use_nav_sat = false,
  use_landmarks = false,
  num_laser_scans = 1,
  num_multi_echo_laser_scans = 0,
  num_subdivisions_per_laser_scan = 1,
  num_point_clouds = 1,
  lookup_transform_timeout_sec = 0.3,
  submap_publish_period_sec = 0.3,
  pose_publish_period_sec = 5e-3,
  trajectory_publish_period_sec = 30e-3,
  rangefinder_sampling_ratio = 1.0,
  odometry_sampling_ratio = 0.2,
  fixed_frame_pose_sampling_ratio = 0.5,
  imu_sampling_ratio = 1.0,
  landmarks_sampling_ratio = 0.5,
}

MAP_BUILDER.use_trajectory_builder_3d = true
MAP_BUILDER.num_background_threads = 4

-- RealSense 는 0.3 m 안이 흐리고(로봇 몸체 반사 포함), 2D 라이다는 20 m 까지 쓴다
TRAJECTORY_BUILDER_3D.min_range = 0.3
TRAJECTORY_BUILDER_3D.max_range = 20.0
-- RealSense 15 Hz + 라이다 스캔이 번갈아 오므로 두 장을 모아 한 번 맞춘다
TRAJECTORY_BUILDER_3D.num_accumulated_range_data = 2
TRAJECTORY_BUILDER_3D.voxel_filter_size = 0.05
TRAJECTORY_BUILDER_3D.high_resolution_adaptive_voxel_filter.max_length = 0.5
TRAJECTORY_BUILDER_3D.high_resolution_adaptive_voxel_filter.min_num_points = 200
TRAJECTORY_BUILDER_3D.high_resolution_adaptive_voxel_filter.max_range = 8.0
TRAJECTORY_BUILDER_3D.low_resolution_adaptive_voxel_filter.max_length = 2.0
TRAJECTORY_BUILDER_3D.low_resolution_adaptive_voxel_filter.min_num_points = 200
TRAJECTORY_BUILDER_3D.low_resolution_adaptive_voxel_filter.max_range = 20.0
TRAJECTORY_BUILDER_3D.use_online_correlative_scan_matching = false
TRAJECTORY_BUILDER_3D.submaps.high_resolution = 0.05
TRAJECTORY_BUILDER_3D.submaps.low_resolution = 0.30
TRAJECTORY_BUILDER_3D.submaps.num_range_data = 120

POSE_GRAPH.optimize_every_n_nodes = 120
POSE_GRAPH.constraint_builder.sampling_ratio = 0.03
POSE_GRAPH.constraint_builder.min_score = 0.55
POSE_GRAPH.constraint_builder.global_localization_min_score = 0.60
POSE_GRAPH.optimization_problem.huber_scale = 5e2

return options
