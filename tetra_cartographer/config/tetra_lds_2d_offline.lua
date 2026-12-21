-- 녹화(rosbag)로 지도를 다시 그릴 때(웹 관제 "녹화로 지도 만들기", cartographer_offline_node) 쓰는 설정.
-- 실시간 2D 설정(tetra_lds_2d.lua)을 그대로 쓰고, 시간 제약이 없으니 루프 닫기를 더 많이·더 꼼꼼히 찾는다.
-- 오프라인 노드는 녹화를 다 읽은 뒤 전체 포즈 그래프를 한 번 더 최적화한다 (실시간 매핑은 저장 순간의 최적화까지만).
include "tetra_lds_2d.lua"

-- 서브맵마다 후보를 더 많이 맞춰 본다 (기본 0.3)
POSE_GRAPH.constraint_builder.sampling_ratio = 0.6
-- 같은 궤적 안 먼 곳(되돌아온 고리)도 더 넓게 찾는다 (기본 15 m)
POSE_GRAPH.constraint_builder.max_constraint_distance = 20.
POSE_GRAPH.constraint_builder.fast_correlative_scan_matcher.linear_search_window = 9.
POSE_GRAPH.constraint_builder.fast_correlative_scan_matcher.angular_search_window = math.rad(40.)
-- 노드 60 개마다 최적화 (기본 90): 고리가 닫히는 대로 반영해 뒤에 들어오는 스캔도 맞춘 자세 기준으로 붙는다
POSE_GRAPH.optimize_every_n_nodes = 60
-- 마지막 전체 최적화를 끝까지 돌린다
POSE_GRAPH.max_num_final_iterations = 400
POSE_GRAPH.optimization_problem.ceres_solver_options.max_num_iterations = 100

return options
