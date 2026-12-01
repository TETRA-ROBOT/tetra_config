# 주행 알고리즘 파라미터 (관리자 설정 → 주행 설정)

관제 API 가 Nav2 를 띄울 때 `controller:=<id>` `planner:=<id>` 를 넘기면 `launch/navigation_launch.py` 가
`controller_<id>.yaml` · `planner_<id>.yaml` 을 모델 YAML(`navigation_<model>.yaml`) 위에 덧씌운다.

- 플러그인 이름은 늘 `FollowPath`(controller_server) · `GridBased`(planner_server)다. BT, 경로 지정 주행(FollowPath 액션),
  관제의 속도 파라미터 넣기(`FollowPath.desired_linear_vel`·`vx_max`·`max_vel_x`·`v_linear_max` 등)가 그대로 동작한다.
- 선택한 플러그인이 모델 YAML 의 것과 같으면 덧씌우지 않는다 (모델별로 튜닝한 값이 그대로 쓰인다).
- 모델에 맞춘 파일이 있으면 먼저 쓴다: `controller_<id>_<model>.yaml` (예: `controller_mppi_mh.yaml`). 없으면 공용 파일.
- 속도(선속도·각속도)는 관제가 Nav2 가 뜰 때 관리자 설정 값으로 다시 넣으므로 여기 값은 관제 없이 띄울 때만 쓰인다.
- 새 알고리즘을 더하면 관제 API `lib/robot/nav-algorithms.ts` 의 목록(패키지·설명)도 같이 고친다.
