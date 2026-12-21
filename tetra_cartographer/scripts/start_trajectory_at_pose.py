#!/usr/bin/env python3
"""저장한 Cartographer 상태(.pbstream)를 불러온 뒤 새 궤적을 지도의 지금 로봇 자세에서 시작한다 (웹 관제 "이어서 맵핑").

cartographer_mapping.launch.py 가 load_state_filename 을 받으면 cartographer_node 를
-start_trajectory_with_default_topics=false 로 띄우고 이 노드를 같이 띄운다.

왜 상대 자세로 바꾸나: /start_trajectory 의 initial_pose 는 지도 원점이 아니라 relative_to_trajectory_id 궤적의
"지금 시각" 자세 기준이다 (PoseGraph2D::GetInterpolatedGlobalTrajectoryPose). 불러온 궤적은 다 지난 시각이라 그 궤적의
마지막 노드 자세가 기준이 된다. 그래서 /trajectory_query 로 마지막 노드 자세를 읽어 (마지막 노드)⁻¹ ∘ (지도 위 자세)를 보낸다.
초기 자세가 맞으면 새 궤적이 처음부터 불러온 지도에 겹쳐 그려지고, 그 뒤 루프 닫기가 불러온 서브맵과 맞춰 다듬는다.
"""

import math
import sys

import rclpy
from cartographer_ros_msgs.srv import StartTrajectory, TrajectoryQuery
from rclpy.node import Node

SERVICE_WAIT_SEC = 60.0
CALL_TIMEOUT_SEC = 20.0


def yaw_of(orientation) -> float:
    return math.atan2(2.0 * (orientation.w * orientation.z + orientation.x * orientation.y),
                      1.0 - 2.0 * (orientation.y * orientation.y + orientation.z * orientation.z))


def relative_pose(base: tuple, target: tuple) -> tuple:
    """base⁻¹ ∘ target (둘 다 평면 x, y, yaw)."""
    bx, by, byaw = base
    tx, ty, tyaw = target
    cos_b, sin_b = math.cos(byaw), math.sin(byaw)
    dx, dy = tx - bx, ty - by
    return (cos_b * dx + sin_b * dy, -sin_b * dx + cos_b * dy, tyaw - byaw)


class TrajectoryStarter(Node):
    def __init__(self) -> None:
        super().__init__('cartographer_trajectory_starter')
        self.declare_parameter('configuration_directory', '')
        self.declare_parameter('configuration_basename', '')
        self.declare_parameter('x', 0.0)
        self.declare_parameter('y', 0.0)
        self.declare_parameter('yaw', 0.0)
        self.declare_parameter('relative_to_trajectory_id', 0)
        self.query_client = self.create_client(TrajectoryQuery, 'trajectory_query')
        self.start_client = self.create_client(StartTrajectory, 'start_trajectory')

    def call(self, client, request):
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=CALL_TIMEOUT_SEC)
        return future.result()

    def last_node_pose(self, trajectory_id: int):
        request = TrajectoryQuery.Request()
        request.trajectory_id = trajectory_id
        response = self.call(self.query_client, request)
        if response is None or not response.trajectory:
            return None
        last = max(response.trajectory, key=lambda pose: (pose.header.stamp.sec, pose.header.stamp.nanosec))
        return (last.pose.position.x, last.pose.position.y, yaw_of(last.pose.orientation))

    def run(self) -> bool:
        for client in (self.query_client, self.start_client):
            if not client.wait_for_service(timeout_sec=SERVICE_WAIT_SEC):
                self.get_logger().error(f'{client.srv_name} is not available')
                return False
        param = self.get_parameter
        target = (param('x').value, param('y').value, param('yaw').value)
        relative_to = int(param('relative_to_trajectory_id').value)
        base = self.last_node_pose(relative_to)
        if base is None:
            self.get_logger().error(f'trajectory {relative_to} has no nodes in the loaded state')
            return False
        rx, ry, ryaw = relative_pose(base, target)
        request = StartTrajectory.Request()
        request.configuration_directory = param('configuration_directory').value
        request.configuration_basename = param('configuration_basename').value
        request.use_initial_pose = True
        request.initial_pose.position.x = rx
        request.initial_pose.position.y = ry
        request.initial_pose.orientation.z = math.sin(ryaw / 2.0)
        request.initial_pose.orientation.w = math.cos(ryaw / 2.0)
        request.relative_to_trajectory_id = relative_to
        response = self.call(self.start_client, request)
        if response is None or response.status.code != 0:
            message = response.status.message if response else 'no response'
            self.get_logger().error(f'start_trajectory failed: {message}')
            return False
        self.get_logger().info(
            f'trajectory {response.trajectory_id} started at map pose ({target[0]:.3f}, {target[1]:.3f}, '
            f'{math.degrees(target[2]):.1f} deg) relative to the last node of trajectory {relative_to}')
        return True


def main() -> None:
    rclpy.init()
    node = TrajectoryStarter()
    try:
        ok = node.run()
    finally:
        node.destroy_node()
        rclpy.shutdown()
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
