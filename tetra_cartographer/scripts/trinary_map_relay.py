#!/usr/bin/env python3
"""Cartographer 의 확률 지도(0~100)를 slam_toolbox 와 같은 빈 곳 0 · 벽 100 · 모름 -1 로 바꿔 /map 으로 낸다.

왜: Nav2 static layer 는 trinary 로 읽어 100 만 벽으로 본다. Cartographer 는 벽 칸도 70~90 같은 확률을 내서
맵핑 중 주행(자동 탐사·맵핑 중 도킹)이 벽을 빈 칸으로 보고 길을 냈다. 웹 관제의 경계 찾기·지도 저장도
slam_toolbox 의 세 값을 기준으로 만들어져 있다. 경계값은 map_saver 기본값(free 0.25, occupied 0.65)과 같다.
"""

import sys

import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

FREE_MAX = 25
OCCUPIED_MIN = 65


def to_trinary(values: np.ndarray, free_max: int = FREE_MAX, occupied_min: int = OCCUPIED_MIN) -> np.ndarray:
    """확률 칸(-1, 0~100)을 0 / 100 / -1 로. 사이 값은 아직 확실하지 않아 모름으로 둔다"""
    out = np.full(values.shape, -1, dtype=np.int8)
    known = values >= 0
    out[known & (values <= free_max)] = 0
    out[known & (values >= occupied_min)] = 100
    return out


class TrinaryMapRelay(Node):
    def __init__(self) -> None:
        super().__init__('cartographer_trinary_map')
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        self.free_max = int(self.declare_parameter('free_max', FREE_MAX).value)
        self.occupied_min = int(self.declare_parameter('occupied_min', OCCUPIED_MIN).value)
        self.publisher = self.create_publisher(OccupancyGrid, 'map', latched)
        self.create_subscription(OccupancyGrid, 'map_probability', self.on_map, latched)

    def on_map(self, msg: OccupancyGrid) -> None:
        values = np.asarray(msg.data, dtype=np.int16)
        msg.data = to_trinary(values, self.free_max, self.occupied_min).tolist()
        self.publisher.publish(msg)


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = TrinaryMapRelay()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main(sys.argv)
