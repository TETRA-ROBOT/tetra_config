#!/usr/bin/env python3
"""TETRA-SM 3D 브링업: 2D 브링업(tetra_bringup_sm.launch.py)에 Livox MID-360 을 더한다.

센서·드라이버·URDF·EKF·웹 영상 서버는 2D 브링업 그대로다 (bringup_common.model_bringup_include 설명).
3D 에만 필요한 것은 여기 더한다. 2D 브링업을 고치면 3D 에도 같이 들어간다.
"""

import os
import sys

from launch import LaunchDescription

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from bringup_common import livox_mid360_include, model_bringup_include  # noqa: E402


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription([
        model_bringup_include('sm'),
        livox_mid360_include(),
    ])
