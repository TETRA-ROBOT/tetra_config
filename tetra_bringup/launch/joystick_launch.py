"""브링업 조이스틱: joy_profile(logitech | dualsense)에 따라 /joy 를 내는 노드를 고르고, 바퀴 드라이버에 같은 값을 넘긴다.

PS5 DualSense 를 Clearpath Husky 처럼(L1 데드맨, 왼쪽 스틱, R1 터보) 쓰려고 나눴다. 버튼 해석은 바퀴 드라이버
(tetra_wheel_driver/src/joystick_profiles.hpp)가 하고 여기서는 노드만 고른다. bringup_common 이 다시 내보낸다.
"""

from typing import Dict, List

from launch import Action
from launch.actions import DeclareLaunchArgument, GroupAction, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# 조이스틱 종류. 바퀴 드라이버의 joy_profile 파라미터와 같은 이름이다 (tetra_wheel_driver/src/joystick_profiles.hpp)
JOY_PROFILES = ('logitech', 'dualsense')
DEFAULT_JOY_PROFILE = 'logitech'


def joy_profile_configuration() -> LaunchConfiguration:
    """브링업 인자 joy_profile (logitech | dualsense). 로봇마다 robot.env TETRA_LAUNCH_ARGS 에 joy_profile:=dualsense 로 둔다.

    모델 런치에서 바퀴 드라이버 노드가 joystick_node() 보다 먼저 나와도 읽히도록 기본값을 여기서 준다.
    """
    return LaunchConfiguration('joy_profile', default=DEFAULT_JOY_PROFILE)


def joy_profile_parameter() -> Dict[str, LaunchConfiguration]:
    """바퀴 드라이버 parameters 에 넣는 {'joy_profile': ...}. joy 노드와 드라이버가 같은 값을 보게 한다."""
    return {'joy_profile': joy_profile_configuration()}


def joystick_node() -> GroupAction:
    """조이스틱 입력. joy_profile 에 따라 /joy 를 내는 노드를 고른다.

    logitech: joy_node (SDL Joystick API). 예전 Logitech DirectInput 버튼 번호를 그대로 낸다.
    dualsense: game_controller_node (SDL GameController API). joy_node 로 PS5 컨트롤러를 읽으면 SDL 이 hidraw(HIDAPI)로 읽는지
        evdev(hid-playstation)로 읽는지에 따라 같은 L1 이 9 번 또는 4 번이 되어, 데드맨 번호를 정할 수 없다.
        GameController API 는 어느 쪽이든 SDL_GameControllerButton 순서(L1 = 9)로 고정한다.
    두 노드 모두 컨트롤러가 빠지면 발행을 멈추므로 바퀴 드라이버가 joy_timeout 으로 멈춘다. autorepeat_rate(기본 20 Hz)는 끄지 않는다:
    스틱을 끝까지 밀고 있으면 값이 바뀌지 않아 메시지가 없고, 드라이버가 그것을 끊김으로 보고 세운다.
    """
    def launch_setup(context) -> List[Action]:
        profile = joy_profile_configuration().perform(context).strip().lower()
        if profile not in JOY_PROFILES:
            return [
                LogInfo(msg=f'[joy] joy_profile "{profile}" 을 모릅니다 ({" | ".join(JOY_PROFILES)}). logitech 으로 띄웁니다'),
                _joy_publisher_node('joy_node'),
            ]
        return [_joy_publisher_node('game_controller_node' if profile == 'dualsense' else 'joy_node')]

    return GroupAction(
        scoped=False,
        actions=[
            DeclareLaunchArgument('joy_profile', default_value=DEFAULT_JOY_PROFILE,
                                  description='조이스틱 종류: logitech (joy_node) | dualsense (PS5, game_controller_node, L1 데드맨)'),
            OpaqueFunction(function=launch_setup),
        ],
    )


def _joy_publisher_node(executable: str) -> Node:
    return Node(
        package='joy',
        executable=executable,
        output='screen',
        parameters=[{'deadzone': 0.05}],
    )
