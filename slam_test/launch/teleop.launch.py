#!/usr/bin/env python3
"""
텔레옵 런치 파일
키보드로 로봇을 조종하기 위한 런치 파일
"""

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    # 텔레옵 키보드 노드
    teleop_node = Node(
        package='teleop_twist_keyboard',
        executable='teleop_twist_keyboard',
        name='teleop_twist_keyboard',
        output='screen',
        prefix='xterm -e',  # 별도 터미널 창에서 실행
        remappings=[
            ('/cmd_vel', '/cmd_vel')
        ]
    )

    ld = LaunchDescription()

    # 노드 추가
    ld.add_action(teleop_node)

    return ld
