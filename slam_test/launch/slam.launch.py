#!/usr/bin/env python3
"""
SLAM Toolbox 런치 파일
온라인 비동기 매핑 모드로 slam_toolbox를 시작합니다
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # 패키지 경로
    slam_test_dir = get_package_share_directory('slam_test')

    # 설정 파일 경로
    slam_params_file = os.path.join(
        slam_test_dir,
        'config',
        'mapper_params_online_async.yaml'
    )

    # Launch 인자
    use_sim_time = LaunchConfiguration('use_sim_time', default='true')
    slam_params = LaunchConfiguration('slam_params_file', default=slam_params_file)

    # SLAM Toolbox 노드
    slam_toolbox_node = Node(
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        output='screen',
        parameters=[
            slam_params,
            {'use_sim_time': use_sim_time}
        ],
        remappings=[
            ('/scan', '/scan')
        ]
    )

    ld = LaunchDescription()

    # Launch 인자 선언
    ld.add_action(DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Use simulation time'))

    ld.add_action(DeclareLaunchArgument(
        'slam_params_file',
        default_value=slam_params_file,
        description='Full path to the SLAM Toolbox parameters file'))

    # 노드 추가
    ld.add_action(slam_toolbox_node)

    return ld
