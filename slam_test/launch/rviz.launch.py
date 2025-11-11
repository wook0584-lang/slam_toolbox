#!/usr/bin/env python3
"""
RViz2 런치 파일
SLAM 시각화를 위한 RViz2를 시작합니다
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

    # RViz 설정 파일 경로
    rviz_config_file = os.path.join(
        slam_test_dir,
        'rviz',
        'slam_config.rviz'
    )

    # Launch 인자
    use_sim_time = LaunchConfiguration('use_sim_time', default='true')
    rviz_config = LaunchConfiguration('rviz_config', default=rviz_config_file)

    # RViz2 노드
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': use_sim_time}]
    )

    ld = LaunchDescription()

    # Launch 인자 선언
    ld.add_action(DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Use simulation time'))

    ld.add_action(DeclareLaunchArgument(
        'rviz_config',
        default_value=rviz_config_file,
        description='Full path to the RViz config file'))

    # 노드 추가
    ld.add_action(rviz_node)

    return ld
