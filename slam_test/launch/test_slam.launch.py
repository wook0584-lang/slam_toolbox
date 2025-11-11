#!/usr/bin/env python3
"""
통합 SLAM 테스트 런치 파일
Gazebo, SLAM Toolbox, RViz를 한 번에 시작합니다
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    # 패키지 경로
    slam_test_dir = get_package_share_directory('slam_test')

    # Launch 인자
    use_sim_time = LaunchConfiguration('use_sim_time', default='true')
    headless = LaunchConfiguration('headless', default='true')
    x_pose = LaunchConfiguration('x_pose', default='0.0')
    y_pose = LaunchConfiguration('y_pose', default='0.0')
    start_rviz = LaunchConfiguration('start_rviz', default='true')

    # Gazebo 시뮬레이션 시작
    gazebo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(slam_test_dir, 'launch', 'gazebo.launch.py')
        ),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'headless': headless,
            'x_pose': x_pose,
            'y_pose': y_pose,
        }.items()
    )

    # SLAM Toolbox 시작 (Gazebo가 준비된 후 시작)
    slam_launch = TimerAction(
        period=5.0,  # 5초 대기 후 시작
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(slam_test_dir, 'launch', 'slam.launch.py')
                ),
                launch_arguments={
                    'use_sim_time': use_sim_time,
                }.items()
            )
        ]
    )

    # RViz2 시작 (SLAM이 준비된 후 시작)
    rviz_launch = TimerAction(
        period=7.0,  # 7초 대기 후 시작
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(slam_test_dir, 'launch', 'rviz.launch.py')
                ),
                launch_arguments={
                    'use_sim_time': use_sim_time,
                }.items(),
                condition=IfCondition(start_rviz)
            )
        ]
    )

    ld = LaunchDescription()

    # Launch 인자 선언
    ld.add_action(DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Use simulation time'))

    ld.add_action(DeclareLaunchArgument(
        'headless',
        default_value='true',
        description='Run Gazebo in headless mode (no GUI)'))

    ld.add_action(DeclareLaunchArgument(
        'x_pose',
        default_value='0.0',
        description='Initial X position of the robot'))

    ld.add_action(DeclareLaunchArgument(
        'y_pose',
        default_value='0.0',
        description='Initial Y position of the robot'))

    ld.add_action(DeclareLaunchArgument(
        'start_rviz',
        default_value='true',
        description='Start RViz2 for visualization'))

    # 런치 파일들 순차적으로 추가
    ld.add_action(gazebo_launch)
    ld.add_action(slam_launch)
    ld.add_action(rviz_launch)

    return ld
