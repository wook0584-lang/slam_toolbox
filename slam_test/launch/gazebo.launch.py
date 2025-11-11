#!/usr/bin/env python3
"""
Gazebo 시뮬레이션 런치 파일
TurtleBot3 Waffle을 공장 맵에서 시작합니다
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, NotSubstitution
from launch_ros.actions import Node


def generate_launch_description():
    # 패키지 경로 가져오기
    slam_test_dir = get_package_share_directory('slam_test')
    gazebo_ros_dir = get_package_share_directory('gazebo_ros')
    turtlebot3_gazebo_dir = get_package_share_directory('turtlebot3_gazebo')

    # World 파일 경로
    world = os.path.join(slam_test_dir, 'worlds', 'factory.world')

    # Launch 인자 선언
    use_sim_time = LaunchConfiguration('use_sim_time', default='true')
    x_pose = LaunchConfiguration('x_pose', default='0.0')
    y_pose = LaunchConfiguration('y_pose', default='0.0')
    headless = LaunchConfiguration('headless', default='true')

    # Gazebo 서버 시작 (gzserver)
    gzserver_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(gazebo_ros_dir, 'launch', 'gzserver.launch.py')
        ),
        launch_arguments={
            'world': world,
            'verbose': 'false'
        }.items()
    )

    # Gazebo 클라이언트 시작 (gzclient) - headless가 false일 때만
    gzclient_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(gazebo_ros_dir, 'launch', 'gzclient.launch.py')
        ),
        launch_arguments={
            'verbose': 'false'
        }.items(),
        condition=IfCondition(
            NotSubstitution(headless)
        )
    )

    # TurtleBot3 모델 스폰
    spawn_turtlebot_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(turtlebot3_gazebo_dir, 'launch', 'spawn_turtlebot3.launch.py')
        ),
        launch_arguments={
            'x_pose': x_pose,
            'y_pose': y_pose,
        }.items()
    )

    # Robot State Publisher
    robot_state_publisher_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(turtlebot3_gazebo_dir, 'launch', 'robot_state_publisher.launch.py')
        ),
        launch_arguments={
            'use_sim_time': use_sim_time
        }.items()
    )

    ld = LaunchDescription()

    # Launch 인자 추가
    ld.add_action(DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Use simulation (Gazebo) clock if true'))

    ld.add_action(DeclareLaunchArgument(
        'x_pose',
        default_value='0.0',
        description='X position of robot spawn'))

    ld.add_action(DeclareLaunchArgument(
        'y_pose',
        default_value='0.0',
        description='Y position of robot spawn'))

    ld.add_action(DeclareLaunchArgument(
        'headless',
        default_value='true',
        description='Run Gazebo in headless mode (no GUI)'))

    # 노드 추가
    ld.add_action(gzserver_cmd)
    ld.add_action(gzclient_cmd)
    ld.add_action(robot_state_publisher_cmd)
    ld.add_action(spawn_turtlebot_cmd)

    return ld
