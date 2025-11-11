# SLAM Test Package

ROS2 Humble 환경에서 TurtleBot3 Waffle과 slam_toolbox를 사용하여 SLAM을 테스트하는 패키지입니다.

## 개요

이 패키지는 Gazebo 시뮬레이터에서 공장 맵 환경을 제공하고, TurtleBot3 로봇을 사용하여 SLAM(Simultaneous Localization and Mapping)을 테스트할 수 있도록 구성되어 있습니다.

### 주요 기능

- **공장 환경 시뮬레이션**: 선반, 컨베이어 벨트, 조립 스테이션 등이 있는 현실적인 공장 맵
- **TurtleBot3 Waffle**: 360도 LiDAR 센서가 장착된 로봇
- **slam_toolbox**: ROS2의 표준 SLAM 라이브러리 (온라인 비동기 모드)
- **RViz2 시각화**: 실시간 맵 생성 및 로봇 위치 시각화
- **Headless 모드**: GUI 없이 Gazebo를 실행하여 리소스 절약

## 시스템 요구사항

- **OS**: Ubuntu 22.04 LTS
- **ROS**: ROS2 Humble Hawksbill
- **Python**: 3.10+

## 의존성 패키지

이 패키지를 사용하기 위해서는 다음 패키지들이 필요합니다:

```bash
sudo apt update
sudo apt install -y \
  ros-humble-gazebo-ros-pkgs \
  ros-humble-turtlebot3 \
  ros-humble-turtlebot3-gazebo \
  ros-humble-turtlebot3-simulations \
  ros-humble-slam-toolbox \
  ros-humble-navigation2 \
  ros-humble-nav2-bringup \
  ros-humble-rviz2 \
  ros-humble-teleop-twist-keyboard
```

## 설치 방법

### 1. 워크스페이스로 이동

```bash
cd ~/your_ros2_workspace/src
```

### 2. 패키지 빌드

```bash
cd ~/your_ros2_workspace
colcon build --packages-select slam_test
source install/setup.bash
```

### 3. TurtleBot3 모델 환경 변수 설정

```bash
export TURTLEBOT3_MODEL=waffle
```

이 설정을 영구적으로 적용하려면 `.bashrc`에 추가:

```bash
echo "export TURTLEBOT3_MODEL=waffle" >> ~/.bashrc
```

## 사용 방법

### 기본 사용법 (통합 런치 파일)

모든 것을 한 번에 시작하려면:

```bash
ros2 launch slam_test test_slam.launch.py
```

이 명령은 다음을 자동으로 실행합니다:
1. Gazebo (headless 모드로 공장 맵 로드)
2. TurtleBot3 스폰
3. slam_toolbox (5초 후)
4. RViz2 (7초 후)

### 옵션과 함께 실행

#### Gazebo GUI와 함께 실행

```bash
ros2 launch slam_test test_slam.launch.py headless:=false
```

#### RViz 없이 실행

```bash
ros2 launch slam_test test_slam.launch.py start_rviz:=false
```

#### 로봇 초기 위치 지정

```bash
ros2 launch slam_test test_slam.launch.py x_pose:=2.0 y_pose:=3.0
```

### 개별 컴포넌트 실행

필요에 따라 각 컴포넌트를 개별적으로 실행할 수 있습니다:

#### 1. Gazebo만 실행

```bash
ros2 launch slam_test gazebo.launch.py
```

#### 2. SLAM Toolbox만 실행

```bash
ros2 launch slam_test slam.launch.py
```

#### 3. RViz2만 실행

```bash
ros2 launch slam_test rviz.launch.py
```

## 로봇 조종

시뮬레이션이 실행되면 새 터미널에서 키보드로 로봇을 조종할 수 있습니다:

```bash
export TURTLEBOT3_MODEL=waffle
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

### 조종 키

- `i`: 전진
- `k`: 정지
- `,`: 후진
- `j`: 좌회전
- `l`: 우회전
- `u`, `o`, `m`, `.`: 대각선 이동
- `q/z`: 속도 증가/감소
- `w/x`: 회전 속도 증가/감소

## 맵 저장

SLAM으로 맵을 생성한 후 저장하려면:

```bash
ros2 run nav2_map_server map_saver_cli -f ~/my_factory_map
```

이 명령은 다음 파일들을 생성합니다:
- `my_factory_map.pgm`: 맵 이미지
- `my_factory_map.yaml`: 맵 메타데이터

## 패키지 구조

```
slam_test/
├── CMakeLists.txt              # CMake 빌드 설정
├── package.xml                 # 패키지 의존성 및 메타데이터
├── README.md                   # 이 파일
├── launch/                     # Launch 파일들
│   ├── gazebo.launch.py       # Gazebo 시뮬레이션 시작
│   ├── slam.launch.py         # SLAM Toolbox 시작
│   ├── rviz.launch.py         # RViz2 시각화 시작
│   └── test_slam.launch.py    # 통합 런치 파일
├── config/                     # 설정 파일들
│   └── mapper_params_online_async.yaml  # SLAM Toolbox 파라미터
├── rviz/                       # RViz 설정
│   └── slam_config.rviz       # RViz 레이아웃 설정
└── worlds/                     # Gazebo world 파일들
    └── factory.world          # 공장 환경 맵
```

## 공장 맵 설명

`factory.world`는 다음 요소들로 구성된 30m x 30m 크기의 공장 환경입니다:

- **외벽**: 4개의 벽으로 둘러싸인 공간
- **선반 (Racks)**: 4개의 보관 선반
- **컨베이어 벨트**: 조립 라인 시뮬레이션
- **조립 스테이션**: 작업 공간
- **팔레트**: 3개의 장애물 역할을 하는 팔레트
- **기둥**: 2개의 원형 기둥

이 환경은 SLAM 알고리즘을 테스트하기에 충분한 복잡도를 제공합니다.

## SLAM Toolbox 설정

`config/mapper_params_online_async.yaml` 파일에서 SLAM 파라미터를 조정할 수 있습니다:

### 주요 파라미터

- **resolution**: 맵 해상도 (기본값: 0.05m)
- **max_laser_range**: LiDAR 최대 범위 (기본값: 20.0m)
- **minimum_travel_distance**: 맵 업데이트를 위한 최소 이동 거리 (기본값: 0.2m)
- **loop_search_maximum_distance**: 루프 클로징 최대 거리 (기본값: 3.0m)

## 문제 해결

### Gazebo가 시작되지 않을 때

```bash
# Gazebo 모델 경로 설정
export GAZEBO_MODEL_PATH=$GAZEBO_MODEL_PATH:/opt/ros/humble/share/turtlebot3_gazebo/models
```

### TurtleBot3 모델을 찾을 수 없을 때

```bash
export TURTLEBOT3_MODEL=waffle
```

### RViz에서 TF 에러가 발생할 때

시뮬레이션이 완전히 시작될 때까지 기다려주세요 (약 5-7초).

### 맵이 생성되지 않을 때

1. 로봇이 움직이고 있는지 확인
2. `/scan` 토픽이 발행되는지 확인:
   ```bash
   ros2 topic echo /scan
   ```
3. SLAM Toolbox 노드가 실행 중인지 확인:
   ```bash
   ros2 node list | grep slam
   ```

## 추가 정보

### ROS2 토픽 확인

실행 중인 토픽 목록:

```bash
ros2 topic list
```

주요 토픽:
- `/scan`: LiDAR 스캔 데이터
- `/map`: 생성된 맵
- `/tf`: Transform 데이터
- `/cmd_vel`: 로봇 속도 명령

### 노드 확인

```bash
ros2 node list
```

### SLAM 상태 모니터링

```bash
ros2 topic echo /slam_toolbox/feedback
```

## 참고 자료

- [slam_toolbox 공식 문서](https://github.com/SteveMacenski/slam_toolbox)
- [TurtleBot3 e-Manual](https://emanual.robotis.com/docs/en/platform/turtlebot3/overview/)
- [ROS2 Navigation2](https://navigation.ros.org/)
- [Gazebo 공식 문서](http://gazebosim.org/)

## 라이선스

Apache License 2.0

## 기여

버그 리포트나 기능 제안은 이슈로 등록해주세요.

---

**Happy SLAM Testing!** 🤖🗺️
